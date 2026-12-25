// SPDX-License-Identifier: GPL-2.0

//! What the GPU sees as memory: one address space for all that use it.

use kernel::{
    bindings,
    clk::Clk,
    device::Bound,
    dma::DmaAddress,
    error::to_result,
    io::{mem::IoMem, Io},
    iommu::pgtable::{prot, Config, IoPageTable, ARM32LPAES1},
    irq,
    maple_tree::MapleTreeAlloc,
    new_mutex,
    page::PAGE_SIZE,
    platform,
    pm_domain::PmDomain,
    prelude::*,
    sizes::SZ_16M,
    sync::{Arc, Mutex},
    time::{delay::udelay, Delta, Instant, Monotonic},
};

use crate::{
    hardware::{switch_clocks_off, switch_clocks_on},
    smmu::{self, Control, Table},
};

const SIZE: usize = 0x1000;
/// The number by which the secure firmware knows this translation unit.
const SECURE_ID: u32 = 18;
/// How long the unit may take to forget translations.
const FLUSH: Delta = Delta::from_millis(100);

/// The pages that buffers can be at. The first ones are left out, as a GPU address of 0 and a bit
/// is most likely a mistake.
const FIRST_PAGE: usize = SZ_16M / PAGE_SIZE;
const LAST_PAGE: usize = (1 << 32) / PAGE_SIZE - 1;

/// What the GPU may do with memory.
pub(crate) const READ: u32 = prot::READ;
pub(crate) const READ_WRITE: u32 = prot::READ | prot::WRITE;

struct Bank(IoMem<'static, SIZE>);

impl smmu::Bank for Bank {
    fn read32(&self, reg: usize) -> u32 {
        self.0.try_read32(reg).unwrap_or(0)
    }

    fn write32(&self, reg: usize, value: u32) {
        let _ = self.0.try_write32(value, reg);
    }

    fn write64(&self, reg: usize, value: u64) {
        let _ = self.0.try_write64(value, reg);
    }
}

/// The address space, with the unit that translates for the GPU.
///
/// The unit stays on for as long as the system is awake, whatever the GPU does.
#[pin_data]
pub(crate) struct Space {
    bank: Bank,
    clocks: [Clk; 2],
    table: IoPageTable<'static, ARM32LPAES1>,
    /// The pages that are taken.
    #[pin]
    pages: MapleTreeAlloc<()>,
    /// Whether the unit is on. Held while it forgets translations.
    #[pin]
    on: Mutex<bool>,
    _switch: PmDomain<'static>,
}

impl Space {
    /// Gets the translation unit from the node of `pdev`, and starts it.
    pub(crate) fn new(pdev: &'static platform::Device<Bound>) -> Result<Arc<Self>> {
        let dev = pdev.as_ref();
        // SAFETY: This may be called at any time.
        if !unsafe { bindings::qcom_scm_is_available() } {
            return Err(EPROBE_DEFER);
        }
        let mut switch = PmDomain::attach_by_name(dev, c"oxili_cx")?;
        let clocks = [
            Clk::get(dev, Some(c"iface"))?,
            Clk::get(dev, Some(c"mem_iface"))?,
        ];
        let bank = Bank(pdev.io_request_by_index(1).ok_or(ENODEV)?.iomap_sized()?);
        let table = IoPageTable::new(
            dev,
            Config {
                quirks: 0,
                pgsize_bitmap: PAGE_SIZE,
                ias: 32,
                oas: 40,
                coherent_walk: false,
            },
        )?;
        switch.hold(0)?;
        let space = Arc::pin_init(
            try_pin_init!(Self {
                bank,
                clocks,
                table,
                pages <- MapleTreeAlloc::new(),
                on <- new_mutex!(false),
                _switch: switch,
            }? Error),
            GFP_KERNEL,
        )?;
        space.start()?;
        Ok(space)
    }

    /// Switches the clocks of the unit on and sets it up.
    pub(crate) fn start(&self) -> Result {
        let mut on = self.on.lock();
        switch_clocks_on(&self.clocks)?;
        self.set_up()
            .inspect_err(|_| switch_clocks_off(&self.clocks))?;
        *on = true;
        Ok(())
    }

    /// Switches the clocks of the unit off. The GPU must be off.
    pub(crate) fn stop(&self) {
        let mut on = self.on.lock();
        if core::mem::take(&mut *on) {
            switch_clocks_off(&self.clocks);
        }
    }

    fn set_up(&self) -> Result {
        // SAFETY: The secure firmware is available, as `Self::new` checks.
        to_result(unsafe { bindings::qcom_scm_restore_sec_cfg(SECURE_ID, 0) })?;
        let tcr = self.table.tcr();
        let table = Table {
            // SAFETY: The table is only dropped with the driver, which stays bound.
            root: unsafe { self.table.ttbr() },
            control: Control {
                ips: tcr.ips,
                tg: tcr.tg,
                sh: tcr.sh,
                orgn: tcr.orgn,
                irgn: tcr.irgn,
                tsz: tcr.tsz,
            },
            attributes: self.table.mair(),
        };
        smmu::program(&self.bank, &table);
        self.flush(0, usize::MAX)
    }

    /// Has the unit, which must be on, forget what it knows of `pages` pages from `address` on. Only
    /// for the holder of the lock.
    fn flush(&self, address: u32, pages: usize) -> Result {
        let start = Instant::<Monotonic>::now();
        let done = smmu::flush_pages(&self.bank, address, pages, || {
            udelay(Delta::from_micros(1));
            start.elapsed() <= FLUSH
        });
        if done {
            Ok(())
        } else {
            Err(ETIMEDOUT)
        }
    }

    /// Finds a place for `size` bytes, which are whole pages.
    pub(crate) fn reserve(&self, size: usize) -> Result<u32> {
        let page = self
            .pages
            .alloc_range(size / PAGE_SIZE, (), FIRST_PAGE..=LAST_PAGE, GFP_KERNEL)
            .map_err(|_| ENOSPC)?;
        Ok((page * PAGE_SIZE) as u32)
    }

    /// Gives a place back, where nothing may be mapped.
    pub(crate) fn release(&self, address: u32) {
        self.pages.erase(address as usize / PAGE_SIZE);
    }

    /// Maps `size` bytes from `address` on, which is a place from [`Self::reserve`], to the memory
    /// of `parts`.
    pub(crate) fn map(
        &self,
        address: u32,
        size: usize,
        parts: impl Iterator<Item = (DmaAddress, usize)>,
        protection: u32,
    ) -> Result {
        let mut done = 0;
        let mapped = self.map_parts(address as usize, size, parts, protection, &mut done);
        if mapped.is_err() {
            self.unmap(address, done);
        }
        mapped
    }

    fn map_parts(
        &self,
        address: usize,
        size: usize,
        parts: impl Iterator<Item = (DmaAddress, usize)>,
        protection: u32,
        done: &mut usize,
    ) -> Result {
        for (memory, length) in parts {
            let end = *done + length.min(size - *done);
            let start = *done;
            while *done < end {
                // SAFETY: Only the owner of the place maps and unmaps it, and only once.
                let (count, result) = unsafe {
                    self.table.map_pages(
                        address + *done,
                        memory + (*done - start) as u64,
                        PAGE_SIZE,
                        (end - *done) / PAGE_SIZE,
                        protection,
                        GFP_KERNEL,
                    )
                };
                *done += count;
                result?;
                if count == 0 {
                    return Err(EINVAL);
                }
            }
        }
        if *done == size {
            Ok(())
        } else {
            Err(EINVAL)
        }
    }

    /// Takes back what [`Self::map`] did. The memory may be used for something else after this.
    pub(crate) fn unmap(&self, address: u32, size: usize) {
        let mut done = 0;
        while done < size {
            // SAFETY: As in `Self::map`. All of the range is mapped.
            let count = unsafe {
                self.table.unmap_pages(
                    address as usize + done,
                    PAGE_SIZE,
                    (size - done) / PAGE_SIZE,
                )
            };
            if count == 0 {
                break;
            }
            done += count;
        }
        let on = self.on.lock();
        // The unit starts without any translations.
        if *on && self.flush(address, size / PAGE_SIZE).is_err() {
            pr_err!("adreno504: the translation unit does not forget {address:x}\n");
        }
    }

    /// Maps memory of the driver's own for good, and returns where the GPU sees it.
    pub(crate) fn map_own(&self, memory: DmaAddress, size: usize, protection: u32) -> Result<u64> {
        let size = size.next_multiple_of(PAGE_SIZE);
        let address = self.reserve(size)?;
        self.map(address, size, core::iter::once((memory, size)), protection)
            .inspect_err(|_| self.release(address))?;
        Ok(address.into())
    }
}

/// Handles the interrupt of the translation unit.
pub(crate) struct Faults(pub(crate) Arc<Space>);

impl irq::Handler for Faults {
    fn handle(&self) -> irq::IrqReturn {
        let Some(fault) = smmu::take_fault(&self.0.bank) else {
            return irq::IrqReturn::None;
        };
        pr_err_ratelimited!(
            "adreno504: the GPU may not {} {:x} ({:x})\n",
            if fault.write { "write" } else { "read" },
            fault.address,
            fault.status
        );
        irq::IrqReturn::Handled
    }
}
