// SPDX-License-Identifier: GPL-2.0

//! The registers of the GPU, its interrupt, and what supplies it.

use kernel::{
    clk::{Clk, Hertz},
    device::{Bound, Device},
    interconnect,
    io::{mem::IoMem, Io},
    new_spinlock_irq, platform,
    pm_domain::PmDomain,
    prelude::*,
    sync::{Arc, SpinLockIrq},
    time::{delay::udelay, Delta, Instant, Monotonic},
};

use crate::{
    init::Registers as _,
    power::{self, Part},
    regs::{interrupt, *},
};

const SIZE: usize = 0x4_0000;

/// The one speed of the GPU, and what it needs for that.
pub(crate) const SPEED: Hertz = Hertz(320_000_000);
const TIMER_SPEED: Hertz = Hertz(19_200_000);
/// The nominal level of the rail, as the firmware that controls it counts.
const RAIL_LEVEL: u32 = 256;
/// In kB/s.
const BANDWIDTH: u32 = 1_689_600;

/// Everything in the GPU that can be busy, but for the interface that the driver reads this with.
const BUSY: u32 = !1;
/// The ports through which the GPU reaches memory.
const PORTS: u32 = 7;
/// Tells the GPU that the driver has seen a failed register access.
const AHB_ERROR_SEEN: u32 = 1 << 4;
/// Set in `RBBM_STATUS3` while the GPU waits for a translation that failed.
const STALLED_ON_FAULT: u32 = 1 << 24;

/// How long the GPU may take to come to rest once it has nothing to do.
const REST: Delta = Delta::from_millis(2);

/// What the interrupt shares with the rest of the driver.
struct Line {
    /// Whether the registers can be used.
    awake: bool,
    /// The interrupts that nobody has taken yet.
    raised: u32,
}

/// The registers of the GPU, which may be used only while it is switched on.
#[pin_data]
pub(crate) struct Registers {
    memory: IoMem<'static, SIZE>,
    #[pin]
    line: SpinLockIrq<Line>,
}

impl crate::init::Registers for Registers {
    fn read(&self, reg: u32) -> u32 {
        self.memory.try_read32(reg as usize * 4).unwrap_or(!0)
    }

    fn write(&self, reg: u32, value: u32) {
        let _ = self.memory.try_write32(value, reg as usize * 4);
    }
}

impl Registers {
    /// Takes note of the interrupts that the GPU raises. Returns whether there are any.
    pub(crate) fn acknowledge(&self) -> bool {
        let mut line = self.line.lock();
        if !line.awake {
            return false;
        }
        let status = self.read(RBBM_INT_0_STATUS);
        self.write(RBBM_INT_CLEAR_CMD, status & !interrupt::AHB_ERROR);
        if status & interrupt::AHB_ERROR != 0 {
            // It is raised again at once if it is cleared before its cause.
            self.write(RBBM_AHB_CMD, AHB_ERROR_SEEN);
            self.write(RBBM_INT_CLEAR_CMD, interrupt::AHB_ERROR);
        }
        line.raised |= status;
        status != 0
    }

    /// Takes the interrupts that were raised since the last call.
    pub(crate) fn take_raised(&self) -> u32 {
        core::mem::take(&mut self.line.lock().raised)
    }

    /// Lets the interrupt use the registers.
    fn listen(&self) {
        *self.line.lock() = Line {
            awake: true,
            raised: 0,
        };
    }

    /// Ends all interrupts, and keeps the handler from the registers.
    fn silence(&self) {
        let mut line = self.line.lock();
        self.write(RBBM_INT_0_MASK, 0);
        line.awake = false;
    }

    /// Whether the GPU has read the ring up to `position` and has nothing left to do.
    fn is_idle(&self, position: u32) -> bool {
        self.read(CP_RB_RPTR) == position && self.read(RBBM_STATUS) & BUSY == 0
    }

    /// Waits until the GPU has run the ring up to `position`.
    pub(crate) fn wait_idle(&self, position: u32) -> Result {
        until(Delta::from_millis(100), || self.is_idle(position))
    }

    /// Whether the GPU waits for a translation that failed, and will go on by itself.
    pub(crate) fn is_stalled_on_fault(&self) -> bool {
        self.read(RBBM_STATUS3) & STALLED_ON_FAULT != 0
    }

    fn read_pair(&self, reg: u32) -> u64 {
        u64::from(self.read(reg)) | u64::from(self.read(reg + 1)) << 32
    }

    /// The time that the GPU has been on, in ticks of 19.2 MHz.
    pub(crate) fn timestamp(&self) -> u64 {
        self.read_pair(RBBM_ALWAYSON_COUNTER)
    }

    /// Logs what the GPU does.
    pub(crate) fn log(&self, dev: &Device, what: &str) {
        dev_err!(
            dev,
            "{what}: status {:08x} ring {:x}/{:x} ib1 {:x}/{:x} ib2 {:x}/{:x}\n",
            self.read(RBBM_STATUS),
            self.read(CP_RB_RPTR),
            self.read(CP_RB_WPTR),
            self.read_pair(CP_IB1_BASE),
            self.read(CP_IB1_BUFSZ),
            self.read_pair(CP_IB2_BASE),
            self.read(CP_IB2_BUFSZ)
        );
    }

    /// Logs what the command processor and the register bus complain about.
    pub(crate) fn log_errors(&self, raised: u32) {
        let errors = raised & interrupt::ENABLED & !(interrupt::JOB_DONE | interrupt::CP_SOFTWARE);
        if errors != 0 {
            pr_err_ratelimited!(
                "adreno504: errors {errors:x}: cp {:x} hw {:x} ahb {:x} protect {:x} bus {:x}\n",
                self.read(CP_INTERRUPT_STATUS),
                self.read(CP_HW_FAULT),
                self.read(CP_AHB_FAULT),
                self.read(CP_PROTECT_STATUS),
                self.read(RBBM_AHB_ERROR_STATUS)
            );
        }
    }
}

/// Waits, without sleeping, until `done`.
pub(crate) fn until(limit: Delta, mut done: impl FnMut() -> bool) -> Result {
    let start = Instant::<Monotonic>::now();
    while !done() {
        if start.elapsed() > limit {
            return if done() { Ok(()) } else { Err(ETIMEDOUT) };
        }
        udelay(Delta::from_micros(1));
    }
    Ok(())
}

/// The GPU with its supplies.
pub(crate) struct Machine {
    registers: Arc<Registers>,
    rail: PmDomain<'static>,
    memory: interconnect::Path<'static>,
    core: PmDomain<'static>,
    clocks: [Clk; 4],
    timer: usize,
}

impl Machine {
    /// Gets everything that the node of `pdev` refers to. The GPU stays off.
    pub(crate) fn get(pdev: &'static platform::Device<Bound>) -> Result<Self> {
        let dev = pdev.as_ref();
        let clock = |name| Clk::get(dev, Some(name));
        let clocks = [
            clock(c"core")?,
            clock(c"alt_mem_iface")?,
            clock(c"rbbmtimer")?,
            clock(c"alwayson")?,
        ];
        let mut machine = Self {
            rail: PmDomain::attach_by_name(dev, c"cx")?,
            memory: interconnect::Path::get(dev, Some(c"gfx-mem"))?.ok_or(ENODEV)?,
            core: PmDomain::attach_by_name(dev, c"gx")?,
            clocks,
            timer: 2,
            registers: Arc::pin_init(
                try_pin_init!(Registers {
                    memory: pdev.io_request_by_index(0).ok_or(ENODEV)?.iomap_sized()?,
                    line <- new_spinlock_irq!(Line {
                        awake: false,
                        raised: 0,
                    }),
                }? Error),
                GFP_KERNEL,
            )?,
        };
        machine.set_speed()?;
        Ok(machine)
    }

    pub(crate) fn registers(&self) -> Arc<Registers> {
        self.registers.clone()
    }

    /// Sets the speed of the clocks, once and for all.
    fn set_speed(&mut self) -> Result {
        use power::Hardware;

        self.switch_on(Part::Voltage)?;
        let set = self.clocks[0]
            .set_rate(SPEED)
            .and_then(|()| self.clocks[self.timer].set_rate(TIMER_SPEED));
        self.switch_off(Part::Voltage);
        set
    }
}

/// Switches on all of `clocks`, or none.
pub(crate) fn switch_clocks_on(clocks: &[Clk]) -> Result {
    for (on, clock) in clocks.iter().enumerate() {
        clock
            .prepare_enable()
            .inspect_err(|_| switch_clocks_off(&clocks[..on]))?;
    }
    Ok(())
}

pub(crate) fn switch_clocks_off(clocks: &[Clk]) {
    for clock in clocks.iter().rev() {
        clock.disable_unprepare();
    }
}

impl power::Hardware for Machine {
    type Error = Error;

    fn switch_on(&mut self, part: Part) -> Result {
        match part {
            Part::Voltage => self.rail.hold(RAIL_LEVEL),
            Part::Memory => self.memory.hold(0, BANDWIDTH),
            Part::Core => self.core.hold(0),
            Part::Clocks => {
                switch_clocks_on(&self.clocks)?;
                self.registers.listen();
                Ok(())
            }
        }
    }

    fn switch_off(&mut self, part: Part) {
        match part {
            Part::Voltage => self.rail.release(),
            Part::Memory => self.memory.release(),
            Part::Core => self.core.release(),
            Part::Clocks => switch_clocks_off(&self.clocks),
        }
    }

    fn quiesce(&mut self) -> Result {
        let gpu = &*self.registers;
        until(REST, || gpu.read(RBBM_STATUS) & BUSY == 0)?;
        gpu.write(VBIF_XIN_HALT_CTRL0, PORTS);
        let halted = until(REST, || gpu.read(VBIF_XIN_HALT_CTRL1) & PORTS == PORTS);
        gpu.write(VBIF_XIN_HALT_CTRL0, 0);
        halted?;
        gpu.silence();
        Ok(())
    }
}
