// SPDX-License-Identifier: GPL-2.0

//! The registers of the context bank through which the GPU sees memory.

const CONTROL: usize = 0x0;
const RESUME: usize = 0x8;
const TRANSLATION_CONTROL_2: usize = 0x10;
const TABLE_0: usize = 0x20;
const TABLE_1: usize = 0x28;
const TRANSLATION_CONTROL: usize = 0x30;
const ATTRIBUTES_LOW: usize = 0x38;
const ATTRIBUTES_HIGH: usize = 0x3c;
const FAULT_STATUS: usize = 0x58;
const FAULT_ADDRESS: usize = 0x60;
const FAULT_SYNDROME: usize = 0x68;
const FLUSH_ALL: usize = 0x618;
const FLUSH_PAGE: usize = 0x620;
const FLUSH_SYNC: usize = 0x7f0;
const FLUSH_STATUS: usize = 0x7f4;

/// Every bit of `FAULT_STATUS` that reports a fault.
const FAULTS: u32 = 0xc000_01fe;
/// Ends the access that faulted, rather than trying it again.
const RESUME_TERMINATE: u32 = 1;
const SYNDROME_WRITE: u32 = 1 << 4;

const CONTROL_ENABLE: u32 = 1 << 0;
const CONTROL_TEX_REMAP: u32 = 1 << 1;
const CONTROL_ACCESS_FLAG: u32 = 1 << 2;
const CONTROL_FAULT_REPORT: u32 = 1 << 5;
const CONTROL_FAULT_INTERRUPT: u32 = 1 << 6;
const CONTROL_FAULT_STALL: u32 = 1 << 7;
const CONTROL_ASID_PRIVATE: u32 = 1 << 12;

const SIGN_EXTENSION_UPSTREAM: u32 = 7 << 15;
const LONG_DESCRIPTORS: u32 = 1 << 31;
const TABLE_1_OFF: u32 = 1 << 23;

const PAGE_SHIFT: u32 = 12;
/// From this many pages on, flushing everything is quicker than flushing each.
const MANY_PAGES: usize = 64;

/// The registers of a context bank, by their offset in bytes.
pub(crate) trait Bank {
    fn read32(&self, reg: usize) -> u32;
    fn write32(&self, reg: usize, value: u32);
    fn write64(&self, reg: usize, value: u64);
}

/// How the tables are laid out and walked, as fields of the translation control registers.
pub(crate) struct Control {
    pub(crate) ips: u32,
    pub(crate) tg: u32,
    pub(crate) sh: u32,
    pub(crate) orgn: u32,
    pub(crate) irgn: u32,
    pub(crate) tsz: u32,
}

/// Page tables, by the address of the first.
pub(crate) struct Table {
    pub(crate) root: u64,
    pub(crate) control: Control,
    pub(crate) attributes: u64,
}

/// Sets the bank up to translate with `table`. It must be flushed before it is used.
pub(crate) fn program(bank: &impl Bank, table: &Table) {
    let Control {
        ips,
        tg,
        sh,
        orgn,
        irgn,
        tsz,
    } = table.control;
    bank.write32(CONTROL, 0);
    bank.write32(FAULT_ADDRESS, 0);
    bank.write32(FAULT_STATUS, FAULTS);
    bank.write64(TABLE_0, table.root);
    bank.write64(TABLE_1, 0);
    bank.write32(TRANSLATION_CONTROL_2, ips | SIGN_EXTENSION_UPSTREAM);
    bank.write32(
        TRANSLATION_CONTROL,
        tg << 14 | sh << 12 | orgn << 10 | irgn << 8 | tsz | TABLE_1_OFF | LONG_DESCRIPTORS,
    );
    bank.write32(ATTRIBUTES_LOW, table.attributes as u32);
    bank.write32(ATTRIBUTES_HIGH, (table.attributes >> 32) as u32);
    bank.write32(
        CONTROL,
        CONTROL_ENABLE
            | CONTROL_TEX_REMAP
            | CONTROL_ACCESS_FLAG
            | CONTROL_FAULT_REPORT
            | CONTROL_FAULT_INTERRUPT
            | CONTROL_FAULT_STALL
            | CONTROL_ASID_PRIVATE,
    );
}

/// Forgets all translations. Returns whether that ended before `wait`, called between looks,
/// returned false.
#[must_use]
pub(crate) fn flush_all(bank: &impl Bank, wait: impl FnMut() -> bool) -> bool {
    bank.write32(FLUSH_ALL, 0);
    sync(bank, wait)
}

/// Forgets the translations of `pages` pages from `address` on, as [`flush_all`] does.
#[must_use]
pub(crate) fn flush_pages(
    bank: &impl Bank,
    address: u32,
    pages: usize,
    wait: impl FnMut() -> bool,
) -> bool {
    if pages >= MANY_PAGES {
        return flush_all(bank, wait);
    }
    for page in 0..pages as u32 {
        bank.write32(FLUSH_PAGE, address + (page << PAGE_SHIFT));
    }
    sync(bank, wait)
}

fn sync(bank: &impl Bank, mut wait: impl FnMut() -> bool) -> bool {
    bank.write32(FLUSH_SYNC, 0);
    while bank.read32(FLUSH_STATUS) & 1 != 0 {
        if !wait() {
            return false;
        }
    }
    true
}

/// An access of the GPU to an address that it may not use so.
pub(crate) struct Fault {
    pub(crate) address: u64,
    pub(crate) status: u32,
    pub(crate) write: bool,
}

/// Returns the fault that the bank reports, if any, and has the GPU go on without that access.
pub(crate) fn take_fault(bank: &impl Bank) -> Option<Fault> {
    let status = bank.read32(FAULT_STATUS);
    if status & FAULTS == 0 {
        return None;
    }
    let address = u64::from(bank.read32(FAULT_ADDRESS + 4)) << 32;
    let fault = Fault {
        address: address | u64::from(bank.read32(FAULT_ADDRESS)),
        status,
        write: bank.read32(FAULT_SYNDROME) & SYNDROME_WRITE != 0,
    };
    bank.write32(FAULT_STATUS, status);
    bank.write32(RESUME, RESUME_TERMINATE);
    Some(fault)
}
