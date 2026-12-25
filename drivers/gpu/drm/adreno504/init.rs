// SPDX-License-Identifier: GPL-2.0

//! What the registers of the GPU are set to after each reset.

use super::{regs::*, ring::split};

/// The GPU's own memory: where it is in the GPU's address space, and its size.
pub(crate) const GMEM_BASE: u64 = 0x10_0000;
pub(crate) const GMEM_SIZE: u64 = 136 * 1024;
/// An address that no buffer has, and that the GPU's cache traps.
pub(crate) const TRAP_BASE: u64 = 0x0001_ffff_ffff_0000;

/// The registers of the GPU.
pub(crate) trait Registers {
    fn read(&self, reg: u32) -> u32;
    fn write(&self, reg: u32, value: u32);

    /// Clears the bits `clear` and then sets the bits `set`.
    fn modify(&self, reg: u32, clear: u32, set: u32) {
        self.write(reg, self.read(reg) & !clear | set);
    }

    /// Writes an address to the two registers from `reg` on.
    fn write_address(&self, reg: u32, address: u64) {
        let [low, high] = split(address);
        self.write(reg, low);
        self.write(reg + 1, high);
    }
}

/// Where the GPU finds the command ring and the microcode of its two engines.
pub(crate) struct Addresses {
    pub(crate) ring: u64,
    pub(crate) me: u64,
    pub(crate) pfp: u64,
}

const SHADER_CLOCK_OFF: u32 = 0x55;

/// Clock gating inside the GPU.
const CLOCK_GATING: [(u32, u32); 40] = [
    (RBBM_CLOCK_CNTL_SP0, 0x222_2222),
    (RBBM_CLOCK_CNTL2_SP0, 0x222_2220),
    (RBBM_CLOCK_HYST_SP0, 0xf3cf),
    (RBBM_CLOCK_DELAY_SP0, 0x80),
    (RBBM_CLOCK_CNTL_TP0, 0x2222_2222),
    (RBBM_CLOCK_CNTL2_TP0, 0x2222_2222),
    (RBBM_CLOCK_CNTL3_TP0, 0x2222),
    (RBBM_CLOCK_HYST_TP0, 0x7777_7777),
    (RBBM_CLOCK_HYST2_TP0, 0x7777_7777),
    (RBBM_CLOCK_HYST3_TP0, 0x7777),
    (RBBM_CLOCK_DELAY_TP0, 0x1111_1111),
    (RBBM_CLOCK_DELAY2_TP0, 0x1111_1111),
    (RBBM_CLOCK_DELAY3_TP0, 0x1111),
    (RBBM_CLOCK_CNTL2_UCHE, 0x2222_2222),
    (RBBM_CLOCK_CNTL3_UCHE, 0x2222_2222),
    (RBBM_CLOCK_CNTL4_UCHE, 0x22_2222),
    (RBBM_CLOCK_CNTL_UCHE, 0x2222_2222),
    (RBBM_CLOCK_HYST_UCHE, 0xff_fff4),
    (RBBM_CLOCK_DELAY_UCHE, 0x2),
    (RBBM_CLOCK_CNTL_RB0, 0x2222_2222),
    (RBBM_CLOCK_CNTL2_RB0, 0x22_2222),
    (RBBM_CLOCK_CNTL_CCU0, 0x2_2220),
    (RBBM_CLOCK_CNTL_RAC, 0x552_2222),
    (RBBM_CLOCK_CNTL2_RAC, 0x50_5555),
    (RBBM_CLOCK_HYST_RB_CCU0, 0x404_0404),
    (RBBM_CLOCK_HYST_RAC, 0x744_4044),
    (RBBM_CLOCK_DELAY_RB_CCU_L1_0, 0x2),
    (RBBM_CLOCK_DELAY_RAC, 0x1_0011),
    (RBBM_CLOCK_CNTL_TSE_RAS_RBBM, 0x422_2222),
    (RBBM_CLOCK_MODE_GPC, 0x222_2222),
    (RBBM_CLOCK_MODE_VFD, 0x2222),
    (RBBM_CLOCK_HYST_TSE_RAS_RBBM, 0x0),
    (RBBM_CLOCK_HYST_GPC, 0x410_4004),
    (RBBM_CLOCK_HYST_VFD, 0x0),
    (RBBM_CLOCK_DELAY_HLSQ, 0x0),
    (RBBM_CLOCK_DELAY_TSE_RAS_RBBM, 0x4000),
    (RBBM_CLOCK_DELAY_GPC, 0x200),
    (RBBM_CLOCK_DELAY_VFD, 0x2222),
    (RBBM_CLOCK_CNTL, 0xaaa8_aa00),
    (RBBM_ISDB_CNT, 0x182),
];

/// Registers that commands may not touch: the first, and how many, a power of two.
const PROTECTED: [(u32, u32); 18] = [
    (0x4, 4),
    (0x8, 8),
    (0x10, 16),
    (0x20, 32),
    (0x40, 64),
    (0x80, 64),
    (RBBM_SECVID_TSB_TRUSTED_BASE, 16),
    (RBBM_SECVID_TRUST_CNTL, 2),
    (0x800, 64),
    (0x840, 8),
    (0x880, 32),
    (0xaa0, 1),
    (0xcc0, 1),
    (0xcf0, 2),
    (0xe68, 8),
    (0xe70, 16),
    (0xe80, 16),
    (0x1_0000, 0x8000),
];

/// The registers that switch a block to addresses of 64 bits.
const ADDRESS_MODES: [u32; 12] = [
    CP_ADDR_MODE_CNTL,
    VSC_ADDR_MODE_CNTL,
    GRAS_ADDR_MODE_CNTL,
    RB_ADDR_MODE_CNTL,
    PC_ADDR_MODE_CNTL,
    HLSQ_ADDR_MODE_CNTL,
    VFD_ADDR_MODE_CNTL,
    VPC_ADDR_MODE_CNTL,
    UCHE_ADDR_MODE_CNTL,
    SP_ADDR_MODE_CNTL,
    TPL1_ADDR_MODE_CNTL,
    RBBM_SECVID_TSB_ADDR_MODE_CNTL,
];

/// Blocks reads and writes of `count` registers from `first` on.
const fn protect((first, count): (u32, u32)) -> u32 {
    3 << 29 | count.ilog2() << 24 | first << 2 & 0xf_ffff
}

/// Resets the GPU, whatever state it is in, and has it gate its clocks.
pub(crate) fn reset(gpu: &impl Registers) {
    gpu.write(RBBM_SW_RESET_CMD, 1);
    gpu.read(RBBM_SW_RESET_CMD);
    gpu.write(RBBM_SW_RESET_CMD, 0);
    // The input clock of the shader processor stands still meanwhile.
    gpu.write(RBBM_CLOCK_CNTL, SHADER_CLOCK_OFF);
    gate_clocks(gpu);
    gpu.modify(RBBM_CLOCK_CNTL, 0xff, 0);
}

fn gate_clocks(gpu: &impl Registers) {
    for (reg, value) in CLOCK_GATING {
        gpu.write(reg, value);
    }
}

/// Sets the GPU up after a reset, up to where its command processor runs and reads the ring.
pub(crate) fn configure(gpu: &impl Registers, at: &Addresses) {
    gpu.write(VBIF_ROUND_ROBIN_QOS_ARB, 3);
    gpu.write(RBBM_PERFCTR_GPU_BUSY_MASKED, !0);
    gpu.write(RBBM_AHB_CNTL0, 1);
    gpu.write(RBBM_INTERFACE_HANG_INT_CNTL, 1 << 30 | 0xffff);
    gpu.write(RBBM_PERFCTR_CNTL, 1);
    gpu.write(CP_PERFCTR_CP_SEL_0, 0);
    gpu.write(RBBM_PERFCTR_RBBM_SEL_0, 6);
    gpu.write(SP_PERFCTR_SP_SEL_0, 1);
    gpu.write(UCHE_CACHE_WAYS, 2);
    gpu.write_address(UCHE_TRAP_BASE, TRAP_BASE);
    gpu.write_address(UCHE_WRITE_THRU_BASE, TRAP_BASE);
    gpu.write_address(UCHE_GMEM_RANGE_MIN, GMEM_BASE);
    gpu.write_address(UCHE_GMEM_RANGE_MAX, GMEM_BASE + GMEM_SIZE - 1);
    gpu.write(CP_MEQ_THRESHOLDS, 0x20);
    gpu.write(CP_MERCIU_SIZE, 0x400);
    gpu.write(CP_ROQ_THRESHOLDS_2, 0x4000_0030);
    gpu.write(CP_ROQ_THRESHOLDS_1, 0x2010_0d0a);
    gpu.write(PC_DBG_ECO_CNTL, 0x100 << 11 | 0x100 << 22);
    gpu.modify(PC_DBG_ECO_CNTL, 0, 1 << 8);
    gpu.modify(RB_DBG_ECO_CNTL, 0, 1 << 9);
    gpu.write(UCHE_MODE_CNTL, 1 << 29);
    gpu.write(CP_CHICKEN_DBG, 1 << 25);
    gpu.write(RBBM_AHB_CNTL1, 0xa6ff_ffff);
    gate_clocks(gpu);
    gpu.write(RBBM_AHB_CNTL2, 0x3f);
    gpu.write(TPL1_MODE_CNTL, 1 << 7);
    gpu.write(RB_MODE_CNTL, 1 << 1);
    gpu.modify(VPC_DBG_ECO_CNTL, 0, 1 << 10);
    gpu.write(CP_PROTECT_CNTL, 7);
    for (reg, range) in (CP_PROTECT_0..).zip(PROTECTED) {
        gpu.write(reg, protect(range));
    }
    gpu.write(RBBM_SECVID_TSB_CNTL, 0);
    gpu.write_address(RBBM_SECVID_TSB_TRUSTED_BASE, 0);
    gpu.write(RBBM_SECVID_TSB_TRUSTED_SIZE, 0);
    for reg in ADDRESS_MODES {
        gpu.write(reg, 1);
    }
    gpu.modify(VPC_DBG_ECO_CNTL, 0, 1 << 23);
    gpu.modify(HLSQ_DBG_ECO_CNTL, 1 << 18, 0);
    gpu.write_address(CP_ME_INSTR_BASE, at.me);
    gpu.write_address(CP_PFP_INSTR_BASE, at.pfp);
    gpu.write_address(CP_RB_BASE, at.ring);
    gpu.write(CP_RB_CNTL, RING_CONTROL);
    gpu.write(RBBM_INT_0_MASK, interrupt::ENABLED);
    gpu.write(CP_PFP_ME_CNTL, 0);
}

/// The size of the ring and of what is read from it at once, as powers of two of 8 bytes, and that
/// the GPU does not write its reading position to memory.
const RING_CONTROL: u32 = (super::ring::WORDS / 2).ilog2() | (32u32 / 8).ilog2() << 8 | 1 << 27;

/// Takes the GPU out of the secure mode that a reset leaves it in. The ring must be idle.
pub(crate) fn leave_secure_mode(gpu: &impl Registers) {
    gpu.write(RBBM_SECVID_TRUST_CNTL, 0);
}
