// SPDX-License-Identifier: GPL-2.0

//! The registers of the GPU, by their number of words from its base.

pub(crate) const RBBM_INTERFACE_HANG_INT_CNTL: u32 = 0x2f;
pub(crate) const RBBM_INT_CLEAR_CMD: u32 = 0x37;
pub(crate) const RBBM_INT_0_MASK: u32 = 0x38;
pub(crate) const RBBM_SW_RESET_CMD: u32 = 0x43;
pub(crate) const RBBM_CLOCK_CNTL_TP0: u32 = 0x4a;
pub(crate) const RBBM_CLOCK_CNTL2_TP0: u32 = 0x4e;
pub(crate) const RBBM_CLOCK_CNTL3_TP0: u32 = 0x52;
pub(crate) const RBBM_CLOCK_CNTL_UCHE: u32 = 0x5a;
pub(crate) const RBBM_CLOCK_CNTL2_UCHE: u32 = 0x5b;
pub(crate) const RBBM_CLOCK_CNTL3_UCHE: u32 = 0x5c;
pub(crate) const RBBM_CLOCK_CNTL4_UCHE: u32 = 0x5d;
pub(crate) const RBBM_CLOCK_HYST_UCHE: u32 = 0x5e;
pub(crate) const RBBM_CLOCK_DELAY_UCHE: u32 = 0x5f;
pub(crate) const RBBM_CLOCK_MODE_GPC: u32 = 0x60;
pub(crate) const RBBM_CLOCK_DELAY_GPC: u32 = 0x61;
pub(crate) const RBBM_CLOCK_HYST_GPC: u32 = 0x62;
pub(crate) const RBBM_CLOCK_CNTL_TSE_RAS_RBBM: u32 = 0x63;
pub(crate) const RBBM_CLOCK_HYST_TSE_RAS_RBBM: u32 = 0x64;
pub(crate) const RBBM_CLOCK_DELAY_TSE_RAS_RBBM: u32 = 0x65;
pub(crate) const RBBM_CLOCK_DELAY_HLSQ: u32 = 0x66;
pub(crate) const RBBM_CLOCK_CNTL: u32 = 0x67;
pub(crate) const RBBM_CLOCK_CNTL_SP0: u32 = 0x68;
pub(crate) const RBBM_CLOCK_CNTL2_SP0: u32 = 0x6c;
pub(crate) const RBBM_CLOCK_HYST_SP0: u32 = 0x70;
pub(crate) const RBBM_CLOCK_DELAY_SP0: u32 = 0x74;
pub(crate) const RBBM_CLOCK_CNTL_RB0: u32 = 0x78;
pub(crate) const RBBM_CLOCK_CNTL2_RB0: u32 = 0x7c;
pub(crate) const RBBM_CLOCK_HYST_RAC: u32 = 0x80;
pub(crate) const RBBM_CLOCK_DELAY_RAC: u32 = 0x81;
pub(crate) const RBBM_CLOCK_CNTL_CCU0: u32 = 0x82;
pub(crate) const RBBM_CLOCK_HYST_RB_CCU0: u32 = 0x86;
pub(crate) const RBBM_CLOCK_CNTL_RAC: u32 = 0x8a;
pub(crate) const RBBM_CLOCK_CNTL2_RAC: u32 = 0x8b;
pub(crate) const RBBM_CLOCK_DELAY_RB_CCU_L1_0: u32 = 0x8c;
pub(crate) const RBBM_CLOCK_HYST_VFD: u32 = 0x90;
pub(crate) const RBBM_CLOCK_MODE_VFD: u32 = 0x91;
pub(crate) const RBBM_CLOCK_DELAY_VFD: u32 = 0x92;
pub(crate) const RBBM_AHB_CNTL0: u32 = 0x93;
pub(crate) const RBBM_AHB_CNTL1: u32 = 0x94;
pub(crate) const RBBM_AHB_CNTL2: u32 = 0x95;
pub(crate) const RBBM_AHB_CMD: u32 = 0x96;
pub(crate) const RBBM_CLOCK_DELAY_TP0: u32 = 0xa4;
pub(crate) const RBBM_CLOCK_DELAY2_TP0: u32 = 0xa8;
pub(crate) const RBBM_CLOCK_DELAY3_TP0: u32 = 0xac;
pub(crate) const RBBM_CLOCK_HYST_TP0: u32 = 0xb0;
pub(crate) const RBBM_CLOCK_HYST2_TP0: u32 = 0xb4;
pub(crate) const RBBM_CLOCK_HYST3_TP0: u32 = 0xb8;
pub(crate) const RBBM_PERFCTR_CNTL: u32 = 0x464;
pub(crate) const RBBM_PERFCTR_RBBM_SEL_0: u32 = 0x46b;
pub(crate) const RBBM_PERFCTR_GPU_BUSY_MASKED: u32 = 0x46f;
pub(crate) const RBBM_ALWAYSON_COUNTER: u32 = 0x4d2;
pub(crate) const RBBM_INT_0_STATUS: u32 = 0x4e1;
pub(crate) const RBBM_AHB_ERROR_STATUS: u32 = 0x4f4;
pub(crate) const RBBM_STATUS: u32 = 0x4f5;
pub(crate) const RBBM_STATUS3: u32 = 0x530;
pub(crate) const RBBM_ISDB_CNT: u32 = 0x533;
pub(crate) const CP_RB_BASE: u32 = 0x800;
pub(crate) const CP_RB_CNTL: u32 = 0x802;
pub(crate) const CP_RB_RPTR: u32 = 0x806;
pub(crate) const CP_RB_WPTR: u32 = 0x807;
pub(crate) const CP_ROQ_THRESHOLDS_1: u32 = 0x81f;
pub(crate) const CP_ROQ_THRESHOLDS_2: u32 = 0x820;
pub(crate) const CP_MEQ_THRESHOLDS: u32 = 0x825;
pub(crate) const CP_MERCIU_SIZE: u32 = 0x826;
pub(crate) const CP_PFP_ME_CNTL: u32 = 0x832;
pub(crate) const CP_CHICKEN_DBG: u32 = 0x833;
pub(crate) const CP_PFP_INSTR_BASE: u32 = 0x835;
pub(crate) const CP_ME_INSTR_BASE: u32 = 0x838;
pub(crate) const CP_ADDR_MODE_CNTL: u32 = 0x860;
pub(crate) const CP_PROTECT_0: u32 = 0x880;
pub(crate) const CP_PROTECT_CNTL: u32 = 0x8a0;
pub(crate) const CP_INTERRUPT_STATUS: u32 = 0xb18;
pub(crate) const CP_HW_FAULT: u32 = 0xb1a;
pub(crate) const CP_AHB_FAULT: u32 = 0xb1b;
pub(crate) const CP_PROTECT_STATUS: u32 = 0xb1c;
pub(crate) const CP_IB1_BASE: u32 = 0xb1f;
pub(crate) const CP_IB1_BUFSZ: u32 = 0xb21;
pub(crate) const CP_IB2_BASE: u32 = 0xb22;
pub(crate) const CP_IB2_BUFSZ: u32 = 0xb24;
pub(crate) const CP_SCRATCH_2: u32 = 0xb7a;
pub(crate) const CP_PERFCTR_CP_SEL_0: u32 = 0xbb0;
pub(crate) const VSC_ADDR_MODE_CNTL: u32 = 0xbc1;
pub(crate) const GRAS_ADDR_MODE_CNTL: u32 = 0xc81;
pub(crate) const RB_DBG_ECO_CNTL: u32 = 0xcc4;
pub(crate) const RB_ADDR_MODE_CNTL: u32 = 0xcc5;
pub(crate) const RB_MODE_CNTL: u32 = 0xcc6;
pub(crate) const PC_DBG_ECO_CNTL: u32 = 0xd00;
pub(crate) const PC_ADDR_MODE_CNTL: u32 = 0xd01;
pub(crate) const HLSQ_DBG_ECO_CNTL: u32 = 0xe04;
pub(crate) const HLSQ_ADDR_MODE_CNTL: u32 = 0xe05;
pub(crate) const VFD_ADDR_MODE_CNTL: u32 = 0xe41;
pub(crate) const VPC_DBG_ECO_CNTL: u32 = 0xe60;
pub(crate) const VPC_ADDR_MODE_CNTL: u32 = 0xe61;
pub(crate) const UCHE_ADDR_MODE_CNTL: u32 = 0xe80;
pub(crate) const UCHE_MODE_CNTL: u32 = 0xe81;
pub(crate) const UCHE_WRITE_THRU_BASE: u32 = 0xe87;
pub(crate) const UCHE_TRAP_BASE: u32 = 0xe89;
pub(crate) const UCHE_GMEM_RANGE_MIN: u32 = 0xe8b;
pub(crate) const UCHE_GMEM_RANGE_MAX: u32 = 0xe8d;
pub(crate) const UCHE_CACHE_WAYS: u32 = 0xe96;
pub(crate) const SP_ADDR_MODE_CNTL: u32 = 0xec1;
pub(crate) const SP_PERFCTR_SP_SEL_0: u32 = 0xed0;
pub(crate) const TPL1_ADDR_MODE_CNTL: u32 = 0xf01;
pub(crate) const TPL1_MODE_CNTL: u32 = 0xf02;
pub(crate) const VBIF_ROUND_ROBIN_QOS_ARB: u32 = 0x3049;
pub(crate) const VBIF_XIN_HALT_CTRL0: u32 = 0x3080;
pub(crate) const VBIF_XIN_HALT_CTRL1: u32 = 0x3081;
pub(crate) const RBBM_SECVID_TRUST_CNTL: u32 = 0xf400;
pub(crate) const RBBM_SECVID_TSB_TRUSTED_BASE: u32 = 0xf800;
pub(crate) const RBBM_SECVID_TSB_TRUSTED_SIZE: u32 = 0xf802;
pub(crate) const RBBM_SECVID_TSB_CNTL: u32 = 0xf803;
pub(crate) const RBBM_SECVID_TSB_ADDR_MODE_CNTL: u32 = 0xf810;

/// Interrupts, as the bits of `RBBM_INT_0_MASK`, `RBBM_INT_0_STATUS` and `RBBM_INT_CLEAR_CMD`.
pub(crate) mod interrupt {
    pub(crate) const AHB_ERROR: u32 = 1 << 1;
    pub(crate) const TRANSFER_TIMEOUT: u32 = 1 << 2;
    pub(crate) const ME_SPLIT_TIMEOUT: u32 = 1 << 3;
    pub(crate) const PFP_SPLIT_TIMEOUT: u32 = 1 << 4;
    pub(crate) const ETS_SPLIT_TIMEOUT: u32 = 1 << 5;
    pub(crate) const ATB_ASYNC_OVERFLOW: u32 = 1 << 6;
    pub(crate) const CP_SOFTWARE: u32 = 1 << 8;
    pub(crate) const CP_ERROR: u32 = 1 << 9;
    pub(crate) const JOB_DONE: u32 = 1 << 20;
    pub(crate) const HANG: u32 = 1 << 23;
    pub(crate) const UCHE_OUT_OF_BOUNDS: u32 = 1 << 24;
    pub(crate) const VOLTAGE_DROOP: u32 = 1 << 28;
    /// The interrupts that the driver takes.
    pub(crate) const ENABLED: u32 = AHB_ERROR
        | TRANSFER_TIMEOUT
        | ME_SPLIT_TIMEOUT
        | PFP_SPLIT_TIMEOUT
        | ETS_SPLIT_TIMEOUT
        | ATB_ASYNC_OVERFLOW
        | CP_SOFTWARE
        | CP_ERROR
        | JOB_DONE
        | HANG
        | UCHE_OUT_OF_BOUNDS
        | VOLTAGE_DROOP;
}
