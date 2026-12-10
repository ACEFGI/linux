// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018, 2020-2021, The Linux Foundation. All rights reserved.
 *
 * Based on the downstream MDSS 12nm DSI PHY and PLL code: mdss_dsi_phy_12nm.c,
 * mdss-dsi-pll-12nm-util.c and mdss-dsi-pll-12nm.h (GPL-2.0-only).
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/of.h>

#include "dsi_phy.h"

#define DSIPHY_PLL_POWERUP_CTRL					0x034
#define DSIPHY_PLL_PROP_CHRG_PUMP_CTRL			0x038
#define DSIPHY_PLL_INTEG_CHRG_PUMP_CTRL			0x03c
#define DSIPHY_PLL_ANA_TST_LOCK_ST_OVR_CTRL	0x044
#define DSIPHY_PLL_VCO_CTRL				0x048
#define DSIPHY_PLL_GMP_CTRL_DIG_TST			0x04c
#define DSIPHY_PLL_PHA_ERR_CTRL_0			0x050
#define DSIPHY_PLL_LOCK_FILTER				0x054
#define DSIPHY_PLL_UNLOCK_FILTER			0x058
#define DSIPHY_PLL_INPUT_DIV_PLL_OVR			0x05c
#define DSIPHY_PLL_LOOP_DIV_RATIO_0			0x060
#define DSIPHY_PLL_INPUT_LOOP_DIV_RAT_CTRL		0x064
#define DSIPHY_PLL_PRO_DLY_RELOCK			0x06c
#define DSIPHY_PLL_CHAR_PUMP_BIAS_CTRL			0x070
#define DSIPHY_PLL_LOCK_DET_MODE_SEL			0x074
#define DSIPHY_PLL_ANA_PROG_CTRL			0x07c
#define DSIPHY_HS_FREQ_RAN_SEL				0x110
#define DSIPHY_SLEWRATE_FSM_OVR_CTRL			0x280
#define DSIPHY_SLEWRATE_DDL_LOOP_CTRL			0x28c
#define DSIPHY_SLEWRATE_DDL_CYC_FRQ_ADJ_0		0x290
#define DSIPHY_PLL_PHA_ERR_CTRL_1			0x2e4
#define DSIPHY_PLL_LOOP_DIV_RATIO_1			0x2e8
#define DSIPHY_SLEWRATE_DDL_CYC_FRQ_ADJ_1		0x328
#define DSIPHY_SSC0					0x394
#define DSIPHY_SSC7					0x3b0
#define DSIPHY_SSC8					0x3b4
#define DSIPHY_SSC1					0x398
#define DSIPHY_SSC2					0x39c
#define DSIPHY_SSC3					0x3a0
#define DSIPHY_SSC4					0x3a4
#define DSIPHY_SSC5					0x3a8
#define DSIPHY_SSC6					0x3ac
#define DSIPHY_SSC10					0x360
#define DSIPHY_SSC11					0x364
#define DSIPHY_SSC12					0x368
#define DSIPHY_SSC13					0x36c
#define DSIPHY_SSC14					0x370
#define DSIPHY_SSC15					0x374
#define DSIPHY_SSC7					0x3b0
#define DSIPHY_SSC8					0x3b4
#define DSIPHY_SSC9					0x3b8
#define DSIPHY_STAT0					0x3e0
#define DSIPHY_CTRL0					0x3e8
#define DSIPHY_SYS_CTRL					0x3f0
#define DSIPHY_PLL_CTRL					0x3f8

/*
 * Clock tree model for generating DSI byte clock and pclk for 12nm DSI PLL
 *
 *                    +---------------+
 *                    |    vco_clk    |
 *                    +-------+-------+
 *                            |
 *      +---------+---------+-+-------+---------+---------+
 *      |         |         |         |         |         |
 *  +---v---+ +---v---+ +---v---+ +---v---+ +---v---+ +---v---+
 *  | DIV(1)| | DIV(2)| | DIV(4)| | DIV(8)| |DIV(16)| |DIV(32)|
 *  +---+---+ +---+---+ +---+---+ +---+---+ +---+---+ +---+---+
 *      |         |         |         |         |         |
 *   +--v---------v---------v---------v---------v---------v--+
 *    \                    post_div_mux                     /
 *     +--------------------------+------------------------+
 *                                |  (bit clock / 2)
 *       +------------------------+------------------+
 *       |                                           |
 *  +----v----+                              +-------v-------+
 *  |  DIV-4  |                              |   (DIV + 1)   |
 *  +----+----+                              | DIV = 0...127 |
 *       |                                   +-------+-------+
 *       v                                           v
 *  byte_clk_src                dsi_pclk input to Clock Controller MND
 *
 * The hardware has a second, independent 1..32 divider mux in front of the
 * pixel divider (GP_CNTRL in PLL_CTRL). The bootloader always sets it to
 * the same value as the post divider, and that is all the stock kernel
 * ever runs with, so it is not modelled as a clock of its own: the commit
 * writes the post divider selection to both.
 */

#define POLL_SLEEP_US			100
#define POLL_TIMEOUT_US			25000

#define VCO_REF_CLK_RATE		19200000
#define VCO_MIN_RATE			1000000000
#define VCO_MAX_RATE			2000000000

#define PIXEL_DIV_MAX			128

/* Register values derived from the requested rate and dividers */
struct dsi_pll_config {
	u32 hsfreqrange;
	u32 vco_cntrl;
	u32 cpbias_cntrl;
	u32 osc_freq_target;
	u32 m_div;
	u32 fsm_ovr_ctrl;

	bool enable_ssc;
	u32 ssc_freq;
	u32 ssc_offset;

	u32 mpll_ssc_peak_i;
	u32 mpll_stepsize_i;
	u32 mpll_mint_i;
	u32 mpll_frac_den;
	u32 mpll_frac_quot_i;
	u32 mpll_frac_rem;
};

/*
 * The clock ops only record what was asked for (VCO rate, post divider,
 * pixel divider). dsi_pll_12nm_vco_prepare() writes the whole configuration
 * and then starts the PLL, every time: the registers do not survive a PHY
 * reset, several of them depend on more than one of the three settings, and
 * rewriting them under a running PLL stops its outputs.
 */
struct dsi_pll_12nm {
	struct clk_hw clk_hw;
	struct clk_hw postdiv_mux_hw;
	struct clk_hw pixel_div_hw;

	struct msm_dsi_phy *phy;

	unsigned long vco_rate;
	u8 post_div_mux;	/* bit clock / 2 = VCO >> post_div_mux */
	u8 pixel_div;		/* 1..PIXEL_DIV_MAX */
};

#define to_pll_12nm(x)	container_of(x, struct dsi_pll_12nm, clk_hw)
#define postdiv_to_pll_12nm(x) \
	container_of(x, struct dsi_pll_12nm, postdiv_mux_hw)
#define pixel_div_to_pll_12nm(x) \
	container_of(x, struct dsi_pll_12nm, pixel_div_hw)

static bool pll_12nm_poll_for_ready(struct dsi_pll_12nm *pll_12nm)
{
	u32 status;

	return !readl_poll_timeout(pll_12nm->phy->pll_base + DSIPHY_STAT0,
				   status, status & BIT(1),
				   POLL_SLEEP_US, POLL_TIMEOUT_US);
}

/*
 * Register value calculation
 */

static u32 _get_hsfreqrange(u64 target_freq)
{
	u64 bitclk_rate_mhz = div_u64((target_freq * 2), 1000000);

	if (bitclk_rate_mhz >= 80 && bitclk_rate_mhz < 90)
		return 0x00;
	else if (bitclk_rate_mhz >= 90 && bitclk_rate_mhz < 100)
		return 0x10;
	else if (bitclk_rate_mhz >= 100 && bitclk_rate_mhz < 110)
		return  0x20;
	else if (bitclk_rate_mhz >= 110 && bitclk_rate_mhz < 120)
		return  0x30;
	else if (bitclk_rate_mhz >= 120 && bitclk_rate_mhz < 130)
		return  0x01;
	else if (bitclk_rate_mhz >= 130 && bitclk_rate_mhz < 140)
		return  0x11;
	else if (bitclk_rate_mhz >= 140 && bitclk_rate_mhz < 150)
		return  0x21;
	else if (bitclk_rate_mhz >= 150 && bitclk_rate_mhz < 160)
		return  0x31;
	else if (bitclk_rate_mhz >= 160 && bitclk_rate_mhz < 170)
		return  0x02;
	else if (bitclk_rate_mhz >= 170 && bitclk_rate_mhz < 180)
		return  0x12;
	else if (bitclk_rate_mhz >= 180 && bitclk_rate_mhz < 190)
		return  0x22;
	else if (bitclk_rate_mhz >= 190 && bitclk_rate_mhz < 205)
		return  0x32;
	else if (bitclk_rate_mhz >= 205 && bitclk_rate_mhz < 220)
		return  0x03;
	else if (bitclk_rate_mhz >= 220 && bitclk_rate_mhz < 235)
		return  0x13;
	else if (bitclk_rate_mhz >= 235 && bitclk_rate_mhz < 250)
		return  0x23;
	else if (bitclk_rate_mhz >= 250 && bitclk_rate_mhz < 275)
		return  0x33;
	else if (bitclk_rate_mhz >= 275 && bitclk_rate_mhz < 300)
		return  0x04;
	else if (bitclk_rate_mhz >= 300 && bitclk_rate_mhz < 325)
		return  0x14;
	else if (bitclk_rate_mhz >= 325 && bitclk_rate_mhz < 350)
		return  0x25;
	else if (bitclk_rate_mhz >= 350 && bitclk_rate_mhz < 400)
		return  0x35;
	else if (bitclk_rate_mhz >= 400 && bitclk_rate_mhz < 450)
		return  0x05;
	else if (bitclk_rate_mhz >= 450 && bitclk_rate_mhz < 500)
		return  0x16;
	else if (bitclk_rate_mhz >= 500 && bitclk_rate_mhz < 550)
		return  0x26;
	else if (bitclk_rate_mhz >= 550 && bitclk_rate_mhz < 600)
		return  0x37;
	else if (bitclk_rate_mhz >= 600 && bitclk_rate_mhz < 650)
		return  0x07;
	else if (bitclk_rate_mhz >= 650 && bitclk_rate_mhz < 700)
		return  0x18;
	else if (bitclk_rate_mhz >= 700 && bitclk_rate_mhz < 750)
		return  0x28;
	else if (bitclk_rate_mhz >= 750 && bitclk_rate_mhz < 800)
		return  0x39;
	else if (bitclk_rate_mhz >= 800 && bitclk_rate_mhz < 850)
		return  0x09;
	else if (bitclk_rate_mhz >= 850 && bitclk_rate_mhz < 900)
		return  0x19;
	else if (bitclk_rate_mhz >= 900 && bitclk_rate_mhz < 950)
		return  0x29;
	else if (bitclk_rate_mhz >= 950 && bitclk_rate_mhz < 1000)
		return  0x3a;
	else if (bitclk_rate_mhz >= 1000 && bitclk_rate_mhz < 1050)
		return  0x0a;
	else if (bitclk_rate_mhz >= 1050 && bitclk_rate_mhz < 1100)
		return  0x1a;
	else if (bitclk_rate_mhz >= 1100 && bitclk_rate_mhz < 1150)
		return  0x2a;
	else if (bitclk_rate_mhz >= 1150 && bitclk_rate_mhz < 1200)
		return  0x3b;
	else if (bitclk_rate_mhz >= 1200 && bitclk_rate_mhz < 1250)
		return  0x0b;
	else if (bitclk_rate_mhz >= 1250 && bitclk_rate_mhz < 1300)
		return  0x1b;
	else if (bitclk_rate_mhz >= 1300 && bitclk_rate_mhz < 1350)
		return  0x2b;
	else if (bitclk_rate_mhz >= 1350 && bitclk_rate_mhz < 1400)
		return  0x3c;
	else if (bitclk_rate_mhz >= 1400 && bitclk_rate_mhz < 1450)
		return  0x0c;
	else if (bitclk_rate_mhz >= 1450 && bitclk_rate_mhz < 1500)
		return  0x1c;
	else if (bitclk_rate_mhz >= 1500 && bitclk_rate_mhz < 1550)
		return  0x2c;
	else if (bitclk_rate_mhz >= 1550 && bitclk_rate_mhz < 1600)
		return  0x3d;
	else if (bitclk_rate_mhz >= 1600 && bitclk_rate_mhz < 1650)
		return  0x0d;
	else if (bitclk_rate_mhz >= 1650 && bitclk_rate_mhz < 1700)
		return  0x1d;
	else if (bitclk_rate_mhz >= 1700 && bitclk_rate_mhz < 1750)
		return  0x2e;
	else if (bitclk_rate_mhz >= 1750 && bitclk_rate_mhz < 1800)
		return  0x3e;
	else if (bitclk_rate_mhz >= 1800 && bitclk_rate_mhz < 1850)
		return  0x0e;
	else if (bitclk_rate_mhz >= 1850 && bitclk_rate_mhz < 1900)
		return  0x1e;
	else if (bitclk_rate_mhz >= 1900 && bitclk_rate_mhz < 1950)
		return  0x2f;
	else if (bitclk_rate_mhz >= 1950 && bitclk_rate_mhz < 2000)
		return  0x3f;
	else if (bitclk_rate_mhz >= 2000 && bitclk_rate_mhz < 2050)
		return  0x0f;
	else if (bitclk_rate_mhz >= 2050 && bitclk_rate_mhz < 2100)
		return  0x40;
	else if (bitclk_rate_mhz >= 2100 && bitclk_rate_mhz < 2150)
		return  0x41;
	else if (bitclk_rate_mhz >= 2150 && bitclk_rate_mhz < 2200)
		return  0x42;
	else if (bitclk_rate_mhz >= 2200 && bitclk_rate_mhz <= 2249)
		return  0x43;
	else if (bitclk_rate_mhz > 2249 && bitclk_rate_mhz < 2300)
		return  0x44;
	else if (bitclk_rate_mhz >= 2300 && bitclk_rate_mhz < 2350)
		return  0x45;
	else if (bitclk_rate_mhz >= 2350 && bitclk_rate_mhz < 2400)
		return  0x46;
	else if (bitclk_rate_mhz >= 2400 && bitclk_rate_mhz < 2450)
		return  0x47;
	else if (bitclk_rate_mhz >= 2450 && bitclk_rate_mhz < 2500)
		return  0x48;
	else
		return  0x49;
}

static u32 _get_osc_freq_target(u64 target_freq)
{
	u64 target_freq_mhz = div_u64(target_freq, 1000000);

	if (target_freq_mhz <= 1000)
		return 1315;
	else if (target_freq_mhz > 1000 && target_freq_mhz <= 1500)
		return 1839;
	else
		return 0;
}

static u32 _get_fsm_ovr_ctrl(u64 target_freq)
{
	u64 bitclk_rate_mhz = div_u64((target_freq * 2), 1000000);

	if (bitclk_rate_mhz > 1500 && bitclk_rate_mhz <= 2500)
		return 0;
	else
		return BIT(6);
}

static u32 _get_multi_intX100(u64 vco_rate, u32 *rem)
{
	u32 reminder = 0;
	u64 temp = 0;
	const u32 ref_clk_rate = VCO_REF_CLK_RATE, quarterX100 = 25;

	temp = div_u64_rem(vco_rate, ref_clk_rate, &reminder);
	temp *= 100;

	/*
	 * Multiplication integer needs to be floored in steps of 0.25
	 * Hence multi_intX100 needs to be rounded off in steps of 25
	 */
	if (reminder < (ref_clk_rate / 4)) {
		*rem = reminder;
		return temp;
	} else if ((reminder >= (ref_clk_rate / 4)) &&
		reminder < (ref_clk_rate / 2)) {
		*rem = (reminder - (ref_clk_rate / 4));
		return (temp + quarterX100);
	} else if ((reminder >= (ref_clk_rate / 2)) &&
		(reminder < ((3 * ref_clk_rate) / 4))) {
		*rem = (reminder - (ref_clk_rate / 2));
		return (temp + (quarterX100 * 2));
	}

	*rem = (reminder - ((3 * ref_clk_rate) / 4));
	return (temp + (quarterX100 * 3));
}

static u32 __calc_gcd(u32 num1, u32 num2)
{
	if (num2 != 0)
		return __calc_gcd(num2, (num1 % num2));
	else
		return num1;
}

static void _get_vco_cntrl(u64 target_freq, u32 post_div_mux,
			   u32 *vco_cntrl, u32 *cpbias_cntrl)
{
	u64 target_freq_mhz = div_u64(target_freq, 1000000);

	switch (post_div_mux) {
	case 0:
		*vco_cntrl = 0x00;
		*cpbias_cntrl = 0;
		break;
	case 1:
		*vco_cntrl = 0x30;
		*cpbias_cntrl = 1;
		break;
	case 2:
		*vco_cntrl = 0x10;
		*cpbias_cntrl = 0;
		break;
	case 3:
		*vco_cntrl = 0x20;
		*cpbias_cntrl = 0;
		break;
	case 4:
		*vco_cntrl = 0x30;
		*cpbias_cntrl = 0;
		break;
	default:
		*vco_cntrl = 0x00;
		*cpbias_cntrl = 1;
		break;
	}

	if (target_freq_mhz <= 1250 && target_freq_mhz >= 1092)
		*vco_cntrl |= 2;
	else if (target_freq_mhz < 1092 && target_freq_mhz >= 950)
		*vco_cntrl |= 3;
	else if (target_freq_mhz < 950 && target_freq_mhz >= 712)
		*vco_cntrl |= 1;
	else if (target_freq_mhz < 712 && target_freq_mhz >= 546)
		*vco_cntrl |= 2;
	else if (target_freq_mhz < 546 && target_freq_mhz >= 475)
		*vco_cntrl |= 3;
	else if (target_freq_mhz < 475 && target_freq_mhz >= 356)
		*vco_cntrl |= 1;
	else if (target_freq_mhz < 356 && target_freq_mhz >= 273)
		*vco_cntrl |= 2;
	else if (target_freq_mhz < 273 && target_freq_mhz >= 237)
		*vco_cntrl |= 3;
	else if (target_freq_mhz < 237 && target_freq_mhz >= 178)
		*vco_cntrl |= 1;
	else if (target_freq_mhz < 178 && target_freq_mhz >= 136)
		*vco_cntrl |= 2;
	else if (target_freq_mhz < 136 && target_freq_mhz >= 118)
		*vco_cntrl |= 3;
	else if (target_freq_mhz < 118 && target_freq_mhz >= 89)
		*vco_cntrl |= 1;
	else if (target_freq_mhz < 89 && target_freq_mhz >= 68)
		*vco_cntrl |= 2;
	else if (target_freq_mhz < 68 && target_freq_mhz >= 57)
		*vco_cntrl |= 3;
	else if (target_freq_mhz < 57 && target_freq_mhz >= 44)
		*vco_cntrl |= 1;
	else
		*vco_cntrl |= 2;
}

static void pll_12nm_ssc_param_calc(u64 vco_rate, struct dsi_pll_config *config)
{
	u64 multi_intX100 = 0, temp = 0;
	u32 temp_rem1 = 0, temp_rem2 = 0;
	const u64 power_2_17 = 131072, power_2_10 = 1024;
	const u32 ref_clk_rate = VCO_REF_CLK_RATE;

	multi_intX100 = _get_multi_intX100(vco_rate, &temp_rem1);

	/* Calculation for mpll_ssc_peak_i */
	temp = (multi_intX100 * config->ssc_offset * power_2_17);
	temp = div_u64(temp, 100); /* 100 div for multi_intX100 */
	config->mpll_ssc_peak_i =
		(u32) div_u64(temp, 1000000); /*10^6 for SSC PPM */

	/* Calculation for mpll_stepsize_i */
	config->mpll_stepsize_i = (u32) div_u64((config->mpll_ssc_peak_i *
		config->ssc_freq * power_2_10), ref_clk_rate);

	/* Calculation for mpll_mint_i */
	config->mpll_mint_i = (u32) (div_u64((multi_intX100 * 4), 100) - 32);

	/* Calculation for mpll_frac_den */
	config->mpll_frac_den = (u32) div_u64(ref_clk_rate,
		__calc_gcd((u32)vco_rate, ref_clk_rate));

	/* Calculation for mpll_frac_quot_i */
	temp = (temp_rem1 * power_2_17);
	config->mpll_frac_quot_i =
		(u32) div_u64_rem(temp, ref_clk_rate, &temp_rem2);

	/* Calculation for mpll_frac_rem */
	config->mpll_frac_rem = (u32) div_u64(((u64)temp_rem2 *
		config->mpll_frac_den), ref_clk_rate);
}

static void pll_12nm_calc_config(struct dsi_pll_12nm *pll_12nm,
				 struct dsi_pll_config *config)
{
	u64 vco_rate = pll_12nm->vco_rate;
	u64 target_freq = vco_rate >> pll_12nm->post_div_mux;

	memset(config, 0, sizeof(*config));

	config->hsfreqrange = _get_hsfreqrange(target_freq);
	_get_vco_cntrl(target_freq, pll_12nm->post_div_mux,
		       &config->vco_cntrl, &config->cpbias_cntrl);
	config->osc_freq_target = _get_osc_freq_target(target_freq);
	config->m_div = (u32) div_u64(vco_rate * 4, VCO_REF_CLK_RATE);
	config->fsm_ovr_ctrl = _get_fsm_ovr_ctrl(target_freq);

	/* Downstream: qcom,dsi-pll-ssc-en, 31.5 kHz, 5000 ppm */
	config->enable_ssc = true;
	config->ssc_freq = 31500;
	config->ssc_offset = 5000;
	pll_12nm_ssc_param_calc(vco_rate, config);
}

static void pll_12nm_ssc_commit(struct dsi_pll_12nm *pll_12nm,
				struct dsi_pll_config *config)
{
	void __iomem *base = pll_12nm->phy->pll_base;

	writel(0x27, base + DSIPHY_SSC0);
	writel(config->mpll_mint_i & 0xff, base + DSIPHY_SSC7);
	writel((config->mpll_mint_i & 0xff00) >> 8, base + DSIPHY_SSC8);
	writel(config->mpll_ssc_peak_i & 0xff, base + DSIPHY_SSC1);
	writel((config->mpll_ssc_peak_i & 0xff00) >> 8, base + DSIPHY_SSC2);
	writel((config->mpll_ssc_peak_i & 0xf0000) >> 16, base + DSIPHY_SSC3);
	writel(config->mpll_stepsize_i & 0xff, base + DSIPHY_SSC4);
	writel((config->mpll_stepsize_i & 0xff00) >> 8, base + DSIPHY_SSC5);
	writel((config->mpll_stepsize_i & 0x1f0000) >> 16, base + DSIPHY_SSC6);
	writel(config->mpll_frac_quot_i & 0xff, base + DSIPHY_SSC10);
	writel((config->mpll_frac_quot_i & 0xff00) >> 8, base + DSIPHY_SSC11);
	writel(config->mpll_frac_rem & 0xff, base + DSIPHY_SSC12);
	writel((config->mpll_frac_rem & 0xff00) >> 8, base + DSIPHY_SSC13);
	writel(config->mpll_frac_den & 0xff, base + DSIPHY_SSC14);
	writel((config->mpll_frac_den & 0xff00) >> 8, base + DSIPHY_SSC15);
}

/*
 * The whole PLL configuration, in the order of the downstream
 * pll_db_commit_12nm(). The general-purpose (pixel) clock path uses the
 * same VCO divider as the bit clock, as the bootloader programs it, so
 * the pixel divider always divides bit clock / 2.
 */
static void pll_12nm_commit(struct dsi_pll_12nm *pll_12nm,
			    struct dsi_pll_config *config)
{
	void __iomem *base = pll_12nm->phy->pll_base;

	writel(0x01, base + DSIPHY_CTRL0);
	writel(0x05, base + DSIPHY_PLL_CTRL);
	writel(0x01, base + DSIPHY_SLEWRATE_DDL_LOOP_CTRL);
	writel((config->hsfreqrange & 0x7f) | BIT(7),
	       base + DSIPHY_HS_FREQ_RAN_SEL);
	writel((config->vco_cntrl & 0x3f) | BIT(6),
	       base + DSIPHY_PLL_VCO_CTRL);
	writel(config->osc_freq_target & 0x7f,
	       base + DSIPHY_SLEWRATE_DDL_CYC_FRQ_ADJ_0);
	writel((config->osc_freq_target & 0xf80) >> 7,
	       base + DSIPHY_SLEWRATE_DDL_CYC_FRQ_ADJ_1);
	writel(0x30, base + DSIPHY_PLL_INPUT_LOOP_DIV_RAT_CTRL);
	writel(config->m_div & 0x3f, base + DSIPHY_PLL_LOOP_DIV_RATIO_0);
	writel((config->m_div & 0xfc0) >> 6,
	       base + DSIPHY_PLL_LOOP_DIV_RATIO_1);
	writel(0x60, base + DSIPHY_PLL_INPUT_DIV_PLL_OVR);
	writel(0x05, base + DSIPHY_PLL_PROP_CHRG_PUMP_CTRL);	/* prop_cntrl */
	writel(0x00, base + DSIPHY_PLL_INTEG_CHRG_PUMP_CTRL);	/* int_cntrl */
	writel(0x1 << 4, base + DSIPHY_PLL_GMP_CTRL_DIG_TST);	/* gmp_cntrl */
	writel(((config->cpbias_cntrl & 0x1) << 6) | BIT(4),
	       base + DSIPHY_PLL_CHAR_PUMP_BIAS_CTRL);
	writel(((pll_12nm->post_div_mux & 0x7) << 5) | 0x5,
	       base + DSIPHY_PLL_CTRL);
	writel((pll_12nm->pixel_div - 1) & 0x7f, base + DSIPHY_SSC9);
	writel(0x03, base + DSIPHY_PLL_ANA_PROG_CTRL);
	writel(0x50, base + DSIPHY_PLL_ANA_TST_LOCK_ST_OVR_CTRL);
	writel(config->fsm_ovr_ctrl, base + DSIPHY_SLEWRATE_FSM_OVR_CTRL);
	writel(0x01, base + DSIPHY_PLL_PHA_ERR_CTRL_0);
	writel(0x00, base + DSIPHY_PLL_PHA_ERR_CTRL_1);
	writel(0xff, base + DSIPHY_PLL_LOCK_FILTER);
	writel(0x03, base + DSIPHY_PLL_UNLOCK_FILTER);
	writel(0x0c, base + DSIPHY_PLL_PRO_DLY_RELOCK);
	writel(0x02, base + DSIPHY_PLL_LOCK_DET_MODE_SEL);

	if (config->enable_ssc)
		pll_12nm_ssc_commit(pll_12nm, config);

	wmb(); /* make sure register committed before preparing the clocks */
}

static void dsi_12nm_phy_hstx_drv_ctrl(struct msm_dsi_phy *phy, bool enable);

/*
 * VCO
 */

static int dsi_pll_12nm_clk_set_rate(struct clk_hw *hw, unsigned long rate,
			unsigned long parent_rate)
{
	to_pll_12nm(hw)->vco_rate = rate;

	return 0;
}

static unsigned long dsi_pll_12nm_clk_recalc_rate(struct clk_hw *hw,
					unsigned long parent_rate)
{
	return to_pll_12nm(hw)->vco_rate;
}

static int dsi_pll_12nm_clk_determine_rate(struct clk_hw *hw,
					   struct clk_rate_request *req)
{
	struct dsi_pll_12nm *pll_12nm = to_pll_12nm(hw);

	req->rate = clamp_t(unsigned long, req->rate,
			    pll_12nm->phy->cfg->min_pll_rate,
			    pll_12nm->phy->cfg->max_pll_rate);

	return 0;
}

static int dsi_pll_12nm_vco_prepare(struct clk_hw *hw)
{
	struct dsi_pll_12nm *pll_12nm = to_pll_12nm(hw);
	struct device *dev = &pll_12nm->phy->pdev->dev;
	void __iomem *base = pll_12nm->phy->pll_base;
	struct dsi_pll_config config;
	u32 sys_ctrl, data;

	if (unlikely(pll_12nm->phy->pll_on))
		return 0;

	/*
	 * No rate has been requested yet, so there is nothing to lock to.
	 * This happens when a consumer that kept the bootloader's link
	 * clocks enabled (simple-framebuffer) is reparented to this PLL at
	 * registration. Leave the hardware alone and let the clk core keep
	 * its counts balanced; the DSI host sets a rate before it prepares
	 * the link clocks.
	 */
	if (!pll_12nm->vco_rate) {
		dev_dbg(dev, "PLL prepare without a rate: hardware untouched\n");
		return 0;
	}

	sys_ctrl = readl(base + DSIPHY_SYS_CTRL);

	/*
	 * Unprepare forces the PLL off through POWERUP_CTRL. Hand control
	 * back to SYS_CTRL, whether or not the PHY was reset in between
	 * (downstream does this only when SYS_CTRL still has BIT(7) set).
	 */
	data = readl(base + DSIPHY_PLL_POWERUP_CTRL);
	data &= ~BIT(1); /* remove ONPLL_OVR_EN bit */
	data |= 0x1; /* set ONPLL_OVN to 0x1 */
	writel(data, base + DSIPHY_PLL_POWERUP_CTRL);
	ndelay(500); /* h/w recommended delay */

	pll_12nm_calc_config(pll_12nm, &config);
	pll_12nm_commit(pll_12nm, &config);

	writel(0x49, base + DSIPHY_SYS_CTRL);
	wmb(); /* make sure register committed before enabling branch clocks */
	udelay(5); /* h/w recommended delay */
	writel(0xc9, base + DSIPHY_SYS_CTRL);
	wmb(); /* make sure register committed before enabling branch clocks */
	udelay(50); /* h/w recommended delay */

	if (!pll_12nm_poll_for_ready(pll_12nm)) {
		dev_err(dev,
			"DSI PLL lock failed: vco %lu, postdiv mux %u, pixel div %u, STAT0 %#x, SYS_CTRL %#x -> %#x, POWERUP_CTRL %#x\n",
			pll_12nm->vco_rate, pll_12nm->post_div_mux,
			pll_12nm->pixel_div, readl(base + DSIPHY_STAT0),
			sys_ctrl, readl(base + DSIPHY_SYS_CTRL),
			readl(base + DSIPHY_PLL_POWERUP_CTRL));
		return -EINVAL;
	}

	dev_dbg(dev,
		"DSI PLL locked: vco %lu, postdiv mux %u, pixel div %u, hsfreqrange %#x, vco_cntrl %#x, m_div %u, SYS_CTRL was %#x\n",
		pll_12nm->vco_rate, pll_12nm->post_div_mux, pll_12nm->pixel_div,
		config.hsfreqrange, config.vco_cntrl, config.m_div, sys_ctrl);

	pll_12nm->phy->pll_on = true;

	return 0;
}

static void dsi_pll_12nm_vco_unprepare(struct clk_hw *hw)
{
	struct dsi_pll_12nm *pll_12nm = to_pll_12nm(hw);
	void __iomem *base = pll_12nm->phy->pll_base;
	u32 data = 0;

	if (unlikely(!pll_12nm->phy->pll_on))
		return;

	data = readl(base + DSIPHY_SSC0);
	data &= ~BIT(6); /* disable GP_CLK_EN */
	writel(data, base + DSIPHY_SSC0);
	ndelay(500);

	data = readl(base + DSIPHY_PLL_CTRL);
	data &= ~0x03; /* remove CLK_SEL bits */
	writel(data, base + DSIPHY_PLL_CTRL);
	ndelay(500);

	data = readl(base + DSIPHY_PLL_POWERUP_CTRL);
	data &= ~0x1; /* remove ONPLL_OVR bit */
	data |= BIT(1); /* set ONPLL_OVR_EN to 0x1 */
	writel(data, base + DSIPHY_PLL_POWERUP_CTRL);
	ndelay(500);
	wmb(); /* make sure register committed before disabling branch clocks */

	pll_12nm->phy->pll_on = false;
}

static int dsi_pll_12nm_clk_enable(struct clk_hw *hw)
{
	struct dsi_pll_12nm *pll_12nm = to_pll_12nm(hw);
	void __iomem *base = pll_12nm->phy->pll_base;
	u32 data = 0;

	/* See dsi_pll_12nm_vco_prepare(): prepared without a rate */
	if (unlikely(!pll_12nm->phy->pll_on))
		return 0;

	data = readl(base + DSIPHY_SSC0);
	data |= BIT(6); /* enable GP_CLK_EN */
	writel(data, base + DSIPHY_SSC0);
	wmb(); /* make sure register committed before enabling branch clocks */

	/*
	 * Downstream (and the bootloader) turn the HS TX drivers on once
	 * the PLL is locked and feeds the link clocks, not before.
	 */
	dsi_12nm_phy_hstx_drv_ctrl(pll_12nm->phy, true);

	return 0;
}

static void dsi_pll_12nm_clk_disable(struct clk_hw *hw)
{
	struct dsi_pll_12nm *pll_12nm = to_pll_12nm(hw);

	if (unlikely(!pll_12nm->phy->pll_on))
		return;

	dsi_12nm_phy_hstx_drv_ctrl(pll_12nm->phy, false);
}

static const struct clk_ops clk_ops_dsi_pll_12nm_vco = {
	.determine_rate = dsi_pll_12nm_clk_determine_rate,
	.set_rate = dsi_pll_12nm_clk_set_rate,
	.recalc_rate = dsi_pll_12nm_clk_recalc_rate,
	.prepare = dsi_pll_12nm_vco_prepare,
	.unprepare = dsi_pll_12nm_vco_unprepare,
	.enable = dsi_pll_12nm_clk_enable,
	.disable = dsi_pll_12nm_clk_disable,
};

/*
 * Post divider mux: VCO / 1, 2, 4, 8, 16, 32
 */

static u8 dsi_pll_12nm_postdiv_get_parent(struct clk_hw *hw)
{
	return postdiv_to_pll_12nm(hw)->post_div_mux;
}

static int dsi_pll_12nm_postdiv_set_parent(struct clk_hw *hw, u8 index)
{
	postdiv_to_pll_12nm(hw)->post_div_mux = index;

	return 0;
}

static int dsi_pll_12nm_postdiv_determine_rate(struct clk_hw *hw,
				  struct clk_rate_request *req)
{
	return clk_mux_determine_rate_flags(hw, req, 0);
}

static const struct clk_ops clk_ops_dsi_pll_12nm_postdiv = {
	.get_parent = dsi_pll_12nm_postdiv_get_parent,
	.set_parent = dsi_pll_12nm_postdiv_set_parent,
	.determine_rate = dsi_pll_12nm_postdiv_determine_rate,
};

/*
 * Pixel clock divider: (bit clock / 2) / 1..128. It never changes the
 * rate of its parent, which the byte clock owns.
 */

static unsigned int dsi_pll_12nm_pixel_div(unsigned long rate,
					   unsigned long parent_rate)
{
	if (!rate)
		return PIXEL_DIV_MAX;

	return clamp_t(unsigned long, DIV_ROUND_CLOSEST(parent_rate, rate),
		       1, PIXEL_DIV_MAX);
}

static unsigned long dsi_pll_12nm_pixel_recalc_rate(struct clk_hw *hw,
						    unsigned long parent_rate)
{
	return parent_rate / pixel_div_to_pll_12nm(hw)->pixel_div;
}

static int dsi_pll_12nm_pixel_determine_rate(struct clk_hw *hw,
					     struct clk_rate_request *req)
{
	req->rate = req->best_parent_rate /
		dsi_pll_12nm_pixel_div(req->rate, req->best_parent_rate);

	return 0;
}

static int dsi_pll_12nm_pixel_set_rate(struct clk_hw *hw, unsigned long rate,
				       unsigned long parent_rate)
{
	pixel_div_to_pll_12nm(hw)->pixel_div =
		dsi_pll_12nm_pixel_div(rate, parent_rate);

	return 0;
}

static const struct clk_ops clk_ops_dsi_pll_12nm_pixel = {
	.recalc_rate = dsi_pll_12nm_pixel_recalc_rate,
	.determine_rate = dsi_pll_12nm_pixel_determine_rate,
	.set_rate = dsi_pll_12nm_pixel_set_rate,
};

static int pll_12nm_register(struct dsi_pll_12nm *pll_12nm, struct clk_hw **provided_clocks)
{
	char clk_name[32];
	struct clk_init_data vco_init = {
		.parent_data = &(const struct clk_parent_data) {
			.fw_name = "ref", .name = "xo",
		},
		.num_parents = 1,
		.name = clk_name,
		.flags = CLK_IGNORE_UNUSED,
		.ops = &clk_ops_dsi_pll_12nm_vco,
	};
	const struct clk_hw *postdiv_hws[6];
	struct clk_init_data postdiv_mux_init = {
		.parent_hws = postdiv_hws,
		.num_parents = ARRAY_SIZE(postdiv_hws),
		.name = clk_name,
		.flags = CLK_SET_RATE_PARENT,
		.ops = &clk_ops_dsi_pll_12nm_postdiv,
	};
	struct clk_init_data pixel_div_init = {
		.parent_hws = (const struct clk_hw *[]) {
			&pll_12nm->postdiv_mux_hw,
		},
		.num_parents = 1,
		.name = clk_name,
		.ops = &clk_ops_dsi_pll_12nm_pixel,
	};
	struct device *dev = &pll_12nm->phy->pdev->dev;
	struct clk_hw *hw;
	int i, ret;

	DBG("%d", pll_12nm->phy->id);

	snprintf(clk_name, sizeof(clk_name), "dsi%dvco_clk", pll_12nm->phy->id);
	pll_12nm->clk_hw.init = &vco_init;
	ret = devm_clk_hw_register(dev, &pll_12nm->clk_hw);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(postdiv_hws); i++) {
		snprintf(clk_name, sizeof(clk_name), "dsi%dpostdiv%d_clk",
			 pll_12nm->phy->id, 1 << i);
		hw = devm_clk_hw_register_fixed_factor_parent_hw(dev,
			clk_name, &pll_12nm->clk_hw, CLK_SET_RATE_PARENT,
			1, 1 << i);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		postdiv_hws[i] = hw;
	}

	snprintf(clk_name, sizeof(clk_name), "dsi%dpostdiv_mux", pll_12nm->phy->id);
	pll_12nm->postdiv_mux_hw.init = &postdiv_mux_init;
	ret = devm_clk_hw_register(dev, &pll_12nm->postdiv_mux_hw);
	if (ret)
		return ret;

	snprintf(clk_name, sizeof(clk_name), "dsi%dpllbyte", pll_12nm->phy->id);
	hw = devm_clk_hw_register_fixed_factor_parent_hw(dev, clk_name,
			&pll_12nm->postdiv_mux_hw, CLK_SET_RATE_PARENT, 1, 4);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	provided_clocks[DSI_BYTE_PLL_CLK] = hw;

	snprintf(clk_name, sizeof(clk_name), "dsi%dpll", pll_12nm->phy->id);
	pll_12nm->pixel_div_hw.init = &pixel_div_init;
	ret = devm_clk_hw_register(dev, &pll_12nm->pixel_div_hw);
	if (ret)
		return ret;
	provided_clocks[DSI_PIXEL_PLL_CLK] = &pll_12nm->pixel_div_hw;

	return 0;
}

static int dsi_pll_12nm_init(struct msm_dsi_phy *phy)
{
	struct platform_device *pdev = phy->pdev;
	struct dsi_pll_12nm *pll_12nm;
	int ret;

	if (!pdev)
		return -ENODEV;

	pll_12nm = devm_kzalloc(&pdev->dev, sizeof(*pll_12nm), GFP_KERNEL);
	if (!pll_12nm)
		return -ENOMEM;

	pll_12nm->phy = phy;
	/*
	 * Nothing is taken over from the bootloader: the first prepare after
	 * a rate request programs the PLL from scratch.
	 */
	pll_12nm->pixel_div = 1;

	ret = pll_12nm_register(pll_12nm, phy->provided_clocks->hws);
	if (ret) {
		DRM_DEV_ERROR(&pdev->dev, "failed to register PLL: %d\n", ret);
		return ret;
	}

	phy->vco_hw = &pll_12nm->clk_hw;

	return 0;
}

#define T_TA_GO_TIM_COUNT                    0x014
#define T_TA_SURE_TIM_COUNT                  0x018
#define HSTX_DRIV_INDATA_CTRL_CLKLANE        0x0c0
#define HSTX_DATAREV_CTRL_CLKLANE            0x0d4
#define HSTX_DRIV_INDATA_CTRL_LANE0          0x100
#define HSTX_READY_DLY_DATA_REV_CTRL_LANE0   0x114
#define HSTX_DRIV_INDATA_CTRL_LANE1          0x140
#define HSTX_READY_DLY_DATA_REV_CTRL_LANE1   0x154
#define HSTX_CLKLANE_REQSTATE_TIM_CTRL       0x180
#define HSTX_CLKLANE_HS0STATE_TIM_CTRL       0x188
#define HSTX_CLKLANE_TRALSTATE_TIM_CTRL      0x18c
#define HSTX_CLKLANE_EXITSTATE_TIM_CTRL      0x190
#define HSTX_CLKLANE_CLKPOSTSTATE_TIM_CTRL   0x194
#define HSTX_DATALANE_REQSTATE_TIM_CTRL      0x1c0
#define HSTX_DATALANE_HS0STATE_TIM_CTRL      0x1c8
#define HSTX_DATALANE_TRAILSTATE_TIM_CTRL    0x1cc
#define HSTX_DATALANE_EXITSTATE_TIM_CTRL     0x1d0
#define HSTX_DRIV_INDATA_CTRL_LANE2          0x200
#define HSTX_READY_DLY_DATA_REV_CTRL_LANE2   0x214
#define HSTX_READY_DLY_DATA_REV_CTRL_LANE3   0x254
#define HSTX_DRIV_INDATA_CTRL_LANE3          0x240
#define CTRL0                                0x3e8
#define SYS_CTRL                             0x3f0
#define REQ_DLY                              0x3fc

static int dsi_12nm_phy_enable(struct msm_dsi_phy *phy,
				struct msm_dsi_phy_clk_request *clk_req)
{
	struct msm_dsi_dphy_timing *timing = &phy->timing;
	u8 t[8];

	if (msm_dsi_dphy_timing_calc_v1_2(timing, clk_req)) {
		DRM_DEV_ERROR(&phy->pdev->dev,
			      "%s: timing calculation failed\n",
			      __func__);
		return -EINVAL;
	}

	/*
	 * The 12nm timing values are not derived from the bit clock yet.
	 * Boards may supply the downstream panel's
	 * qcom,mdss-dsi-panel-timings-phy-12nm bytes, in the same order:
	 * clk_zero, clk_trail, clk_post, clk_rqst, hs_zero, hs_trail,
	 * hs_rqst, hs_exit.
	 */
	if (!of_property_read_u8_array(phy->pdev->dev.of_node,
				       "qcom,phy-timings-12nm", t, ARRAY_SIZE(t))) {
		timing->clk_zero = t[0];
		timing->clk_trail = t[1];
		timing->clk_post = t[2];
		timing->clk_rqst = t[3];
		timing->hs_zero = t[4];
		timing->hs_trail = t[5];
		timing->hs_rqst = t[6];
		timing->hs_exit = t[7];
	}

	/*
	 * T_CLK_PRE/T_CLK_POST for the controller's CLKOUT_TIMING_CTRL. The
	 * downstream driver takes them from the panel node
	 * (qcom,mdss-dsi-t-clk-pre/-post); without them they stay 0, which
	 * leaves no clock-lane lead-in/out around HS bursts when the clock
	 * lane is non-continuous.
	 */
	of_property_read_u32(phy->pdev->dev.of_node, "qcom,dsi-t-clk-pre",
			     &timing->shared_timings.clk_pre);
	of_property_read_u32(phy->pdev->dev.of_node, "qcom,dsi-t-clk-post",
			     &timing->shared_timings.clk_post);
	timing->shared_timings.clk_pre_inc_by_2 = false;

	/* CTRL0: CFG_CLK_EN */
	writel(BIT(0), phy->base + CTRL0);

	/* DSI PHY clock lane timings */
	writel((timing->clk_zero | BIT(7)), phy->base + HSTX_CLKLANE_HS0STATE_TIM_CTRL);
	writel((timing->clk_trail | BIT(6)), phy->base + HSTX_CLKLANE_TRALSTATE_TIM_CTRL);
	writel((timing->clk_post | BIT(6)), phy->base + HSTX_CLKLANE_CLKPOSTSTATE_TIM_CTRL);
	writel(timing->clk_rqst, phy->base + HSTX_CLKLANE_REQSTATE_TIM_CTRL);
	writel((timing->hs_exit | BIT(6) | BIT(7)), phy->base + HSTX_CLKLANE_EXITSTATE_TIM_CTRL);

	/* DSI PHY data lane timings */
	writel((timing->hs_zero | BIT(7)), phy->base + HSTX_DATALANE_HS0STATE_TIM_CTRL);
	writel((timing->hs_trail | BIT(6)), phy->base + HSTX_DATALANE_TRAILSTATE_TIM_CTRL);
	writel(timing->hs_rqst, phy->base + HSTX_DATALANE_REQSTATE_TIM_CTRL);
	writel((timing->hs_exit | BIT(6) | BIT(7)), phy->base + HSTX_DATALANE_EXITSTATE_TIM_CTRL);

	writel(0x03, phy->base + T_TA_GO_TIM_COUNT);
	writel(0x01, phy->base + T_TA_SURE_TIM_COUNT);
	writel(0x85, phy->base + REQ_DLY);

	/* DSI lane control registers */
	writel(0x00, phy->base + HSTX_READY_DLY_DATA_REV_CTRL_LANE0);
	writel(0x00, phy->base + HSTX_READY_DLY_DATA_REV_CTRL_LANE1);
	writel(0x00, phy->base + HSTX_READY_DLY_DATA_REV_CTRL_LANE2);
	writel(0x00, phy->base + HSTX_READY_DLY_DATA_REV_CTRL_LANE3);
	writel(0x00, phy->base + HSTX_DATAREV_CTRL_CLKLANE);
	wmb(); /* make sure DSI PHY registers are programmed */

	return 0;
}

static void dsi_12nm_phy_disable(struct msm_dsi_phy *phy)
{
	dsi_12nm_phy_hstx_drv_ctrl(phy, false);

	writel(BIT(0) | BIT(3), phy->base + SYS_CTRL);

	/*
	 * Wait for the registers writes to complete in order to
	 * ensure that the phy is completely disabled
	 */
	wmb();
}

/* Called by the PLL clock: on once it feeds the link clocks, off before it stops */
static void dsi_12nm_phy_hstx_drv_ctrl(struct msm_dsi_phy *phy, bool enable)
{
	u32 data = 0;

	if (enable)
		data = BIT(2) | BIT(3);

	writel(data, phy->base + HSTX_DRIV_INDATA_CTRL_CLKLANE);
	writel(data, phy->base + HSTX_DRIV_INDATA_CTRL_LANE0);
	writel(data, phy->base + HSTX_DRIV_INDATA_CTRL_LANE1);
	writel(data, phy->base + HSTX_DRIV_INDATA_CTRL_LANE2);
	writel(data, phy->base + HSTX_DRIV_INDATA_CTRL_LANE3);
	wmb(); /* make sure DSI PHY registers are programmed */
}

static const struct regulator_bulk_data dsi_phy_12nm_regulators[] = {
	{ .supply = "vddio", .init_load_uA = 100000 },
};

const struct msm_dsi_phy_cfg dsi_phy_12nm_cfgs = {
	.has_phy_regulator = true,
	.regulator_data = dsi_phy_12nm_regulators,
	.num_regulators = ARRAY_SIZE(dsi_phy_12nm_regulators),
	.ops = {
		.enable = dsi_12nm_phy_enable,
		.disable = dsi_12nm_phy_disable,
		.pll_init = dsi_pll_12nm_init,
	},
	.min_pll_rate = VCO_MIN_RATE,
	.max_pll_rate = VCO_MAX_RATE,
	.io_start = { 0x1a94400, 0x1a96400 },
	.num_dsi_phy = 2,
};
