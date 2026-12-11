// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM660 "gen 3" fuel gauge, read-only.
 *
 * The gen-3 FG runs its algorithm inside the PMIC: once a battery profile is
 * in its SRAM (the stock Android/AsteroidOS kernel loads it, and it survives
 * a reboot as long as the battery stays connected), the monotonic state of
 * charge, battery voltage, current and temperature are plain peripheral
 * registers. This driver reads those registers, and reads the hardware
 * coulomb counter (CC_SOC) from the FG's SRAM through the memory interface.
 *
 * The SRAM read writes only memory-interface access control: the arbitration
 * request, the transaction type (forced to read) and the word address. It
 * never writes SRAM data, the FG configuration or the battery profile, so it
 * cannot change charging, JEITA or cutoff behaviour.
 *
 * Register layout and scaling follow the downstream qpnp-fg-gen3 driver
 * (fg-reg.h, fg-util.c, fg-memif.c).
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

/* BATT_SOC peripheral (the node's reg) */
#define BATT_SOC_FG_MONOTONIC_SOC	0x09	/* + shadow copy at 0x0a */

/* BATT_INFO peripheral, 0x100 above BATT_SOC */
#define BATT_INFO_OFFSET		0x100
#define BATT_INFO_BATT_TEMP_LSB		0x50
#define BATT_TEMP_MSB_MASK		GENMASK(2, 0)
#define BATT_INFO_INT_RT_STS		0x10
#define BATT_MISSING_RT_STS_BIT		BIT(3)
#define BATT_INFO_VBATT_LSB		0xa0
#define BATT_INFO_IBATT_LSB		0xa2
#define BATT_INFO_VBATT_LSB_CP		0xa6
#define BATT_INFO_IBATT_LSB_CP		0xa8

/* MEM_IF peripheral, 0x400 above BATT_SOC: single-word SRAM reads (IMA) */
#define MEM_IF_OFFSET			0x400
#define MEM_IF_IMA_CFG_REG		(MEM_IF_OFFSET + 0x50)	/* MEM_INTF_CFG */
#define MEM_ACCESS_REQ_BIT		BIT(7)
#define IACS_SLCT_BIT			BIT(5)
#define MEM_IF_IMA_CTL			(MEM_IF_OFFSET + 0x51)
#define IMA_CTL_XACT_MASK		GENMASK(7, 6)	/* burst, write enable */
#define MEM_IF_IMA_OPR_STS		(MEM_IF_OFFSET + 0x54)
#define IACS_RDY_BIT			BIT(1)
#define MEM_IF_IMA_EXP_STS		(MEM_IF_OFFSET + 0x55)
#define MEM_IF_FG_BEAT_COUNT		(MEM_IF_OFFSET + 0x57)
#define BEAT_COUNT_MASK			GENMASK(3, 0)
#define MEM_IF_ADDR_LSB			(MEM_IF_OFFSET + 0x61)
#define MEM_IF_RD_DATA0			(MEM_IF_OFFSET + 0x67)

#define CC_SOC_WORD			95
#define CC_SOC_FULL			(BIT(30) - 1)	/* CC_SOC value at 100 % */
#define MEM_REQ_FREE_US			16000
#define IACS_RDY_US			20000
#define MEM_READ_TRIES			3

#define FULL_SOC_RAW			255
#define MAX_READ_TRIES			5

/* 122.07 uV and 488.281 uA per LSB */
#define VBATT_NUMR			122070
#define IBATT_NUMR			488281
#define SCALE_DENR			1000

struct fg_gen3_chip {
	struct device *dev;
	struct regmap *regmap;
	unsigned int base;
	struct power_supply *psy;
	struct power_supply_battery_info *batt_info;
	struct mutex sram_lock;		/* one SRAM transaction at a time */
	bool sram_broken;		/* an SRAM read failed in a way we don't recover from */
};

static int fg_read(struct fg_gen3_chip *chip, unsigned int reg, u8 *buf,
		   int len)
{
	return regmap_bulk_read(chip->regmap, chip->base + reg, buf, len);
}

/* Read a 16-bit value and its shadow copy until both agree */
static int fg_read_shadowed(struct fg_gen3_chip *chip, unsigned int reg,
			    unsigned int reg_cp, u16 *val)
{
	u8 buf[2], cp[2];
	int i, rc;

	for (i = 0; i < MAX_READ_TRIES; i++) {
		rc = fg_read(chip, reg, buf, 2);
		if (rc)
			return rc;
		rc = fg_read(chip, reg_cp, cp, 2);
		if (rc)
			return rc;
		if (buf[0] == cp[0] && buf[1] == cp[1]) {
			*val = buf[1] << 8 | buf[0];
			return 0;
		}
	}

	return -EAGAIN;
}

static int fg_poll(struct fg_gen3_chip *chip, unsigned int reg, u8 mask,
		   u8 want, unsigned int timeout_us)
{
	unsigned int val;
	int rc, err;

	rc = read_poll_timeout(regmap_read, err,
			       err || (val & mask) == want, 500, timeout_us,
			       false, chip->regmap, chip->base + reg, &val);
	return err ? err : rc;
}

static int fg_mem_release(struct fg_gen3_chip *chip)
{
	return regmap_update_bits(chip->regmap, chip->base + MEM_IF_IMA_CFG_REG,
				  MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT, 0);
}

/*
 * One 4-byte SRAM word, single (non-burst) IMA read. The FG algorithm shares
 * the memory interface, so we take it only for this word and always release
 * it. The beat count read before and after must match, or the FG updated the
 * word while we read it and we try again.
 */
static int fg_sram_read_word(struct fg_gen3_chip *chip, u16 word, u32 *out)
{
	unsigned int beat0, beat1, exp;
	u8 addr[2] = { word & 0xff, word >> 8 };
	u8 data[4];
	int rc, rc2, try;

	if (chip->sram_broken)
		return -EIO;

	/* Someone else holds the interface: don't touch it */
	rc = fg_poll(chip, MEM_IF_IMA_CFG_REG, MEM_ACCESS_REQ_BIT, 0,
		     MEM_REQ_FREE_US);
	if (rc)
		return rc == -ETIMEDOUT ? -EBUSY : rc;

	rc = regmap_update_bits(chip->regmap, chip->base + MEM_IF_IMA_CFG_REG,
				MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT,
				MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT);
	if (rc)
		goto release;

	/* Single read: no burst, write enable off */
	rc = regmap_update_bits(chip->regmap, chip->base + MEM_IF_IMA_CTL,
				IMA_CTL_XACT_MASK, 0);
	if (rc)
		goto release;

	rc = fg_poll(chip, MEM_IF_IMA_OPR_STS, IACS_RDY_BIT, IACS_RDY_BIT,
		     IACS_RDY_US);
	if (rc)
		goto release;

	for (try = 0; try < MEM_READ_TRIES; try++) {
		rc = regmap_bulk_write(chip->regmap,
				       chip->base + MEM_IF_ADDR_LSB, addr, 2);
		if (rc)
			goto release;
		rc = fg_poll(chip, MEM_IF_IMA_OPR_STS, IACS_RDY_BIT,
			     IACS_RDY_BIT, IACS_RDY_US);
		if (rc)
			goto release;
		rc = regmap_read(chip->regmap, chip->base + MEM_IF_FG_BEAT_COUNT,
				 &beat0);
		if (rc)
			goto release;
		rc = regmap_bulk_read(chip->regmap,
				      chip->base + MEM_IF_RD_DATA0, data, 4);
		if (rc)
			goto release;
		rc = regmap_read(chip->regmap, chip->base + MEM_IF_IMA_EXP_STS,
				 &exp);
		if (rc)
			goto release;
		if (exp) {
			dev_err(chip->dev, "SRAM read: IMA exception %#x\n", exp);
			chip->sram_broken = true;
			rc = -EIO;
			goto release;
		}
		rc = fg_poll(chip, MEM_IF_IMA_OPR_STS, IACS_RDY_BIT,
			     IACS_RDY_BIT, IACS_RDY_US);
		if (rc)
			goto release;
		rc = regmap_read(chip->regmap, chip->base + MEM_IF_FG_BEAT_COUNT,
				 &beat1);
		if (rc)
			goto release;
		if ((beat0 & BEAT_COUNT_MASK) == (beat1 & BEAT_COUNT_MASK))
			break;
	}
	if (try == MEM_READ_TRIES)
		rc = -EAGAIN;
	else
		*out = get_unaligned_le32(data);

release:
	rc2 = fg_mem_release(chip);
	if (rc2) {
		dev_err(chip->dev, "SRAM read: release failed: %d\n", rc2);
		chip->sram_broken = true;
		if (!rc)
			rc = rc2;
	}
	return rc;
}

/*
 * The hardware coulomb counter, as charge in uAh relative to the FG's own
 * zero (meaningful as a difference between two reads). CC_SOC counts
 * CC_SOC_FULL for a full battery of the profile's nominal capacity; we scale
 * by charge-full-design, as downstream scales by the profile capacity.
 */
static int fg_get_charge_counter(struct fg_gen3_chip *chip, int *val)
{
	struct power_supply_battery_info *bi = chip->batt_info;
	u32 raw;
	int rc;

	if (!bi || bi->charge_full_design_uah <= 0)
		return -ENODATA;

	mutex_lock(&chip->sram_lock);
	rc = fg_sram_read_word(chip, CC_SOC_WORD, &raw);
	mutex_unlock(&chip->sram_lock);
	if (rc)
		return rc;

	*val = div_s64((s64)(s32)raw * bi->charge_full_design_uah, CC_SOC_FULL);
	return 0;
}

static int fg_get_capacity(struct fg_gen3_chip *chip, int *val)
{
	u8 cap[2];
	int i, rc;

	for (i = 0; i < MAX_READ_TRIES; i++) {
		rc = fg_read(chip, BATT_SOC_FG_MONOTONIC_SOC, cap, 2);
		if (rc)
			return rc;
		if (cap[0] == cap[1])
			break;
	}
	if (i == MAX_READ_TRIES)
		return -EAGAIN;

	/* Same rounding as downstream: 0 and 255 are the end points */
	if (cap[0] == FULL_SOC_RAW)
		*val = 100;
	else if (cap[0] == 0)
		*val = 0;
	else
		*val = DIV_ROUND_CLOSEST((cap[0] - 1) * 98, FULL_SOC_RAW - 2) + 1;

	return 0;
}

static int fg_get_voltage(struct fg_gen3_chip *chip, int *val)
{
	u16 raw;
	int rc;

	rc = fg_read_shadowed(chip, BATT_INFO_OFFSET + BATT_INFO_VBATT_LSB,
			      BATT_INFO_OFFSET + BATT_INFO_VBATT_LSB_CP, &raw);
	if (rc)
		return rc;

	*val = div_u64((u64)raw * VBATT_NUMR, SCALE_DENR);
	return 0;
}

static int fg_get_current(struct fg_gen3_chip *chip, int *val)
{
	u16 raw;
	int rc;

	rc = fg_read_shadowed(chip, BATT_INFO_OFFSET + BATT_INFO_IBATT_LSB,
			      BATT_INFO_OFFSET + BATT_INFO_IBATT_LSB_CP, &raw);
	if (rc)
		return rc;

	/*
	 * The FG reports discharge current as positive; the power supply ABI
	 * wants it negative.
	 */
	*val = -div_s64((s64)sign_extend32(raw, 15) * IBATT_NUMR, SCALE_DENR);
	return 0;
}

static int fg_get_temp(struct fg_gen3_chip *chip, int *val)
{
	u8 buf[2];
	int rc, temp;

	rc = fg_read(chip, BATT_INFO_OFFSET + BATT_INFO_BATT_TEMP_LSB, buf, 2);
	if (rc)
		return rc;

	/* Quarter kelvin to tenths of a degree Celsius */
	temp = (buf[1] & BATT_TEMP_MSB_MASK) << 8 | buf[0];
	*val = (DIV_ROUND_CLOSEST(temp, 4) - 273) * 10;
	return 0;
}

static int fg_get_present(struct fg_gen3_chip *chip, int *val)
{
	u8 sts;
	int rc;

	rc = fg_read(chip, BATT_INFO_OFFSET + BATT_INFO_INT_RT_STS, &sts, 1);
	if (rc)
		return rc;

	*val = !(sts & BATT_MISSING_RT_STS_BIT);
	return 0;
}

/* qcom_smbx registers "<pmic>-charger" */
#define FG_CHARGER_PSY_NAME	"pm660-charger"

static int fg_get_status(struct fg_gen3_chip *chip, int *val)
{
	union power_supply_propval pval;
	struct power_supply *chg;
	int rc;

	/* The charger knows best (charging, full, not charging) */
	rc = power_supply_get_property_from_supplier(chip->psy,
						     POWER_SUPPLY_PROP_STATUS,
						     &pval);
	if (!rc) {
		*val = pval.intval;
		return 0;
	}

	/*
	 * No "power-supplies" link (so the gauge doesn't wait for a charger
	 * that may be disabled): ask the PM660 charger by name, if it exists.
	 */
	chg = power_supply_get_by_name(FG_CHARGER_PSY_NAME);
	if (chg) {
		rc = power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, &pval);
		power_supply_put(chg);
		if (!rc) {
			*val = pval.intval;
			return 0;
		}
	}

	/* No charger driver: go by the current direction */
	rc = fg_get_current(chip, &pval.intval);
	if (rc)
		return rc;
	*val = pval.intval > 0 ? POWER_SUPPLY_STATUS_CHARGING :
				 POWER_SUPPLY_STATUS_DISCHARGING;
	return 0;
}

static const enum power_supply_property fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
};

static int fg_get_property(struct power_supply *psy,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct fg_gen3_chip *chip = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *bi = chip->batt_info;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return fg_get_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		return fg_get_present(chip, &val->intval);
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = bi ? bi->technology : POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return fg_get_capacity(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return fg_get_voltage(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return fg_get_current(chip, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return fg_get_temp(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!bi || bi->charge_full_design_uah <= 0)
			return -ENODATA;
		val->intval = bi->charge_full_design_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return fg_get_charge_counter(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		if (!bi || bi->voltage_max_design_uv <= 0)
			return -ENODATA;
		val->intval = bi->voltage_max_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		if (!bi || bi->voltage_min_design_uv <= 0)
			return -ENODATA;
		val->intval = bi->voltage_min_design_uv;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc fg_psy_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = fg_props,
	.num_properties = ARRAY_SIZE(fg_props),
	.get_property = fg_get_property,
	.external_power_changed = power_supply_changed,
};

static irqreturn_t fg_soc_delta_irq(int irq, void *data)
{
	struct fg_gen3_chip *chip = data;

	power_supply_changed(chip->psy);
	return IRQ_HANDLED;
}

static int fg_gen3_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct fg_gen3_chip *chip;
	int rc, irq, val;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	mutex_init(&chip->sram_lock);
	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV, "no regmap\n");

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc)
		return dev_err_probe(chip->dev, rc, "no base address\n");

	cfg.drv_data = chip;
	cfg.fwnode = dev_fwnode(chip->dev);
	chip->psy = devm_power_supply_register(chip->dev, &fg_psy_desc, &cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->psy),
				     "failed to register power supply\n");

	/* Optional: only used for the design values reported to userspace */
	if (power_supply_get_battery_info(chip->psy, &chip->batt_info))
		chip->batt_info = NULL;

	irq = platform_get_irq_byname_optional(pdev, "msoc-delta");
	if (irq > 0) {
		rc = devm_request_threaded_irq(chip->dev, irq, NULL,
					       fg_soc_delta_irq, IRQF_ONESHOT,
					       "fg-msoc-delta", chip);
		if (rc)
			return dev_err_probe(chip->dev, rc,
					     "failed to request msoc-delta\n");
	}

	if (!fg_get_capacity(chip, &val))
		dev_info(chip->dev, "battery capacity %d%%\n", val);

	return 0;
}

static const struct of_device_id fg_gen3_of_match[] = {
	{ .compatible = "qcom,pm660-fg" },
	{ }
};
MODULE_DEVICE_TABLE(of, fg_gen3_of_match);

static struct platform_driver fg_gen3_driver = {
	.probe = fg_gen3_probe,
	.driver = {
		.name = "qcom-fg-gen3",
		.of_match_table = fg_gen3_of_match,
	},
};
module_platform_driver(fg_gen3_driver);

MODULE_DESCRIPTION("Qualcomm PM660 gen-3 fuel gauge (read-only)");
MODULE_LICENSE("GPL");
