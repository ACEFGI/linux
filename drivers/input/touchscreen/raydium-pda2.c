// SPDX-License-Identifier: GPL-2.0
/*
 * Raydium touchscreen driver for controllers using the "PDA2" register
 * interface, such as the UB128BLX01 found in the Fossil Gen 6 smartwatch.
 *
 * The register protocol is taken from Raydium's downstream raydium_wt030
 * driver (raydium_i2c_ts.c, driver version 0x0015). Only touch reporting
 * is implemented; firmware update, palm and gesture features are not.
 *
 * PDA2 interface overview:
 *  - Every register access goes to the device's I2C address. A read is a
 *    one byte register address write followed by a repeated-start read;
 *    a write is the register address followed by the payload.
 *  - Register 0x0a selects the page. All touch registers live in page 0
 *    and the downstream driver re-selects page 0 before every access.
 *  - Page 0x0a is special: it switches the next access to the "PDA"
 *    (raw 32-bit memory) window, whose base address has been programmed
 *    into the PDA configuration register 0x09.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/unaligned.h>

/* PDA2 page 0 registers */
#define RM_PDA2_REG_TCH_RPT_STATUS	0x00
#define RM_PDA2_REG_TCH_RPT		0x01
#define RM_PDA2_REG_HOST_CMD		0x02
#define RM_PDA2_REG_FW_VERSION		0x06
#define RM_PDA2_REG_PDA_CFG		0x09
#define RM_PDA2_REG_PAGE		0x0a

/* Values for RM_PDA2_REG_PAGE */
#define RM_PDA2_PAGE_0			0x00
#define RM_PDA2_PAGE_ENABLE_PDA		0x0a	/* next access goes to PDA */

/* Host commands, written to RM_PDA2_REG_HOST_CMD */
#define RM_PDA2_HOST_CMD_PWR_SLEEP	0x30
#define RM_PDA2_HOST_CMD_DISPLAY_MODE	0x33	/* + 16-bit mode, LE, at bytes 2-3 */

/* Display modes for RM_PDA2_HOST_CMD_DISPLAY_MODE (downstream HOST_NOTIFY_EN) */
#define RM_DISPLAY_ACTIVE		0x00
#define RM_DISPLAY_AMBIENT		0x01
#define RM_DISPLAY_SLEEP		0x02

/* PDA mode byte, last byte of the PDA_CFG value */
#define RM_PDA_MODE_ENABLE		0x80

/* PDA address of the register read by raydium_check_i2c_ready() */
#define RM_PDA_CHECK_I2C_ADDR		0x500009bc
/* Gesture result: [0] ready, [1] type, [2] direction (downstream header) */
#define RM_PDA_GESTURE_RESULT_ADDR	0x200005f0

/* A double tap: the second wake interrupt within this time of the first */
#define RM_PDA2_DOUBLE_TAP_MS		500

/* Touch report status block (RM_PDA2_REG_TCH_RPT_STATUS) */
#define RM_STATUS_SEQ			0
#define RM_STATUS_PT_AMOUNT		1
#define RM_STATUS_GESTURE		2
#define RM_STATUS_FW_STATE		3
#define RM_STATUS_LEN			4

#define RM_FW_STATE_NORMAL		0x1a

/* One point record in the touch report (RM_PDA2_REG_TCH_RPT) */
#define RM_PT_ID			0
#define RM_PT_X				1	/* le16 */
#define RM_PT_Y				3	/* le16 */
#define RM_PT_PRESSURE			5	/* le16 */
#define RM_PT_WX			7	/* le16 */
#define RM_PT_WY			9	/* le16 */
#define RM_PT_LEN			11

#define RM_PDA2_MAX_TOUCHES		2
#define RM_PDA2_NO_ID			0xff

/* Timings, from downstream raydium_i2c_ts.h and the stock device tree */
#define RM_PDA2_POWERON_DELAY_US	500	/* RAYDIUM_POWERON_DELAY_USEC */
#define RM_PDA2_RESET_ASSERT_MS		5	/* hard-reset-delay-ms */
#define RM_PDA2_BOOT_DELAY_MS		360	/* soft-reset-delay-ms */

/* Default panel size (Fossil Gen 6: 416x416) */
#define RM_PDA2_DEFAULT_MAX_X		415
#define RM_PDA2_DEFAULT_MAX_Y		415
#define RM_PDA2_MAX_PRESSURE		0xffff
#define RM_PDA2_MAX_WIDTH		0xffff

struct rm_pda2_ts {
	struct i2c_client *client;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[2];
	struct touchscreen_properties prop;

	u8 last_seq;
	u8 slot_id[RM_PDA2_MAX_TOUCHES];
	bool asleep;	/* sleep command sent: wake with a hardware reset */
	u8 display_mode;	/* RM_DISPLAY_*, last one sent */
	ktime_t last_tap;	/* previous wake interrupt in a low-power mode */
};

/*
 * Taps that make a wake: 2 (double tap) by default. The firmware's own wake
 * gesture is not documented; if it already is a double tap, set this to 1.
 */
static unsigned int wake_taps = 2;
module_param(wake_taps, uint, 0644);
MODULE_PARM_DESC(wake_taps, "wake gesture interrupts that make one wake (1 or 2)");

/* raydium_i2c_pda2_read() */
static int rm_pda2_read(struct rm_pda2_ts *ts, u8 reg, void *buf, u16 len)
{
	struct i2c_client *client = ts->client;
	struct i2c_msg msgs[] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		return 0;

	return ret < 0 ? ret : -EIO;
}

/* raydium_i2c_pda2_write() */
static int rm_pda2_write(struct rm_pda2_ts *ts, u8 reg, const void *data,
			 u16 len)
{
	u8 buf[1 + 4];
	int ret;

	if (len > sizeof(buf) - 1)
		return -EINVAL;

	buf[0] = reg;
	memcpy(&buf[1], data, len);

	ret = i2c_master_send(ts->client, buf, len + 1);
	if (ret == len + 1)
		return 0;

	return ret < 0 ? ret : -EIO;
}

/* raydium_i2c_pda2_set_page() */
static int rm_pda2_set_page(struct rm_pda2_ts *ts, u8 page)
{
	return rm_pda2_write(ts, RM_PDA2_REG_PAGE, &page, 1);
}

static void rm_pda2_hw_reset(struct rm_pda2_ts *ts)
{
	/* raydium_hw_reset_fun(): reset low for 5 ms, then release */
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(RM_PDA2_RESET_ASSERT_MS);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);

	/* Probe waits soft-reset-delay-ms before the first I2C access */
	msleep(RM_PDA2_BOOT_DELAY_MS);

	ts->last_seq = 0;
}

/*
 * Read four bytes of PDA memory: point the PDA window at @addr in byte mode,
 * switch to PDA for one access and read back (raydium_check_i2c_ready()).
 */
static int rm_pda2_pda_read(struct rm_pda2_ts *ts, u32 addr, u8 *buf)
{
	const u8 cfg[4] = {
		(addr >> 8) & 0xff,
		(addr >> 16) & 0xff,
		(addr >> 24) & 0xff,
		RM_PDA_MODE_ENABLE,
	};
	int error;

	error = rm_pda2_set_page(ts, RM_PDA2_PAGE_0);
	if (error)
		return error;

	error = rm_pda2_write(ts, RM_PDA2_REG_PDA_CFG, cfg, sizeof(cfg));
	if (error)
		return error;

	error = rm_pda2_set_page(ts, RM_PDA2_PAGE_ENABLE_PDA);
	if (error)
		return error;

	return rm_pda2_read(ts, addr & 0xff, buf, 4);
}

static int rm_pda2_check_i2c(struct rm_pda2_ts *ts, u8 *id)
{
	return rm_pda2_pda_read(ts, RM_PDA_CHECK_I2C_ADDR, id);
}

/* raydium_fw_update_check(): FW version is in page 0, register 0x06 */
static int rm_pda2_read_fw_version(struct rm_pda2_ts *ts, u32 *version)
{
	u8 buf[4];
	int error;

	error = rm_pda2_set_page(ts, RM_PDA2_PAGE_0);
	if (error)
		return error;

	error = rm_pda2_read(ts, RM_PDA2_REG_FW_VERSION, buf, sizeof(buf));
	if (error)
		return error;

	/* Downstream swaps the two low bytes */
	*version = (buf[0] << 24) | (buf[1] << 16) | (buf[3] << 8) | buf[2];
	return 0;
}

static void rm_pda2_report_touches(struct rm_pda2_ts *ts, const u8 *buf,
				   unsigned int count)
{
	struct input_dev *input = ts->input;
	bool slot_used[RM_PDA2_MAX_TOUCHES] = { };
	int slot_of[RM_PDA2_MAX_TOUCHES];
	unsigned int i, j;

	/* Keep points whose tracking ID already owns a slot in that slot */
	for (i = 0; i < count; i++) {
		u8 id = buf[i * RM_PT_LEN + RM_PT_ID];

		slot_of[i] = -1;
		for (j = 0; j < RM_PDA2_MAX_TOUCHES; j++) {
			if (!slot_used[j] && ts->slot_id[j] == id) {
				slot_of[i] = j;
				slot_used[j] = true;
				break;
			}
		}
	}

	/* Give new tracking IDs a slot that is not used in this frame */
	for (i = 0; i < count; i++) {
		if (slot_of[i] >= 0)
			continue;

		for (j = 0; j < RM_PDA2_MAX_TOUCHES; j++) {
			if (!slot_used[j]) {
				slot_of[i] = j;
				slot_used[j] = true;
				ts->slot_id[j] = buf[i * RM_PT_LEN + RM_PT_ID];
				break;
			}
		}
	}

	for (i = 0; i < count; i++) {
		const u8 *pt = &buf[i * RM_PT_LEN];
		u16 wx, wy;

		if (slot_of[i] < 0)
			continue;

		wx = get_unaligned_le16(&pt[RM_PT_WX]);
		wy = get_unaligned_le16(&pt[RM_PT_WY]);

		input_mt_slot(input, slot_of[i]);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(input, &ts->prop,
				       get_unaligned_le16(&pt[RM_PT_X]),
				       get_unaligned_le16(&pt[RM_PT_Y]), true);
		input_report_abs(input, ABS_MT_PRESSURE,
				 get_unaligned_le16(&pt[RM_PT_PRESSURE]));
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, max(wx, wy));
		input_report_abs(input, ABS_MT_TOUCH_MINOR, min(wx, wy));
	}

	/* Slots not reported in this frame are released by the MT core */
	for (j = 0; j < RM_PDA2_MAX_TOUCHES; j++)
		if (!slot_used[j])
			ts->slot_id[j] = RM_PDA2_NO_ID;

	input_mt_sync_frame(input);
	input_sync(input);
}

static void rm_pda2_release_all(struct rm_pda2_ts *ts)
{
	rm_pda2_report_touches(ts, NULL, 0);
}

/*
 * In the ambient and sleep display modes the firmware scans at low power
 * and interrupts only for its wake gesture; it reports no points. Each such
 * interrupt keeps the system awake long enough for a second tap, and
 * wake_taps of them within RM_PDA2_DOUBLE_TAP_MS make one KEY_WAKEUP.
 */
static void rm_pda2_wake_gesture(struct rm_pda2_ts *ts)
{
	struct device *dev = &ts->client->dev;
	ktime_t now = ktime_get();
	u8 result[4];

	pm_wakeup_event(dev, RM_PDA2_DOUBLE_TAP_MS + 100);

	if (!rm_pda2_pda_read(ts, RM_PDA_GESTURE_RESULT_ADDR, result))
		dev_dbg(dev, "wake gesture: ready %#04x type %#04x direction %#04x\n",
			result[0], result[1], result[2]);

	if (READ_ONCE(wake_taps) >= 2 &&
	    (!ts->last_tap ||
	     ktime_ms_delta(now, ts->last_tap) > RM_PDA2_DOUBLE_TAP_MS)) {
		ts->last_tap = now;
		return;
	}

	ts->last_tap = 0;
	input_report_key(ts->input, KEY_WAKEUP, 1);
	input_sync(ts->input);
	input_report_key(ts->input, KEY_WAKEUP, 0);
	input_sync(ts->input);
}

/* raydium_read_touchdata() */
static irqreturn_t rm_pda2_irq(int irq, void *dev_id)
{
	struct rm_pda2_ts *ts = dev_id;
	struct device *dev = &ts->client->dev;
	u8 status[RM_STATUS_LEN];
	u8 buf[RM_PDA2_MAX_TOUCHES * RM_PT_LEN];
	unsigned int count;
	u8 ack = 0;
	int error;

	if (READ_ONCE(ts->display_mode) != RM_DISPLAY_ACTIVE)
		rm_pda2_wake_gesture(ts);

	error = rm_pda2_set_page(ts, RM_PDA2_PAGE_0);
	if (error)
		goto err;

	error = rm_pda2_read(ts, RM_PDA2_REG_TCH_RPT_STATUS,
			     status, sizeof(status));
	if (error)
		goto err;

	/*
	 * The firmware reports 0x1a when running normally. Anything else is
	 * typically seen once right after a reset; the downstream driver then
	 * skips the report without acknowledging it.
	 */
	if (status[RM_STATUS_FW_STATE] != RM_FW_STATE_NORMAL) {
		dev_dbg(dev, "abnormal FW state %#04x\n",
			status[RM_STATUS_FW_STATE]);
		return IRQ_HANDLED;
	}

	/* Same sequence number: report not updated, nothing to do */
	if (status[RM_STATUS_SEQ] == ts->last_seq)
		return IRQ_HANDLED;

	count = status[RM_STATUS_PT_AMOUNT];
	if (count > RM_PDA2_MAX_TOUCHES) {
		dev_dbg(dev, "invalid touch count %u\n", count);
		return IRQ_HANDLED;
	}

	if (count) {
		error = rm_pda2_read(ts, RM_PDA2_REG_TCH_RPT, buf,
				     count * RM_PT_LEN);
		if (error)
			goto err;
	}

	ts->last_seq = status[RM_STATUS_SEQ];

	/* Clear the sequence byte to let the IC prepare the next report */
	error = rm_pda2_write(ts, RM_PDA2_REG_TCH_RPT_STATUS, &ack, 1);
	if (error)
		goto err;

	rm_pda2_report_touches(ts, buf, count);

	return IRQ_HANDLED;

err:
	dev_err_ratelimited(dev, "failed to read touch report: %d\n", error);
	return IRQ_HANDLED;
}

static void rm_pda2_power_off(void *data)
{
	struct rm_pda2_ts *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
}

static int rm_pda2_power_on(struct rm_pda2_ts *ts)
{
	int error;

	/* Reset is held asserted from gpiod request until here */
	error = regulator_bulk_enable(ARRAY_SIZE(ts->supplies), ts->supplies);
	if (error)
		return error;

	usleep_range(RM_PDA2_POWERON_DELAY_US, RM_PDA2_POWERON_DELAY_US + 100);
	rm_pda2_hw_reset(ts);

	return 0;
}

/* raydium_ts_close(): page 0, then host command 0x30 (sleep) */
static void rm_pda2_sleep(struct rm_pda2_ts *ts)
{
	u8 cmd = RM_PDA2_HOST_CMD_PWR_SLEEP;
	int error;

	error = rm_pda2_set_page(ts, RM_PDA2_PAGE_0);
	if (!error)
		error = rm_pda2_write(ts, RM_PDA2_REG_HOST_CMD, &cmd, 1);
	if (error)
		dev_warn(&ts->client->dev,
			 "failed to put controller to sleep: %d\n", error);

	/* Even if the command failed, the next start resets the controller. */
	ts->asleep = true;
}

/* raydium_notify_function(): host command 0x33 with the display mode */
static int rm_pda2_set_display_mode(struct rm_pda2_ts *ts, u8 mode)
{
	u8 cmd[4] = { RM_PDA2_HOST_CMD_DISPLAY_MODE, 0, mode, 0 };
	int error;

	error = rm_pda2_set_page(ts, RM_PDA2_PAGE_0);
	if (!error)
		error = rm_pda2_write(ts, RM_PDA2_REG_HOST_CMD, cmd, sizeof(cmd));
	if (!error) {
		ts->last_tap = 0;
		WRITE_ONCE(ts->display_mode, mode);
	}

	return error;
}

/*
 * display_mode: "active", "ambient" or "sleep". The downstream driver
 * sends ambient with the panel in its low-power (always-on) state and sleep
 * with the panel off; in both the controller scans at low power for its
 * wake gesture, which this driver reports as KEY_WAKEUP and, if the device
 * may wake the system, as a system wakeup. Normal touch reports resume in
 * "active". Only while the input device is open and not inhibited.
 */
static const char * const rm_pda2_display_modes[] = {
	[RM_DISPLAY_ACTIVE] = "active",
	[RM_DISPLAY_AMBIENT] = "ambient",
	[RM_DISPLAY_SLEEP] = "sleep",
};

static ssize_t display_mode_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct rm_pda2_ts *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
			  rm_pda2_display_modes[READ_ONCE(ts->display_mode)]);
}

static ssize_t display_mode_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct rm_pda2_ts *ts = dev_get_drvdata(dev);
	int mode, error;

	mode = sysfs_match_string(rm_pda2_display_modes, buf);
	if (mode < 0)
		return mode;

	guard(mutex)(&ts->input->mutex);
	if (!input_device_enabled(ts->input) || ts->asleep)
		return -EBUSY;

	if (mode != RM_DISPLAY_ACTIVE)
		rm_pda2_release_all(ts);

	error = rm_pda2_set_display_mode(ts, mode);

	return error ? error : len;
}
static DEVICE_ATTR_RW(display_mode);

static struct attribute *rm_pda2_attrs[] = {
	&dev_attr_display_mode.attr,
	NULL
};
ATTRIBUTE_GROUPS(rm_pda2);

/*
 * The controller scans only while the input device is open and not
 * inhibited; otherwise it sleeps. Userspace that turns the screen off can
 * write 1 to the input device's "inhibited" attribute to stop scanning.
 */
static int rm_pda2_start(struct rm_pda2_ts *ts)
{
	/* raydium_ts_open(): the controller is woken by a hardware reset */
	if (ts->asleep) {
		rm_pda2_hw_reset(ts);
		ts->asleep = false;
		ts->display_mode = RM_DISPLAY_ACTIVE;
	}

	enable_irq(ts->client->irq);

	return 0;
}

static void rm_pda2_stop(struct rm_pda2_ts *ts)
{
	disable_irq(ts->client->irq);
	rm_pda2_sleep(ts);
	rm_pda2_release_all(ts);
}

static int rm_pda2_open(struct input_dev *input)
{
	return rm_pda2_start(input_get_drvdata(input));
}

static void rm_pda2_close(struct input_dev *input)
{
	rm_pda2_stop(input_get_drvdata(input));
}

static int rm_pda2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct rm_pda2_ts *ts;
	struct input_dev *input;
	u8 id[4];
	u32 fw_version;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENXIO;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	memset(ts->slot_id, RM_PDA2_NO_ID, sizeof(ts->slot_id));
	i2c_set_clientdata(client, ts);

	ts->supplies[0].supply = "vdd";
	ts->supplies[1].supply = "vddio";
	error = devm_regulator_bulk_get(dev, ARRAY_SIZE(ts->supplies),
					ts->supplies);
	if (error)
		return dev_err_probe(dev, error, "failed to get regulators\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset gpio\n");

	error = rm_pda2_power_on(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to power on\n");

	error = devm_add_action_or_reset(dev, rm_pda2_power_off, ts);
	if (error)
		return error;

	error = rm_pda2_check_i2c(ts, id);
	if (error)
		return dev_err_probe(dev, error, "no response from controller\n");

	error = rm_pda2_read_fw_version(ts, &fw_version);
	if (error)
		return dev_err_probe(dev, error, "failed to read FW version\n");

	dev_info(dev, "check-I2C %02x%02x, FW version %08x\n",
		 id[3], id[2], fw_version);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "Raydium PDA2 Touchscreen";
	input->id.bustype = BUS_I2C;
	input->open = rm_pda2_open;
	input->close = rm_pda2_close;
	input_set_drvdata(input, ts);
	input_set_capability(input, EV_KEY, KEY_WAKEUP);

	input_set_abs_params(input, ABS_MT_POSITION_X,
			     0, RM_PDA2_DEFAULT_MAX_X, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y,
			     0, RM_PDA2_DEFAULT_MAX_Y, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE,
			     0, RM_PDA2_MAX_PRESSURE, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR,
			     0, RM_PDA2_MAX_WIDTH, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR,
			     0, RM_PDA2_MAX_WIDTH, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	error = input_mt_init_slots(input, RM_PDA2_MAX_TOUCHES,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	/* Trigger type comes from the device tree */
	/* Enabled by the first open */
	error = devm_request_threaded_irq(dev, client->irq, NULL, rm_pda2_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN,
					  client->name, ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request IRQ\n");

	/* Sleep until someone opens the device */
	rm_pda2_sleep(ts);

	error = input_register_device(input);
	if (error)
		return error;

	return 0;
}

static int rm_pda2_suspend(struct device *dev)
{
	struct rm_pda2_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	if (!input_device_enabled(ts->input))
		return 0;

	/*
	 * Gesture wake: leave the controller scanning in its low-power
	 * display mode. The I2C core arms the IRQ as a wake IRQ when the
	 * node has "wakeup-source" and wakeup is enabled.
	 */
	if (ts->display_mode != RM_DISPLAY_ACTIVE && device_may_wakeup(dev))
		return 0;

	rm_pda2_stop(ts);

	return 0;
}

static int rm_pda2_resume(struct device *dev)
{
	struct rm_pda2_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	if (!input_device_enabled(ts->input))
		return 0;

	if (ts->display_mode != RM_DISPLAY_ACTIVE && !ts->asleep &&
	    device_may_wakeup(dev))
		return 0;

	return rm_pda2_start(ts);
}

static DEFINE_SIMPLE_DEV_PM_OPS(rm_pda2_pm_ops, rm_pda2_suspend, rm_pda2_resume);

static const struct i2c_device_id rm_pda2_id[] = {
	{ "ub128blx01" },
	{ "raydium-pda2" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rm_pda2_id);

static const struct of_device_id rm_pda2_of_match[] = {
	{ .compatible = "raydium,ub128blx01" },
	{ .compatible = "raydium,pda2" },
	{ }
};
MODULE_DEVICE_TABLE(of, rm_pda2_of_match);

static struct i2c_driver rm_pda2_driver = {
	.driver = {
		.name = "raydium-pda2",
		.of_match_table = rm_pda2_of_match,
		.pm = pm_sleep_ptr(&rm_pda2_pm_ops),
		.dev_groups = rm_pda2_groups,
	},
	.probe = rm_pda2_probe,
	.id_table = rm_pda2_id,
};
module_i2c_driver(rm_pda2_driver);

MODULE_DESCRIPTION("Raydium PDA2 touchscreen driver");
MODULE_LICENSE("GPL");
