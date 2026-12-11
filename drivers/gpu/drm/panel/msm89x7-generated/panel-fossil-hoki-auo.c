// SPDX-License-Identifier: GPL-2.0-only
/*
 * AUO 416x416 AMOLED command-mode DSI panel of the Fossil Gen 6 (hoki).
 *
 * Generated with linux-mdss-dsi-panel-driver-generator from the stock
 * merged device tree (qcom,mdss_dsi_auo_416p_amoled_cmd, "AUO 416p AMOLED
 * command mode dsi panel"), then adjusted by hand for the board's power
 * sequencing (1.8 V vddio, panel power enable GPIO).
 *   Copyright (c) 2020, The Linux Foundation. All rights reserved.
 *
 * The visible 416 columns start at controller column 30 (0x1e), which
 * the init sequence programs through the column address and partial
 * area registers.
 *
 * Everything sent to the panel is the stock sequence, byte for byte and
 * with the stock packet types (qcom,mdss-dsi-on/off-command of the running
 * stock DT, /sys/firmware/fdt):
 *  - power on: vddio on, enable GPIO high, reset deasserted, 10 ms
 *    (qcom,mdss-dsi-reset-sequence = <1 10>), then the on commands in LP;
 *  - power off: display off, sleep in, 120 ms, in HS. Like the stock
 *    kernel, the reset and enable GPIOs are left as they are (it only
 *    frees them), so the panel sleeps instead of losing power;
 *  - brightness: DCS 0x51 with one parameter byte as a short write (0x15),
 *    as the stock bl_ctrl_dcs does, range 0..255.
 * The GPIOs are not touched at probe: the bootloader lit the panel, and it
 * keeps its picture until DSI is really up and prepare() runs. If the panel
 * then reports itself awake with the display on, prepare() leaves it as the
 * bootloader set it up and its picture stays until the first frame arrives:
 * the on commands start with brightness 0 and take 120 ms, a dip to black.
 */

#include <linux/backlight.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct hoki_auo {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vddio;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *reset_gpio;
	struct mutex lock;	/* prepared, idle, and every DCS write */
	bool prepared;
	bool idle;
};

static inline
struct hoki_auo *to_hoki_auo(struct drm_panel *panel)
{
	return container_of_const(panel, struct hoki_auo, panel);
}

/* Stock: enable GPIO high, then qcom,mdss-dsi-reset-sequence = <1 10>. */
static int hoki_auo_power_gpios(struct hoki_auo *ctx)
{
	int ret;

	if (ctx->enable_gpio) {
		ret = gpiod_direction_output(ctx->enable_gpio, 1);
		if (ret)
			return ret;
	}

	/* Logical 0 = deasserted = line high (the GPIO is active low). */
	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (ret)
		return ret;

	usleep_range(10000, 11000);
	return 0;
}

/* One-byte DCS 0x51 as a short write (0x15), as stock bl_ctrl_dcs sends it. */
static void hoki_auo_brightness_multi(struct mipi_dsi_multi_context *dsi_ctx,
				      u8 level)
{
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx,
					 MIPI_DCS_SET_DISPLAY_BRIGHTNESS, level);
}

/* DCS get_power_mode bits */
#define HOKI_AUO_PM_DISPLAY_ON	BIT(2)
#define HOKI_AUO_PM_SLEEP_OUT	BIT(4)

/* The panel is awake with its display on, as the bootloader leaves it. */
static bool hoki_auo_is_lit(struct hoki_auo *ctx)
{
	u8 mode;

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	if (mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode) < 0)
		return false;

	return (mode & (HOKI_AUO_PM_DISPLAY_ON | HOKI_AUO_PM_SLEEP_OUT)) ==
	       (HOKI_AUO_PM_DISPLAY_ON | HOKI_AUO_PM_SLEEP_OUT);
}

static int hoki_auo_on(struct hoki_auo *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_nop_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 1000, 2000);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x2a,
					 0x00, 0x1e, 0x01, 0xbd);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x2b,
					 0x00, 0x00, 0x01, 0x9f);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x30,
					 0x00, 0x00, 0x01, 0x9f);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x31,
					 0x00, 0x1e, 0x01, 0xbd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_ENTER_PARTIAL_MODE);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	hoki_auo_brightness_multi(&dsi_ctx, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x00);
	mipi_dsi_msleep(&dsi_ctx, 40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0xff);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 30);

	return dsi_ctx.accum_err;
}

static int hoki_auo_off(struct hoki_auo *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

/*
 * Panel idle mode (DCS 0x39/0x38): the panel drops to its low refresh
 * rate (15 Hz, stock qcom,mdss-dsi-idle-fps) and reduced colour depth.
 * Stock sends idle on in HS and idle off in LP, each as page select
 * "fe 00" then the DCS command, with 30 ms after it. Caller holds the lock
 * and the panel is prepared.
 */
static int hoki_auo_set_idle_locked(struct hoki_auo *ctx, bool on)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned long old_flags = dsi->mode_flags;

	if (on == ctx->idle)
		return 0;

	if (on)
		dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	else
		dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	if (on)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_ENTER_IDLE_MODE);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_EXIT_IDLE_MODE);
	mipi_dsi_msleep(&dsi_ctx, 30);

	dsi->mode_flags = old_flags;

	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	ctx->idle = on;
	return 0;
}

static int hoki_auo_prepare(struct drm_panel *panel)
{
	struct hoki_auo *ctx = to_hoki_auo(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	guard(mutex)(&ctx->lock);

	ret = regulator_enable(ctx->vddio);
	if (ret < 0) {
		dev_err(dev, "Failed to enable vddio: %d\n", ret);
		return ret;
	}

	ret = hoki_auo_power_gpios(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to drive the panel GPIOs: %d\n", ret);
		regulator_disable(ctx->vddio);
		return ret;
	}

	if (hoki_auo_is_lit(ctx)) {
		dev_info(dev, "panel already on: keeping the bootloader setup and picture\n");
		ctx->prepared = true;
		return 0;
	}

	ret = hoki_auo_on(ctx);
	if (ret < 0) {
		/* Like stock: no reset or power cut, only the vddio vote. */
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		regulator_disable(ctx->vddio);
		return ret;
	}

	ctx->prepared = true;
	ctx->idle = false;
	return 0;
}

static int hoki_auo_unprepare(struct drm_panel *panel)
{
	struct hoki_auo *ctx = to_hoki_auo(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	guard(mutex)(&ctx->lock);

	/*
	 * The panel keeps power and reset across off, so its idle bit could
	 * survive into the next power-on: leave idle before sleeping.
	 */
	if (ctx->idle && hoki_auo_set_idle_locked(ctx, false))
		dev_warn(dev, "Failed to leave idle mode before power off\n");
	ctx->idle = false;
	ctx->prepared = false;

	ret = hoki_auo_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	/* Stock leaves reset and enable as they are: the panel sleeps. */
	regulator_disable(ctx->vddio);

	return 0;
}

/*
 * Command mode: the porches are never sent, and the panel scans out of its
 * own RAM at 45 Hz (TE on gpio24). What the mode sets is the DSI link rate:
 * bit clock = clock * 24 bpp / 1 lane. Stock runs pclk 12.85 MHz, byte
 * clock 38.55 MHz, bit clock 308.4 MHz (VCO 1233.6 MHz / 8; stock
 * clk_summary), and the 12nm PHY timings below are the stock ones for that
 * rate. So the clock is the stock pclk, and the unused horizontal back
 * porch is padded (stock: 6) so that vrefresh stays 45, which the MDP5
 * tear check is computed from: 12850000 / (680 * 420) = 44.99 -> 45.
 * At the porch-derived rate (8.1 MHz pclk, 195 Mbit/s) a frame would take
 * almost a whole 22 ms TE period to send.
 */
static const struct drm_display_mode hoki_auo_mode = {
	.clock = 12850,
	.hdisplay = 416,
	.hsync_start = 416 + 4,
	.hsync_end = 416 + 4 + 4,
	.htotal = 680,
	.vdisplay = 416,
	.vsync_start = 416 + 1,
	.vsync_end = 416 + 1 + 2,
	.vtotal = 416 + 1 + 2 + 1,
	.width_mm = 33,
	.height_mm = 33,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int hoki_auo_get_modes(struct drm_panel *panel,
				     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &hoki_auo_mode);
}

static const struct drm_panel_funcs hoki_auo_panel_funcs = {
	.prepare = hoki_auo_prepare,
	.unprepare = hoki_auo_unprepare,
	.get_modes = hoki_auo_get_modes,
};

/*
 * The stock kernel never reads the brightness back, so neither do we
 * (no get_brightness: actual_brightness reports the last value set).
 * While the panel is off nothing is sent; drm_panel_enable() applies the
 * stored value through backlight_enable() on the next power-on.
 */
static int hoki_auo_bl_update_status(struct backlight_device *bl)
{
	struct hoki_auo *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned long old_flags;

	guard(mutex)(&ctx->lock);

	if (!ctx->prepared)
		return 0;

	old_flags = dsi->mode_flags;
	/* Stock sends brightness in HS mode. */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	hoki_auo_brightness_multi(&dsi_ctx, backlight_get_brightness(bl));
	dsi->mode_flags = old_flags;

	return dsi_ctx.accum_err;
}

/*
 * idle_mode (0/1) on the panel's DSI device: enter or leave panel idle mode.
 * Only while the panel is powered (-EBUSY otherwise). It needs the DSI host
 * powered: with msm.dsi_self_refresh_power_off=1 a write made while the
 * display is in self refresh fails, so write it right after the commit
 * that should be shown in idle.
 */
static ssize_t idle_mode_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct hoki_auo *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->idle));
}

static ssize_t idle_mode_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t len)
{
	struct hoki_auo *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	scoped_guard(mutex, &ctx->lock) {
		if (!ctx->prepared)
			ret = -EBUSY;
		else
			ret = hoki_auo_set_idle_locked(ctx, on);
	}

	return ret ? ret : len;
}
static DEVICE_ATTR_RW(idle_mode);

static struct attribute *hoki_auo_attrs[] = {
	&dev_attr_idle_mode.attr,
	NULL
};
ATTRIBUTE_GROUPS(hoki_auo);

static const struct backlight_ops hoki_auo_bl_ops = {
	.update_status = hoki_auo_bl_update_status,
};

static struct backlight_device *
hoki_auo_create_backlight(struct hoki_auo *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		/* stock qcom,mdss-dsi-bl-max-level; HBM (0x66) is not used */
		.brightness = 128,
		.max_brightness = 255,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					      &hoki_auo_bl_ops, &props);
}

static int hoki_auo_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct hoki_auo *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct hoki_auo, panel,
				   &hoki_auo_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "Failed to get vddio regulator\n");

	/* GPIOD_ASIS: leave the bootloader-lit panel alone until prepare(). */
	ctx->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "Failed to get enable-gpios\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 1;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* Command mode: no MIPI_DSI_MODE_VIDEO. */
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = hoki_auo_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void hoki_auo_remove(struct mipi_dsi_device *dsi)
{
	struct hoki_auo *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id hoki_auo_of_match[] = {
	{ .compatible = "fossil,hoki-auo-416p-amoled" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, hoki_auo_of_match);

static struct mipi_dsi_driver hoki_auo_driver = {
	.probe = hoki_auo_probe,
	.remove = hoki_auo_remove,
	.driver = {
		.name = "panel-auo-416p-amoled",
		.of_match_table = hoki_auo_of_match,
		.dev_groups = hoki_auo_groups,
	},
};
module_mipi_dsi_driver(hoki_auo_driver);

MODULE_DESCRIPTION("DRM driver for the Fossil Gen 6 AUO 416x416 AMOLED command mode DSI panel");
MODULE_LICENSE("GPL");
