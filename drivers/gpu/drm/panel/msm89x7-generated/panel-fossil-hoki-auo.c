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
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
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
};

static inline
struct hoki_auo *to_hoki_auo(struct drm_panel *panel)
{
	return container_of_const(panel, struct hoki_auo, panel);
}

static void hoki_auo_reset(struct hoki_auo *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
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
	mipi_dsi_dcs_set_display_brightness_multi(&dsi_ctx, 0x0000);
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

static int hoki_auo_prepare(struct drm_panel *panel)
{
	struct hoki_auo *ctx = to_hoki_auo(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_enable(ctx->vddio);
	if (ret < 0) {
		dev_err(dev, "Failed to enable vddio: %d\n", ret);
		return ret;
	}
	gpiod_set_value_cansleep(ctx->enable_gpio, 1);
	usleep_range(5000, 6000);

	hoki_auo_reset(ctx);

	ret = hoki_auo_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		gpiod_set_value_cansleep(ctx->enable_gpio, 0);
		regulator_disable(ctx->vddio);
		return ret;
	}

	return 0;
}

static int hoki_auo_unprepare(struct drm_panel *panel)
{
	struct hoki_auo *ctx = to_hoki_auo(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = hoki_auo_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	regulator_disable(ctx->vddio);

	return 0;
}

static const struct drm_display_mode hoki_auo_mode = {
	.clock = (416 + 4 + 4 + 6) * (416 + 1 + 2 + 1) * 45 / 1000,
	.hdisplay = 416,
	.hsync_start = 416 + 4,
	.hsync_end = 416 + 4 + 4,
	.htotal = 416 + 4 + 4 + 6,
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

static int hoki_auo_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness(dsi, brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return 0;
}

/* TODO: check that actual_brightness reads back correctly on hardware. */
static int hoki_auo_bl_get_brightness(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness;
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_get_display_brightness(dsi, &brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return brightness & 0xff;
}

static const struct backlight_ops hoki_auo_bl_ops = {
	.update_status = hoki_auo_bl_update_status,
	.get_brightness = hoki_auo_bl_get_brightness,
};

static struct backlight_device *
hoki_auo_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 255,
		.max_brightness = 255,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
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

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "Failed to get vddio regulator\n");

	ctx->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "Failed to get enable-gpios\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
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

	ctx->panel.backlight = hoki_auo_create_backlight(dsi);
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
	},
};
module_mipi_dsi_driver(hoki_auo_driver);

MODULE_DESCRIPTION("DRM driver for the Fossil Gen 6 AUO 416x416 AMOLED command mode DSI panel");
MODULE_LICENSE("GPL");
