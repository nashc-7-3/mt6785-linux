// SPDX-License-Identifier: GPL-2.0-only
/* Realme 8 (RMX3085) Samsung AMS643XY04 on LK's running DSI video link. */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>

#include <drm/drm_mipi_dsi.h>
#include <video/mipi_display.h>

struct ams643xy04 {
	struct mipi_dsi_device *dsi;
	bool resume_needed;
};

/*
 * Keep the rails, reset, D-PHY and LK's panel initialization untouched.
 * Because keep-boot-video only inserts VFP VM commands, avoid Sleep In (0x10),
 * which powers down the panel's internal state and requires a full LP re-init.
 * The backlight core serializes these calls, including sysfs brightness.
 */
static int ams643xy04_update(struct backlight_device *bl)
{
	struct ams643xy04 *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 level = bl->props.brightness;
	int ret;

	if (backlight_is_blank(bl)) {
		if (ctx->resume_needed)
			return 0;

		/* A timeout still needs a matching wake attempt. */
		ctx->resume_needed = true;
		ret = mipi_dsi_dcs_set_display_brightness_large(dsi, 0);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_dcs_set_display_off(dsi);
		if (ret < 0)
			return ret;
		msleep(20);
		dev_info(&dsi->dev, "panel sleep commands sent\n");
		return 0;
	}

	/* Stay on the normal 11-bit curve. HBM needs a separate sequence. */
	if (level)
		level = max_t(u16, level, 10);

	if (ctx->resume_needed) {
		const u8 ctrl = 0x20;

		/* Match vendor RMX3085 wake order: BCTRL + brightness, then Display On. */
		ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					 &ctrl, sizeof(ctrl));
		if (ret < 0) {
			dev_err(&dsi->dev, "wake BCTRL write failed: %d\n", ret);
			return ret;
		}
		ret = mipi_dsi_dcs_set_display_brightness_large(dsi, level);
		if (ret < 0) {
			dev_err(&dsi->dev, "wake brightness write failed: %d\n", ret);
			return ret;
		}
		msleep(20);
		ret = mipi_dsi_dcs_set_display_on(dsi);
		if (ret < 0) {
			dev_err(&dsi->dev, "wake Display On failed: %d\n", ret);
			return ret;
		}
		ctx->resume_needed = false;
		dev_info(&dsi->dev, "panel wake commands sent (brightness=%u)\n",
			 level);
		return 0;
	}

	return mipi_dsi_dcs_set_display_brightness_large(dsi, level);
}

static const struct backlight_ops ams643xy04_bl_ops = {
	.update_status = ams643xy04_update,
};

static int ams643xy04_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 255,
		.max_brightness = 2047,
	};
	struct ams643xy04 *ctx;
	struct backlight_device *bl;
	int ret;

	if (!of_property_read_bool(dsi->host->dev->of_node, "mediatek,keep-boot-video"))
		return -ENODEV;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->dsi = dsi;
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST;
	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return dev_err_probe(dev, ret, "cannot attach to boot video\n");

	bl = devm_backlight_device_register(dev, "ams643xy04", dev, ctx,
					    &ams643xy04_bl_ops, &props);
	return PTR_ERR_OR_ZERO(bl);
}

static const struct of_device_id ams643xy04_of_match[] = {
	{ .compatible = "samsung,ams643xy04" },
	{ }
};
MODULE_DEVICE_TABLE(of, ams643xy04_of_match);

static struct mipi_dsi_driver ams643xy04_driver = {
	.probe = ams643xy04_probe,
	.driver = {
		.name = "panel-samsung-ams643xy04",
		.of_match_table = ams643xy04_of_match,
	},
};
module_mipi_dsi_driver(ams643xy04_driver);

MODULE_DESCRIPTION("Samsung AMS643XY04 DSI boot video panel");
MODULE_LICENSE("GPL");
