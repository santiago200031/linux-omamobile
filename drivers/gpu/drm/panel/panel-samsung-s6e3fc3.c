// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E3FC3 DSI command-mode AMOLED panel, P10 (Google Pixel 7)
 *
 * Command sequences from Google's GPL panel driver
 * (google-modules/display/samsung/panel/panel-samsung-s6e3fc3-p10.c),
 * restricted to the EVT1 and later panels that ship in phones. Local HBM,
 * low-power (AOD) modes and the panel revision reads are left out.
 *
 * The bootloader powers the panel on and leaves it running. When the
 * reset line is released at probe, the driver takes the panel over as it
 * is: it sends nothing until the brightness or the power state changes.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * Normal range; on P10, 2048..4095 are the high brightness mode (HBM) levels,
 * while r8q uses 0..1023. The vendor driver's lowest level is 4.
 */
#define S6E3FC3_MIN_BRIGHTNESS		4

#define S6E3FC3_WRCTRLD_BCTRL		0x20

struct s6e3fc3_desc {
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	const u8 *pps;
	u16 slice_height;
	u16 max_brightness;
	u16 default_brightness;
	bool wrap_lvl0_on_off;
	bool has_te2;
	bool has_c2_9d;
	void (*init)(struct mipi_dsi_multi_context *ctx);
};

struct s6e3fc3 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	struct regulator *avdd_supply;
	struct regulator *vdd3_supply;
	const struct s6e3fc3_desc *desc;
	struct drm_dsc_config dsc;
	bool display_off;
};

static const struct regulator_bulk_data s6e3fc3_supplies[] = {
	{ .supply = "vddi" },
	{ .supply = "vci" },
};

static const u8 s6e3fc3_p10_pps[sizeof(struct drm_dsc_picture_parameter_set)] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
	0x04, 0x38, 0x00, 0x30, 0x02, 0x1c, 0x02, 0x1c,
	0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x04, 0xa6,
	0x00, 0x07, 0x00, 0x0c, 0x02, 0x0b, 0x02, 0x1f,
	0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
	0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
	0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
	0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
	0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
};

static const u8 s6e3fc3_r8q_pps[sizeof(struct drm_dsc_picture_parameter_set)] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
	0x04, 0x38, 0x00, 0x28, 0x02, 0x1c, 0x02, 0x1c,
	0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x03, 0xdd,
	0x00, 0x07, 0x00, 0x0c, 0x02, 0x77, 0x02, 0x8b,
	0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
	0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
	0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
	0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
	0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
};

static inline struct s6e3fc3 *to_s6e3fc3(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3fc3, panel);
}

#define s6e3fc3_unlock_lvl2(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define s6e3fc3_lock_lvl2(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)
#define s6e3fc3_freq_update(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x0f)

static void s6e3fc3_reset(struct s6e3fc3 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

/*
 * Cold init after reset (Google's s6e3fc3_p10_init_cmds), for 60 Hz in the
 * HS operating mode, the vendor driver's default.
 */
static void s6e3fc3_p10_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);

	/* TE on, a bare 0x35 as the vendor driver sends it */
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON);
	mipi_dsi_dcs_set_column_address_multi(ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(ctx, 0, 2400 - 1);

	s6e3fc3_unlock_lvl2(ctx);
	/* TE width */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x01, 0x09, 0x5c, 0x00, 0x0b);
	/* FQ CON */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x00);
	/* HW, V-total */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x0e, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x04, 0xd4);
	/* source change */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x4c, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf6, 0x48, 0x21);
	/* LTPS change */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x88, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x2d, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x8e, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x2d, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xa6, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x05, 0x18, 0x22, 0x21);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xbf, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x09, 0x28);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xc5, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x09, 0x28);
	/* EM off setting */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xdf, 0x66);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x66, 0x71);
	s6e3fc3_freq_update(ctx);
	s6e3fc3_lock_lvl2(ctx);

	/* 60 Hz (0x60 0x08 is 90 Hz) */
	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x00);
	s6e3fc3_freq_update(ctx);
	s6e3fc3_lock_lvl2(ctx);
}

/* Cold init for AMS646YD01 (Samsung Galaxy S20 FE / r8q) at 120 Hz */
static void s6e3fc3_r8q_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);

	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2,
				     0x00, 0x05, 0x0e, 0x58, 0x54, 0x01, 0x0c, 0x00,
				     0x04, 0x27, 0x24, 0x2f, 0xb0, 0x0c, 0x09, 0x74,
				     0x26, 0xe4, 0x0c, 0x00, 0x04, 0x10, 0x00, 0x10,
				     0x26, 0xa8, 0x10, 0x00, 0x10, 0x10, 0x34, 0x10,
				     0x00, 0x40, 0x30, 0xc8, 0x00, 0xc8, 0x00, 0x00,
				     0xce);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON, 0x00);
	mipi_dsi_dcs_set_column_address_multi(ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(ctx, 0, 2400 - 1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xe5, 0x15);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xed, 0x44, 0x4c, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x04, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x54);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcc, 0x5c, 0x51);
	s6e3fc3_lock_lvl2(ctx);
}

static void s6e3fc3_r8q_post_dsc_init(struct mipi_dsi_multi_context *ctx)
{
	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x2e, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x92, 0x63);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x63, 0x04);
	s6e3fc3_freq_update(ctx);
	mipi_dsi_msleep(ctx, 90);
	s6e3fc3_lock_lvl2(ctx);
}

/*
 * TE2 on, with the vendor driver's timings for 60 and 90 Hz and for its
 * low-power mode (s6e3fc3_p10_send_te2_cmds()). 0xf2 0xcc and 0xf2 0xc4
 * switch the global parameter offset (0xb0) between 10 and 8 bits.
 */
static void s6e3fc3_te2(struct mipi_dsi_multi_context *ctx)
{
	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0xcc);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x26, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x03, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0xaf, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00, 0x00, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x01, 0x2f, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00, 0x00, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x01, 0xaf, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00, 0x00, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0xc4);
	s6e3fc3_freq_update(ctx);
	s6e3fc3_lock_lvl2(ctx);
}

/*
 * DSC on: compression mode and the vendor PPS (DSI data type 0x0a) verbatim;
 * P10 additionally enables MIC off and the panel's DSC decoder register.
 */
static void s6e3fc3_dsc(struct s6e3fc3 *ctx,
			struct mipi_dsi_multi_context *dsi_ctx)
{
	const struct drm_dsc_picture_parameter_set *pps =
		(const void *)ctx->desc->pps;

	mipi_dsi_compression_mode_multi(dsi_ctx, true);
	mipi_dsi_picture_parameter_set_multi(dsi_ctx, pps);
	if (ctx->desc->has_c2_9d) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2, 0x14);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9d, 0x01);
	}
}

static int s6e3fc3_enable_supplies(struct s6e3fc3 *ctx)
{
	int ret;

	if (ctx->vdd3_supply) {
		ret = regulator_enable(ctx->vdd3_supply);
		if (ret < 0)
			return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(s6e3fc3_supplies), ctx->supplies);
	if (ret < 0)
		goto err_vdd3;

	if (ctx->avdd_supply) {
		ret = regulator_enable(ctx->avdd_supply);
		if (ret < 0)
			goto err_bulk;
	}

	return 0;

err_bulk:
	regulator_bulk_disable(ARRAY_SIZE(s6e3fc3_supplies), ctx->supplies);
err_vdd3:
	if (ctx->vdd3_supply)
		regulator_disable(ctx->vdd3_supply);
	return ret;
}

static void s6e3fc3_disable_supplies(struct s6e3fc3 *ctx)
{
	if (ctx->avdd_supply)
		regulator_disable(ctx->avdd_supply);
	regulator_bulk_disable(ARRAY_SIZE(s6e3fc3_supplies), ctx->supplies);
	if (ctx->vdd3_supply)
		regulator_disable(ctx->vdd3_supply);
}

static void s6e3fc3_set_display_on(struct s6e3fc3 *ctx,
				   struct mipi_dsi_multi_context *dsi_ctx)
{
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0x5a, 0x5a);
}

static void s6e3fc3_set_display_off(struct s6e3fc3 *ctx,
				    struct mipi_dsi_multi_context *dsi_ctx)
{
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_set_display_off_multi(dsi_ctx);
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0x5a, 0x5a);
}

static int s6e3fc3_prepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	ret = s6e3fc3_enable_supplies(ctx);
	if (ret < 0)
		return ret;
	usleep_range(5000, 6000);

	s6e3fc3_reset(ctx);

	ctx->desc->init(&dsi_ctx);
	if (ctx->desc->has_te2)
		s6e3fc3_te2(&dsi_ctx);
	s6e3fc3_dsc(ctx, &dsi_ctx);
	if (!ctx->desc->has_te2)
		s6e3fc3_r8q_post_dsc_init(&dsi_ctx);
	/* normal brightness control, HBM and dimming off */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     S6E3FC3_WRCTRLD_BCTRL);
	if (dsi_ctx.accum_err) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		s6e3fc3_disable_supplies(ctx);
	}

	return dsi_ctx.accum_err;
}

static int s6e3fc3_enable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	s6e3fc3_set_display_on(ctx, &dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_off = false;

	return dsi_ctx.accum_err;
}

static int s6e3fc3_disable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	s6e3fc3_set_display_off(ctx, &dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_off = true;

	return dsi_ctx.accum_err;
}

static int s6e3fc3_unprepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* the vendor off set: display off, then sleep in and 120 ms */
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x5a, 0x5a);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	s6e3fc3_disable_supplies(ctx);

	return 0;
}

/* 1080x2400 at 60 Hz, the vendor driver's first mode */
static const struct drm_display_mode s6e3fc3_p10_mode = {
	.clock = (1080 + 32 + 12 + 26) * (2400 + 12 + 4 + 26) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 32,
	.hsync_end = 1080 + 32 + 12,
	.htotal = 1080 + 32 + 12 + 26,
	.vdisplay = 2400,
	.vsync_start = 2400 + 12,
	.vsync_end = 2400 + 12 + 4,
	.vtotal = 2400 + 12 + 4 + 26,
	.width_mm = 66,
	.height_mm = 146,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

/* 1080x2400 at 120 Hz (preferred) and 60 Hz for Samsung Galaxy S20 FE (r8q) */
static const struct drm_display_mode s6e3fc3_r8q_modes[] = {
	{
		.clock = (1080 + 80 + 84 + 88) * (2400 + 15 + 2 + 2) * 120 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 80,
		.hsync_end = 1080 + 80 + 84,
		.htotal = 1080 + 80 + 84 + 88,
		.vdisplay = 2400,
		.vsync_start = 2400 + 15,
		.vsync_end = 2400 + 15 + 2,
		.vtotal = 2400 + 15 + 2 + 2,
		.width_mm = 67,
		.height_mm = 150,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{
		.clock = (1080 + 80 + 84 + 88) * (2400 + 16 + 2 + 2) * 60 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 80,
		.hsync_end = 1080 + 80 + 84,
		.htotal = 1080 + 80 + 84 + 88,
		.vdisplay = 2400,
		.vsync_start = 2400 + 16,
		.vsync_end = 2400 + 16 + 2,
		.vtotal = 2400 + 16 + 2 + 2,
		.width_mm = 67,
		.height_mm = 150,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int s6e3fc3_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	unsigned int i;

	if (ctx->desc->num_modes == 1)
		return drm_connector_helper_get_modes_fixed(connector,
							    ctx->desc->modes);

	for (i = 0; i < ctx->desc->num_modes; i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &ctx->desc->modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = ctx->desc->modes[0].width_mm;
	connector->display_info.height_mm = ctx->desc->modes[0].height_mm;

	return ctx->desc->num_modes;
}

static const struct drm_panel_funcs s6e3fc3_panel_funcs = {
	.prepare = s6e3fc3_prepare,
	.enable = s6e3fc3_enable,
	.disable = s6e3fc3_disable,
	.unprepare = s6e3fc3_unprepare,
	.get_modes = s6e3fc3_get_modes,
};

/*
 * Levels below the vendor driver's lowest are raised to it. A blanked
 * backlight (bl_power) turns the display off, which keeps the panel out of
 * sleep with its registers intact, and unblanking turns it back on.
 */
static int s6e3fc3_bl_update_status(struct backlight_device *bl)
{
	struct s6e3fc3 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);

	if (backlight_is_blank(bl)) {
		if (!ctx->display_off) {
			s6e3fc3_set_display_off(ctx, &dsi_ctx);
			if (!dsi_ctx.accum_err)
				ctx->display_off = true;
		}
		return dsi_ctx.accum_err;
	}

	if (ctx->display_off) {
		s6e3fc3_set_display_on(ctx, &dsi_ctx);
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		ctx->display_off = false;
	}

	/* DBV, most significant byte first */
	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi,
			max_t(u16, brightness, S6E3FC3_MIN_BRIGHTNESS));
}

static const struct backlight_ops s6e3fc3_bl_ops = {
	.update_status = s6e3fc3_bl_update_status,
};

static int s6e3fc3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct s6e3fc3_desc *desc = of_device_get_match_data(dev);
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct s6e3fc3 *ctx;
	bool handover;
	int ret;

	if (!desc)
		return -EINVAL;

	props.brightness = desc->default_brightness;
	props.max_brightness = desc->max_brightness;

	ctx = devm_drm_panel_alloc(dev, struct s6e3fc3, panel,
				   &s6e3fc3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = desc;

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(s6e3fc3_supplies),
					    s6e3fc3_supplies, &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ctx->avdd_supply = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(ctx->avdd_supply)) {
		if (PTR_ERR(ctx->avdd_supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ctx->avdd_supply),
					     "failed to get avdd regulator\n");
		ctx->avdd_supply = NULL;
	}

	ctx->vdd3_supply = devm_regulator_get_optional(dev, "vdd3");
	if (IS_ERR(ctx->vdd3_supply)) {
		if (PTR_ERR(ctx->vdd3_supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ctx->vdd3_supply),
					     "failed to get vdd3 regulator\n");
		ctx->vdd3_supply = NULL;
	}

	/*
	 * Keep the line as the bootloader left it: driving it here would
	 * reset a running panel and blank the screen.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ret = gpiod_get_value_cansleep(ctx->reset_gpio);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read reset-gpios\n");
	handover = !ret;

	if (handover) {
		/* Hold the rails the bootloader turned on. */
		ret = s6e3fc3_enable_supplies(ctx);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to enable regulators\n");
		ret = gpiod_direction_output(ctx->reset_gpio, 0);
	} else {
		ret = gpiod_direction_output(ctx->reset_gpio, 1);
	}
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to set up reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* Two 540-px-wide slices, 8 bpc, 8 bpp, matching the vendor PPS. */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = desc->slice_height;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &s6e3fc3_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "failed to register backlight\n");
	ctx->panel.backlight = bl;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	dev_info(dev, "%s\n", handover ? "taken over from the bootloader" :
		 "held in reset");

	return 0;
}

static void s6e3fc3_remove(struct mipi_dsi_device *dsi)
{
	struct s6e3fc3 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct s6e3fc3_desc s6e3fc3_p10_desc = {
	.modes = &s6e3fc3_p10_mode,
	.num_modes = 1,
	.pps = s6e3fc3_p10_pps,
	.slice_height = 48,
	.max_brightness = 2047,
	.default_brightness = 1023,
	.wrap_lvl0_on_off = false,
	.has_te2 = true,
	.has_c2_9d = true,
	.init = s6e3fc3_p10_init,
};

static const struct s6e3fc3_desc s6e3fc3_r8q_desc = {
	.modes = s6e3fc3_r8q_modes,
	.num_modes = ARRAY_SIZE(s6e3fc3_r8q_modes),
	.pps = s6e3fc3_r8q_pps,
	.slice_height = 40,
	.max_brightness = 1023,
	.default_brightness = 511,
	.wrap_lvl0_on_off = true,
	.has_te2 = false,
	.has_c2_9d = false,
	.init = s6e3fc3_r8q_init,
};

static const struct of_device_id s6e3fc3_of_match[] = {
	{ .compatible = "samsung,s6e3fc3-p10", .data = &s6e3fc3_p10_desc },
	{ .compatible = "samsung,s6e3fc3-r8q", .data = &s6e3fc3_r8q_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6e3fc3_of_match);

static struct mipi_dsi_driver s6e3fc3_driver = {
	.probe = s6e3fc3_probe,
	.remove = s6e3fc3_remove,
	.driver = {
		.name = "panel-samsung-s6e3fc3",
		.of_match_table = s6e3fc3_of_match,
	},
};
module_mipi_dsi_driver(s6e3fc3_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung S6E3FC3 DSI command-mode panel");
MODULE_LICENSE("GPL");
