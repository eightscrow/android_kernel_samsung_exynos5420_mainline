// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6TNMR7: timing controller with a frame memory and a 2560x1600
 * AMOLED panel
 *
 * Copyright (c) 2012 Samsung Electronics
 *   Haowei Li <haowei.li@samsung.com>
 * Copyright (c) 2013-2014 Samsung Electronics Co., Ltd.
 * Copyright (c) 2026 eightscrow
 *
 * Registers, sequences and timings are from s6tnmr7_mipi_lcd.c of Samsung's
 * Linux 3.4 for the Exynos5420.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/ratelimit.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <video/mipi_display.h>

#include <drm/bridge/samsung-dsim.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include "dynamic_aid_s6tnmr7.h"
#include "dynamic_aid_s6tnmr7_RevC.h"
#include "dynamic_aid_s6tnmr7_RevF.h"

#define REG_ID			0x04
#define REG_GAMMA		0x83
#define REG_ERROR		0x99
/* The next access starts at this parameter of its register */
#define REG_OFFSET		0xb0

/* Register and parameter, as the vendor driver writes them */
#define ADDR_TSP_TE		0xb1c7
#define ADDR_MDNIE_ENABLE	0xb645
#define ADDR_MDNIE_UI_1		0xba82
#define ADDR_MDNIE_UI_2		0xbad4
#define ADDR_UPDATE		0xbb2e
#define ADDR_ELVSS		0xbb34
#define ADDR_ELVSS_NORMAL	0xbb35
#define ADDR_ACL		0xbb45
#define ADDR_ACL_AVERAGE	0xbb4a

/* The levels up to 300 cd/m2. The last one is for direct sunlight. */
#define NUM_LEVELS		IBRIGHTNESS_HBM
#define NUM_POINTS		(IV_MAX * CI_MAX)

/* The supplies are empty after this time, as on the vendor board */
#define S6TNMR7_OFF_MS		300

/*
 * One color of the calibration and of the gamma register: the points from V11
 * to V255, V3, the high bits of the points and VT. Only V255 has a high bit.
 */
enum {
	RAW_V11,
	RAW_V3 = IV_MAX - IV_11,
	RAW_HIGH,
	RAW_VT,
	RAW_SIZE
};

/* What differs between the panel revisions */
struct s6tnmr7_dimming {
	const int *vregout_voltage;
	const int *brightness_base;
	const int (*offset_gradation)[IV_MAX];
	const struct rgb_t (*offset_color)[IV_MAX];
	const unsigned char (*aor_cmd)[3];
	const struct elvss_t *elvss;
};

static const struct s6tnmr7_dimming s6tnmr7_dimming_rev_c = {
	.vregout_voltage = vregout_voltage_table_RevC,
	.brightness_base = brightness_base_table_RevC,
	.offset_gradation = offset_gradation_RevC,
	.offset_color = offset_color_RevC,
	.aor_cmd = aor_cmd_RevC,
	.elvss = elvss_table_RevD,
};

static const struct s6tnmr7_dimming s6tnmr7_dimming_rev_d = {
	.vregout_voltage = vregout_voltage_table_RevF,
	.brightness_base = brightness_base_table_RevF,
	.offset_gradation = offset_gradation_RevF,
	.offset_color = offset_color_RevF,
	.aor_cmd = aor_cmd_RevF,
	.elvss = elvss_table_RevD,
};

static const struct s6tnmr7_dimming s6tnmr7_dimming_rev_f = {
	.vregout_voltage = vregout_voltage_table_RevF,
	.brightness_base = brightness_base_table_RevF,
	.offset_gradation = offset_gradation_RevF,
	.offset_color = offset_color_RevF,
	.aor_cmd = aor_cmd_RevF,
	.elvss = elvss_table,
};

static const struct s6tnmr7_dimming s6tnmr7_dimming_latest = {
	.vregout_voltage = vregout_voltage_table,
	.brightness_base = brightness_base_table,
	.offset_gradation = offset_gradation,
	.offset_color = offset_color,
	.aor_cmd = aor_cmd,
	.elvss = elvss_table,
};

struct s6tnmr7 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vdd;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *ready_gpio;
	ktime_t off_time;	/* when the supplies went off */

	int error_irq;
	bool error_irq_off;
	struct ratelimit_state error_limit;

	/* protects the brightness commands and what is below */
	struct mutex lock;
	bool prepared;
	bool on;
	int level;		/* in the panel, -1: not known */

	bool calibrated;
	const struct s6tnmr7_dimming *dimming;
	u8 elvss_normal;
	u8 gamma[NUM_LEVELS][1 + CI_MAX * RAW_SIZE];
};

static struct s6tnmr7 *to_s6tnmr7(struct drm_panel *panel)
{
	return container_of(panel, struct s6tnmr7, panel);
}

static void s6tnmr7_write(struct mipi_dsi_multi_context *ctx, const u8 *data,
			  size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_host *host = dsi->host;
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.tx_buf = data,
		.tx_len = len,
	};
	ssize_t ret = -EOPNOTSUPP;

	if (ctx->accum_err)
		return;

	/* s6tnmr7_mipi_lcd.c uses a long packet even for one parameter. */
	if (len != 2) {
		mipi_dsi_dcs_write_buffer_multi(ctx, data, len);
		return;
	}

	if (dsi->mode_flags & MIPI_DSI_MODE_LPM)
		msg.flags = MIPI_DSI_MSG_USE_LPM;

	if (host->ops && host->ops->transfer)
		ret = host->ops->transfer(host, &msg);
	if (ret < 0) {
		ctx->accum_err = ret;
		dev_err(&dsi->dev, "write of 0x%02x failed: %zd\n", data[0], ret);
	}
}

static void s6tnmr7_select(struct mipi_dsi_multi_context *ctx, u16 addr)
{
	s6tnmr7_write(ctx, (u8[]){ REG_OFFSET, addr & 0xff }, 2);
}

static void s6tnmr7_set(struct mipi_dsi_multi_context *ctx, u16 addr, u8 value)
{
	s6tnmr7_select(ctx, addr);
	s6tnmr7_write(ctx, (u8[]){ addr >> 8, value }, 2);
}

static void s6tnmr7_read(struct mipi_dsi_multi_context *ctx, u8 reg, u8 *data,
			 size_t len)
{
	ssize_t ret;

	if (ctx->accum_err)
		return;

	/* the panel forgets this size without power */
	ret = mipi_dsi_set_maximum_return_packet_size(ctx->dsi, len);
	if (!ret)
		ret = mipi_dsi_dcs_read(ctx->dsi, reg, data, len);
	if (ret == len)
		return;

	dev_err(&ctx->dsi->dev, "read of 0x%02x failed: %zd\n", reg, ret);
	ctx->accum_err = ret < 0 ? ret : -EIO;
}

static void s6tnmr7_get(struct mipi_dsi_multi_context *ctx, u16 addr, u8 *data,
			size_t len)
{
	s6tnmr7_select(ctx, addr);
	s6tnmr7_read(ctx, addr >> 8, data, len);
}

static int s6tnmr7_sign_magnitude(u8 raw)
{
	return raw & 0x80 ? -(raw & 0x7f) : raw;
}

/* The offsets of this panel from the default gamma points */
static void s6tnmr7_unpack_offsets(const u8 *raw, int *offsets)
{
	int c, iv;

	for (c = 0; c < CI_MAX; c++, raw += RAW_SIZE) {
		offsets[IV_VT * CI_MAX + c] = raw[RAW_VT];
		offsets[IV_3 * CI_MAX + c] = s6tnmr7_sign_magnitude(raw[RAW_V3]);
		for (iv = IV_11; iv < IV_255; iv++)
			offsets[iv * CI_MAX + c] =
				s6tnmr7_sign_magnitude(raw[iv - IV_11]);
		offsets[IV_255 * CI_MAX + c] = raw[RAW_HIGH] & 0x80 ?
			-raw[IV_255 - IV_11] : raw[IV_255 - IV_11];
	}
}

static void s6tnmr7_pack_gamma(const int *points, u8 *raw)
{
	int c, iv;

	for (c = 0; c < CI_MAX; c++, raw += RAW_SIZE) {
		for (iv = IV_11; iv < IV_MAX; iv++)
			raw[iv - IV_11] = points[iv * CI_MAX + c];
		raw[RAW_V3] = points[IV_3 * CI_MAX + c];
		raw[RAW_HIGH] = points[IV_255 * CI_MAX + c] & 0x100 ? 0x80 : 0;
		raw[RAW_VT] = points[IV_VT * CI_MAX + c];
	}
}

static const struct s6tnmr7_dimming *s6tnmr7_get_dimming(u8 revision)
{
	if (revision < 3)
		return &s6tnmr7_dimming_rev_c;
	if (revision < 4)
		return &s6tnmr7_dimming_rev_d;
	if (revision < 6)
		return &s6tnmr7_dimming_rev_f;

	return &s6tnmr7_dimming_latest;
}

static int s6tnmr7_calculate_gamma(struct s6tnmr7 *s6, const u8 *raw)
{
	const struct s6tnmr7_dimming *dimming = s6->dimming;
	int offsets[NUM_POINTS];
	struct dynamic_aid_param_t param = {
		.vreg = dimming->vregout_voltage[0],
		.vref_h = dimming->vregout_voltage[1],
		.iv_tbl = index_voltage_table,
		.iv_max = IV_MAX,
		.mtp = offsets,
		.gamma_default = gamma_default,
		.formular = gamma_formula,
		.vt_voltage_value = vt_voltage_value,
		.ibr_tbl = index_brightness_table,
		.ibr_max = NUM_LEVELS,
		.br_base = dimming->brightness_base,
		.gc_tbls = gamma_curve_tables,
		.gc_lut = gamma_curve_lut,
		.offset_gra = dimming->offset_gradation,
		.offset_color = dimming->offset_color,
	};
	int i, ret;

	int *points __free(kfree) =
		kcalloc(NUM_LEVELS, NUM_POINTS * sizeof(*points), GFP_KERNEL);
	int **levels __free(kfree) =
		kcalloc(NUM_LEVELS, sizeof(*levels), GFP_KERNEL);
	if (!points || !levels)
		return -ENOMEM;

	for (i = 0; i < NUM_LEVELS; i++)
		levels[i] = points + i * NUM_POINTS;

	s6tnmr7_unpack_offsets(raw, offsets);
	ret = dynamic_aid(param, levels);
	if (ret)
		return ret;

	for (i = 0; i < NUM_LEVELS; i++) {
		s6->gamma[i][0] = REG_GAMMA;
		s6tnmr7_pack_gamma(levels[i], &s6->gamma[i][1]);
	}

	return 0;
}

/* Reads what the factory has stored in the panel, once. */
static int s6tnmr7_calibrate(struct s6tnmr7 *s6)
{
	static const u16 mtp_addr[CI_MAX] = { 0xd200, 0xd280, 0xd300 };
	struct mipi_dsi_multi_context ctx = { .dsi = s6->dsi };
	u8 raw[CI_MAX * RAW_SIZE], id[3];
	int c;

	s6->elvss_normal = 0;

	s6tnmr7_read(&ctx, REG_ID, id, sizeof(id));
	if (ctx.accum_err)
		return ctx.accum_err;

	dev_info(&s6->dsi->dev, "panel %*ph\n", (int)sizeof(id), id);
	if (id[0] != 0x52 || id[1] != 0x90 || id[2] > 7)
		return -ENODEV;

	s6->dimming = s6tnmr7_get_dimming(id[2]);

	/* open the registers for the tests in the factory */
	s6tnmr7_write(&ctx, (u8[]){ 0xf0, 0x5a, 0x5a }, 3);
	s6tnmr7_write(&ctx, (u8[]){ 0xf1, 0x5a, 0x5a }, 3);
	s6tnmr7_write(&ctx, (u8[]){ 0xfc, 0x5a, 0x5a }, 3);

	for (c = 0; c < CI_MAX; c++)
		s6tnmr7_get(&ctx, mtp_addr[c], raw + c * RAW_SIZE, RAW_SIZE);
	/* the vendor driver writes zero on panels before revision 3 */
	if (id[2] >= 3)
		s6tnmr7_get(&ctx, ADDR_ELVSS_NORMAL, &s6->elvss_normal, 1);
	if (ctx.accum_err)
		return ctx.accum_err;

	for (c = 0; c < CI_MAX; c++)
		if (raw[c * RAW_SIZE + RAW_VT] >= ARRAY_SIZE(vt_voltage_value))
			return -EINVAL;

	return s6tnmr7_calculate_gamma(s6, raw);
}

/* The curve of the vendor driver: finer steps below 30, linear from there on */
static int s6tnmr7_get_level(int brightness)
{
	static const u8 low[] = {
		2, 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17,
		17, 19, 20, 21, 22, 22, 24, 25, 27, 27, 29, 30,
	};
	int nits, level;

	if (brightness < ARRAY_SIZE(low))
		nits = low[brightness];
	else
		nits = 30 + (brightness - 30) * (300 - 30) / (255 - 30);

	for (level = 0; level < NUM_LEVELS - 1; level++)
		if (index_brightness_table[level] >= nits)
			break;

	return level;
}

static u8 s6tnmr7_get_elvss(struct s6tnmr7 *s6, int level)
{
	const struct elvss_t *elvss = s6->dimming->elvss;
	int i;

	for (i = 0; i < ELVSS_MAX - 1; i++)
		if (index_brightness_table[level] <= elvss[i].nits)
			break;

	return elvss[i].value;
}

/*
 * The commands of one level have to reach the panel between two frames, or it
 * shows a frame with parts of both levels.
 */
static int s6tnmr7_set_brightness(struct s6tnmr7 *s6)
{
	int level = s6tnmr7_get_level(s6->panel.backlight->props.brightness);
	struct mipi_dsi_multi_context ctx = { .dsi = s6->dsi };
	int tries = 3, ret;

	lockdep_assert_held(&s6->lock);

	if (level == s6->level)
		return 0;

	while ((ret = samsung_dsim_cmd_tx_begin(s6->dsi->host)) && --tries)
		usleep_range(5000, 6000);
	if (ret)
		return ret;

	s6tnmr7_write(&ctx, s6->gamma[level], sizeof(s6->gamma[level]));
	s6tnmr7_write(&ctx, s6->dimming->aor_cmd[level],
		      sizeof(s6->dimming->aor_cmd[level]));
	s6tnmr7_set(&ctx, ADDR_ELVSS, s6tnmr7_get_elvss(s6, level));
	s6tnmr7_set(&ctx, ADDR_UPDATE, 0x01);

	samsung_dsim_cmd_tx_end(s6->dsi->host);

	s6->level = ctx.accum_err ? -1 : level;

	return ctx.accum_err;
}

static void s6tnmr7_power_off(struct s6tnmr7 *s6)
{
	regulator_disable(s6->vdd);
	usleep_range(5000, 10000);
	gpiod_set_value_cansleep(s6->enable_gpio, 0);
	usleep_range(15000, 16000);
	s6->off_time = ktime_get_boottime();
}

static int s6tnmr7_power_on(struct s6tnmr7 *s6)
{
	int ready, ret, tries = 11;	/* as lcd_reset() of the vendor board */
	s64 off_ms = ktime_ms_delta(ktime_get_boottime(), s6->off_time);

	if (off_ms < S6TNMR7_OFF_MS)
		msleep(S6TNMR7_OFF_MS - off_ms);

	gpiod_set_value_cansleep(s6->enable_gpio, 1);
	usleep_range(10000, 12000);

	ret = regulator_enable(s6->vdd);
	if (ret) {
		gpiod_set_value_cansleep(s6->enable_gpio, 0);
		return ret;
	}

	msleep(150);
	while (!(ready = gpiod_get_value_cansleep(s6->ready_gpio)) && tries--)
		msleep(30);
	if (ready < 0) {
		s6tnmr7_power_off(s6);
		return ready;
	}
	if (!ready)
		dev_warn(&s6->dsi->dev, "no ready signal\n");
	usleep_range(5000, 10000);

	return 0;
}

static int s6tnmr7_init(struct s6tnmr7 *s6)
{
	struct mipi_dsi_multi_context ctx = { .dsi = s6->dsi };
	int tries = 5, ret;

	while (!s6->calibrated) {
		ret = s6tnmr7_calibrate(s6);
		if (!ret)
			s6->calibrated = true;
		else if (!--tries)
			return ret;
		else
			msleep(20);
	}

	/* no dimming of bright pictures */
	s6tnmr7_set(&ctx, ADDR_ELVSS_NORMAL, s6->elvss_normal);
	s6tnmr7_set(&ctx, ADDR_ACL, 0x10);
	s6tnmr7_set(&ctx, ADDR_ACL_AVERAGE, 0x1a);
	if (ctx.accum_err)
		return ctx.accum_err;

	s6->level = -1;
	ret = s6tnmr7_set_brightness(s6);
	if (ret)
		return ret;

	/* the vendor driver waits a frame after each part of a mode */
	s6tnmr7_set(&ctx, ADDR_MDNIE_ENABLE, 0x03);
	s6tnmr7_select(&ctx, ADDR_MDNIE_UI_1);
	s6tnmr7_write(&ctx, AUTO_UI_1, sizeof(AUTO_UI_1));
	mipi_dsi_msleep(&ctx, 17);
	s6tnmr7_select(&ctx, ADDR_MDNIE_UI_2);
	s6tnmr7_write(&ctx, AUTO_UI_2, sizeof(AUTO_UI_2));
	mipi_dsi_msleep(&ctx, 17);

	/* the touchscreen scans in step with the panel */
	s6tnmr7_select(&ctx, ADDR_TSP_TE);
	s6tnmr7_write(&ctx, (u8[]){ ADDR_TSP_TE >> 8, 0x07, 0x08 }, 3);

	return ctx.accum_err;
}

static int s6tnmr7_prepare(struct drm_panel *panel)
{
	struct s6tnmr7 *s6 = to_s6tnmr7(panel);
	int ret;

	guard(mutex)(&s6->lock);

	ret = s6tnmr7_power_on(s6);
	if (ret) {
		dev_err(panel->dev, "panel does not start: %d\n", ret);
		return ret;
	}

	ret = s6tnmr7_init(s6);
	if (ret) {
		dev_err(panel->dev, "failed to set the panel up: %d\n", ret);
		s6tnmr7_power_off(s6);
		return ret;
	}

	s6->prepared = true;

	return 0;
}

static int s6tnmr7_unprepare(struct drm_panel *panel)
{
	struct s6tnmr7 *s6 = to_s6tnmr7(panel);

	guard(mutex)(&s6->lock);

	s6->prepared = false;
	s6tnmr7_power_off(s6);

	return 0;
}

static int s6tnmr7_enable(struct drm_panel *panel)
{
	struct s6tnmr7 *s6 = to_s6tnmr7(panel);
	int ret;

	guard(mutex)(&s6->lock);

	/* the bridge comes here also after a failed prepare */
	if (!s6->prepared)
		return -ENODEV;

	ret = mipi_dsi_dcs_set_display_on(s6->dsi);
	if (ret)
		return ret;

	s6->on = true;
	if (s6->error_irq)
		enable_irq(s6->error_irq);

	return 0;
}

static int s6tnmr7_disable(struct drm_panel *panel)
{
	struct s6tnmr7 *s6 = to_s6tnmr7(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = s6->dsi };

	scoped_guard(mutex, &s6->lock)
		s6->on = false;

	if (s6->error_irq) {
		disable_irq(s6->error_irq);
		if (s6->error_irq_off) {
			s6->error_irq_off = false;
			enable_irq(s6->error_irq);
		}
	}

	mipi_dsi_dcs_set_display_off_multi(&ctx);
	msleep(160);

	/* Complete the disable even if the transfer failed. */
	return 0;
}

/*
 * The panel takes a frame at its own 59.94 Hz. The pixel clock is that of the
 * transfer and faster than this rate needs.
 */
static const struct drm_display_mode s6tnmr7_mode = {
	.clock = 249600,
	.hdisplay = 2560,
	.hsync_start = 2560 + 12,
	.hsync_end = 2560 + 12 + 4,
	.htotal = 2560 + 12 + 4 + 4,
	.vdisplay = 1600,
	.vsync_start = 1600 + 10,
	.vsync_end = 1600 + 10 + 1,
	.vtotal = 1600 + 10 + 1 + 3,
	.width_mm = 227,
	.height_mm = 142,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int s6tnmr7_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &s6tnmr7_mode);
}

static const struct drm_panel_funcs s6tnmr7_funcs = {
	.prepare = s6tnmr7_prepare,
	.enable = s6tnmr7_enable,
	.disable = s6tnmr7_disable,
	.unprepare = s6tnmr7_unprepare,
	.get_modes = s6tnmr7_get_modes,
};

static int s6tnmr7_backlight_update(struct backlight_device *backlight)
{
	struct s6tnmr7 *s6 = bl_get_data(backlight);
	bool sent = false;
	int ret = 0;

	scoped_guard(mutex, &s6->lock) {
		int level = s6->level;

		if (s6->on)
			ret = s6tnmr7_set_brightness(s6);
		sent = s6->level != level;
	}

	/* No picture starts during a change, let one pass before the next. */
	if (sent)
		msleep(20);

	return ret;
}

static const struct backlight_ops s6tnmr7_backlight_ops = {
	.update_status = s6tnmr7_backlight_update,
};

/* Wait for the panel to settle before reading its error status. */
static irqreturn_t s6tnmr7_error_thread(int irq, void *data)
{
	struct s6tnmr7 *s6 = data;
	struct mipi_dsi_multi_context ctx = { .dsi = s6->dsi };
	u8 state[3] = {};
	int ret;

	msleep(60);

	guard(mutex)(&s6->lock);

	if (!s6->on)
		return IRQ_HANDLED;

	if (!__ratelimit(&s6->error_limit)) {
		dev_err(&s6->dsi->dev, "too many errors, ignored until the next start\n");
		s6->error_irq_off = true;
		disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}

	ret = samsung_dsim_cmd_tx_begin(s6->dsi->host);
	if (!ret) {
		s6tnmr7_read(&ctx, REG_ERROR, state, sizeof(state));
		/* also without an answer */
		ret = mipi_dsi_dcs_set_display_on(s6->dsi);
		samsung_dsim_cmd_tx_end(s6->dsi->host);
	}
	if (!ret) {
		s6->level = -1;
		ret = s6tnmr7_set_brightness(s6);
	}

	dev_warn(&s6->dsi->dev, "error %*ph, switched on again: %d\n",
		 (int)sizeof(state), state, ret);

	return IRQ_HANDLED;
}

static int s6tnmr7_request_error_irq(struct s6tnmr7 *s6)
{
	struct device *dev = &s6->dsi->dev;
	struct gpio_desc *gpio;
	int irq;

	gpio = devm_gpiod_get_optional(dev, "err", GPIOD_IN);
	if (IS_ERR(gpio))
		return PTR_ERR(gpio);
	if (!gpio)
		return 0;

	irq = gpiod_to_irq(gpio);
	if (irq < 0)
		return irq;

	s6->error_irq = irq;
	ratelimit_state_init(&s6->error_limit, 60 * HZ, 5);
	ratelimit_set_flags(&s6->error_limit, RATELIMIT_MSG_ON_RELEASE);

	return devm_request_threaded_irq(dev, irq, NULL, s6tnmr7_error_thread,
					 IRQF_TRIGGER_HIGH | IRQF_ONESHOT |
					 IRQF_NO_AUTOEN, "s6tnmr7-err", s6);
}

static int s6tnmr7_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_LINEAR,
		.brightness = 135,
		.max_brightness = 255,
	};
	struct device *dev = &dsi->dev;
	struct s6tnmr7 *s6;
	int ret;

	s6 = devm_drm_panel_alloc(dev, struct s6tnmr7, panel, &s6tnmr7_funcs,
				  DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(s6))
		return PTR_ERR(s6);

	s6->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, s6);
	ret = devm_mutex_init(dev, &s6->lock);
	if (ret)
		return ret;

	s6->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(s6->vdd))
		return dev_err_probe(dev, PTR_ERR(s6->vdd), "no vdd\n");

	/* off: the bootloader has left the panel on, prepare() starts it */
	if (regulator_is_enabled(s6->vdd) > 0) {
		ret = regulator_enable(s6->vdd);
		if (ret)
			return dev_err_probe(dev, ret, "no vdd\n");
		regulator_disable(s6->vdd);
		usleep_range(5000, 10000);
	}
	s6->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(s6->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(s6->enable_gpio),
				     "no enable GPIO\n");
	s6->off_time = ktime_get_boottime();

	s6->ready_gpio = devm_gpiod_get(dev, "ready", GPIOD_IN);
	if (IS_ERR(s6->ready_gpio))
		return dev_err_probe(dev, PTR_ERR(s6->ready_gpio),
				     "no ready GPIO\n");

	s6->panel.backlight =
		devm_backlight_device_register(dev, "panel", dev, s6,
					       &s6tnmr7_backlight_ops, &props);
	if (IS_ERR(s6->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(s6->panel.backlight),
				     "no backlight\n");

	ret = s6tnmr7_request_error_irq(s6);
	if (ret)
		return dev_err_probe(dev, ret, "no error interrupt\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_NO_HFP |
			  MIPI_DSI_MODE_VIDEO_NO_HBP |
			  MIPI_DSI_MODE_NO_EOT_PACKET;

	/* prepare() talks to the panel */
	s6->panel.prepare_prev_first = true;
	drm_panel_add(&s6->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&s6->panel);

	return ret;
}

static void s6tnmr7_remove(struct mipi_dsi_device *dsi)
{
	struct s6tnmr7 *s6 = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&s6->panel);

	if (dsi->attached && s6->panel.enabled)
		drm_panel_disable(&s6->panel);

	if (s6->error_irq) {
		devm_free_irq(&dsi->dev, s6->error_irq, s6);
		s6->error_irq = 0;
	}

	if (s6->panel.prepared)
		drm_panel_unprepare(&s6->panel);
	if (dsi->attached)
		mipi_dsi_detach(dsi);
}

static const struct of_device_id s6tnmr7_of_match[] = {
	{ .compatible = "samsung,s6tnmr7" },
	{ }
};
MODULE_DEVICE_TABLE(of, s6tnmr7_of_match);

static struct mipi_dsi_driver s6tnmr7_driver = {
	.probe = s6tnmr7_probe,
	.remove = s6tnmr7_remove,
	.driver = {
		.name = "panel-samsung-s6tnmr7",
		.of_match_table = s6tnmr7_of_match,
	},
};
module_mipi_dsi_driver(s6tnmr7_driver);

MODULE_DESCRIPTION("Samsung S6TNMR7 AMOLED panel driver");
MODULE_LICENSE("GPL");
