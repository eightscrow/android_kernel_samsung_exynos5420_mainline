// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX134 raw camera sensor driver.
 *
 * Register tables derived from Linux v4.14
 * drivers/staging/media/atomisp/i2c/imx/imx134.h:
 * Copyright (c) 2010 Intel Corporation. All Rights Reserved.
 * Copyright (C) 2026 eightscrow
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX134_REG_CHIP_ID		0x0016
#define IMX134_CHIP_ID			0x0134

#define IMX134_REG_MODE_SELECT		0x0100
#define IMX134_REG_ORIENTATION		0x0101
#define IMX134_REG_GROUP_HOLD		0x0104

#define IMX134_REG_COARSE_INTG		0x0202
#define IMX134_REG_ANALOGUE_GAIN	0x0205

#define IMX134_REG_FRAME_LENGTH		0x0340
#define IMX134_REG_LINE_LENGTH		0x0342

#define IMX134_REG_TEST_PATTERN		0x0600

#define IMX134_LINE_LENGTH		3600
#define IMX134_FRAME_LENGTH		2518
#define IMX134_EXPOSURE_MIN		1
#define IMX134_EXPOSURE_MAX		(IMX134_FRAME_LENGTH - 4)
#define IMX134_EXPOSURE_DEF		0x09d2
#define IMX134_GAIN_MIN			0
#define IMX134_GAIN_MAX			240
#define IMX134_GAIN_DEF			0

#define IMX134_LINK_FREQ		340000000LL
#define IMX134_PIXEL_RATE		272000000LL

struct imx134_reg {
	u16 addr;
	u8 val;
};

struct imx134_mode {
	u32 width;
	u32 height;
	const struct imx134_reg *regs;
	size_t num_regs;
};

static const struct imx134_reg imx134_init_regs[] = {
	{ 0x0105, 0x01 },
	{ 0x0220, 0x01 },
	{ 0x3302, 0x11 },
	{ 0x3833, 0x20 },
	{ 0x3893, 0x00 },
	{ 0x3906, 0x08 },
	{ 0x3907, 0x01 },
	{ 0x391b, 0x01 },
	{ 0x3c09, 0x01 },
	{ 0x600a, 0x00 },

	{ 0x3008, 0xb0 },
	{ 0x320a, 0x01 },
	{ 0x320d, 0x10 },
	{ 0x3216, 0x2e },
	{ 0x322c, 0x02 },
	{ 0x3409, 0x0c },
	{ 0x340c, 0x2d },
	{ 0x3411, 0x39 },
	{ 0x3414, 0x1e },
	{ 0x3427, 0x04 },
	{ 0x3480, 0x1e },
	{ 0x3484, 0x1e },
	{ 0x3488, 0x1e },
	{ 0x348c, 0x1e },
	{ 0x3490, 0x1e },
	{ 0x3494, 0x1e },
	{ 0x3511, 0x8f },
	{ 0x3617, 0x2d },
};

/*
 * 4-lane 3280x2464 RAW10 at 30 fps from Linux v4.14 imx134.h,
 * with PLL recalculated for 24 MHz external clock:
 * 24 MHz / 15 * 425 = 680 MHz (matching 19.2 MHz / 12 * 425).
 */
static const struct imx134_reg imx134_3280x2464_regs[] = {
	{ 0x3a43, 0x01 },
	{ 0x011e, 0x18 },
	{ 0x011f, 0x00 },
	{ 0x0301, 0x05 },
	{ 0x0303, 0x01 },
	{ 0x0305, 0x0f },
	{ 0x0309, 0x05 },
	{ 0x030b, 0x01 },
	{ 0x030c, 0x01 },
	{ 0x030d, 0xa9 },
	{ 0x030e, 0x01 },
	{ 0x3a06, 0x11 },

	{ 0x0108, 0x03 },
	{ 0x0112, 0x0a },
	{ 0x0113, 0x0a },
	{ 0x0381, 0x01 },
	{ 0x0383, 0x01 },
	{ 0x0385, 0x01 },
	{ 0x0387, 0x01 },
	{ 0x0390, 0x00 },
	{ 0x0391, 0x11 },
	{ 0x0392, 0x00 },
	{ 0x0401, 0x00 },
	{ 0x0404, 0x00 },
	{ 0x0405, 0x10 },
	{ 0x4082, 0x01 },
	{ 0x4083, 0x01 },
	{ 0x7006, 0x04 },

	{ 0x0700, 0x00 },
	{ 0x3a63, 0x00 },
	{ 0x4100, 0xf8 },
	{ 0x4203, 0xff },
	{ 0x4344, 0x00 },
	{ 0x441c, 0x01 },

	{ 0x0344, 0x00 },
	{ 0x0345, 0x00 },
	{ 0x0346, 0x00 },
	{ 0x0347, 0x00 },
	{ 0x0348, 0x0c },
	{ 0x0349, 0xcf },
	{ 0x034a, 0x09 },
	{ 0x034b, 0x9f },
	{ 0x034c, 0x0c },
	{ 0x034d, 0xd0 },
	{ 0x034e, 0x09 },
	{ 0x034f, 0xa0 },
	{ 0x0350, 0x00 },
	{ 0x0351, 0x00 },
	{ 0x0352, 0x00 },
	{ 0x0353, 0x00 },
	{ 0x0354, 0x0c },
	{ 0x0355, 0xd0 },
	{ 0x0356, 0x09 },
	{ 0x0357, 0xa0 },
	{ 0x301d, 0x30 },
	{ 0x3310, 0x0c },
	{ 0x3311, 0xd0 },
	{ 0x3312, 0x09 },
	{ 0x3313, 0xa0 },
	{ 0x331c, 0x01 },
	{ 0x331d, 0xae },
	{ 0x4084, 0x00 },
	{ 0x4085, 0x00 },
	{ 0x4086, 0x00 },
	{ 0x4087, 0x00 },
	{ 0x4400, 0x00 },

	{ 0x0830, 0x77 },
	{ 0x0831, 0x2f },
	{ 0x0832, 0x4f },
	{ 0x0833, 0x37 },
	{ 0x0834, 0x2f },
	{ 0x0835, 0x37 },
	{ 0x0836, 0xaf },
	{ 0x0837, 0x37 },
	{ 0x0839, 0x1f },
	{ 0x083a, 0x17 },
	{ 0x083b, 0x02 },

	{ 0x0230, 0x00 },
	{ 0x0231, 0x00 },
	{ 0x0233, 0x00 },
	{ 0x0234, 0x00 },
	{ 0x0235, 0x40 },
	{ 0x0238, 0x00 },
	{ 0x0239, 0x04 },
	{ 0x023b, 0x00 },
	{ 0x023c, 0x01 },
	{ 0x33b0, 0x04 },
	{ 0x33b1, 0x00 },
	{ 0x33b3, 0x00 },
	{ 0x33b4, 0x01 },
	{ 0x3800, 0x00 },
};

/* 4-lane 1640x1232 (2x2 binning) RAW10 at 30 fps, 24 MHz external clock */
static const struct imx134_reg imx134_1640x1232_regs[] = {
	{ 0x3a43, 0x01 },
	{ 0x011e, 0x18 },
	{ 0x011f, 0x00 },
	{ 0x0301, 0x05 },
	{ 0x0303, 0x01 },
	{ 0x0305, 0x0f },
	{ 0x0309, 0x05 },
	{ 0x030b, 0x01 },
	{ 0x030c, 0x01 },
	{ 0x030d, 0xa9 },
	{ 0x030e, 0x01 },
	{ 0x3a06, 0x11 },

	{ 0x0108, 0x03 },
	{ 0x0112, 0x0a },
	{ 0x0113, 0x0a },
	{ 0x0381, 0x01 },
	{ 0x0383, 0x01 },
	{ 0x0385, 0x01 },
	{ 0x0387, 0x01 },
	{ 0x0390, 0x01 },
	{ 0x0391, 0x22 },
	{ 0x0392, 0x00 },
	{ 0x0401, 0x00 },
	{ 0x0404, 0x00 },
	{ 0x0405, 0x10 },
	{ 0x4082, 0x01 },
	{ 0x4083, 0x01 },
	{ 0x7006, 0x04 },

	{ 0x0700, 0x00 },
	{ 0x3a63, 0x00 },
	{ 0x4100, 0xf8 },
	{ 0x4203, 0xff },
	{ 0x4344, 0x00 },
	{ 0x441c, 0x01 },

	{ 0x0344, 0x00 },
	{ 0x0345, 0x00 },
	{ 0x0346, 0x00 },
	{ 0x0347, 0x00 },
	{ 0x0348, 0x0c },
	{ 0x0349, 0xcf },
	{ 0x034a, 0x09 },
	{ 0x034b, 0x9f },
	{ 0x034c, 0x06 },
	{ 0x034d, 0x68 },
	{ 0x034e, 0x04 },
	{ 0x034f, 0xd0 },
	{ 0x0350, 0x00 },
	{ 0x0351, 0x00 },
	{ 0x0352, 0x00 },
	{ 0x0353, 0x00 },
	{ 0x0354, 0x06 },
	{ 0x0355, 0x68 },
	{ 0x0356, 0x04 },
	{ 0x0357, 0xd0 },
	{ 0x301d, 0x30 },
	{ 0x3310, 0x06 },
	{ 0x3311, 0x68 },
	{ 0x3312, 0x04 },
	{ 0x3313, 0xd0 },
	{ 0x331c, 0x04 },
	{ 0x331d, 0x06 },
	{ 0x4084, 0x00 },
	{ 0x4085, 0x00 },
	{ 0x4086, 0x00 },
	{ 0x4087, 0x00 },
	{ 0x4400, 0x00 },

	{ 0x0830, 0x77 },
	{ 0x0831, 0x2f },
	{ 0x0832, 0x4f },
	{ 0x0833, 0x37 },
	{ 0x0834, 0x2f },
	{ 0x0835, 0x37 },
	{ 0x0836, 0xaf },
	{ 0x0837, 0x37 },
	{ 0x0839, 0x1f },
	{ 0x083a, 0x17 },
	{ 0x083b, 0x02 },

	{ 0x0230, 0x00 },
	{ 0x0231, 0x00 },
	{ 0x0233, 0x00 },
	{ 0x0234, 0x00 },
	{ 0x0235, 0x40 },
	{ 0x0238, 0x00 },
	{ 0x0239, 0x04 },
	{ 0x023b, 0x00 },
	{ 0x023c, 0x01 },
	{ 0x33b0, 0x04 },
	{ 0x33b1, 0x00 },
	{ 0x33b3, 0x00 },
	{ 0x33b4, 0x01 },
	{ 0x3800, 0x00 },
};

static const struct imx134_mode imx134_modes[] = {
	{
		.width = 3280,
		.height = 2464,
		.regs = imx134_3280x2464_regs,
		.num_regs = ARRAY_SIZE(imx134_3280x2464_regs),
	},
	{
		.width = 1640,
		.height = 1232,
		.regs = imx134_1640x1232_regs,
		.num_regs = ARRAY_SIZE(imx134_1640x1232_regs),
	},
};

static const s64 imx134_link_freq_menu[] = {
	IMX134_LINK_FREQ,
};

static const char * const imx134_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade to Gray Color Bars",
	"PN9",
};

static const u32 imx134_bayer_codes[4] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char * const imx134_supply_names[] = {
	"vana",
	"vdig",
	"vio",
};

struct imx134 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *test_pattern;

	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx134_supply_names)];

	struct mutex lock;
	const struct imx134_mode *cur_mode;
	struct v4l2_mbus_framefmt fmt;
	bool streaming;
};

static inline struct imx134 *to_imx134(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx134, sd);
}

static int imx134_read_reg16(struct imx134 *sensor, u16 reg, u16 *val)
{
	struct i2c_client *client = sensor->client;
	struct i2c_msg msgs[2];
	u8 reg_buf[2];
	u8 data_buf[2] = { 0 };
	int ret;

	put_unaligned_be16(reg, reg_buf);

	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = sizeof(reg_buf);
	msgs[0].buf = reg_buf;

	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = sizeof(data_buf);
	msgs[1].buf = data_buf;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	*val = get_unaligned_be16(data_buf);
	return 0;
}

static int imx134_write_reg8(struct imx134 *sensor, u16 reg, u8 val)
{
	struct i2c_client *client = sensor->client;
	u8 buf[3];
	int ret = -EIO;
	int attempt;

	put_unaligned_be16(reg, buf);
	buf[2] = val;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = i2c_master_send(client, buf, sizeof(buf));
		if (ret == sizeof(buf))
			return 0;
		usleep_range(1000, 2000);
	}

	ret = ret < 0 ? ret : -EIO;
	dev_err(&client->dev, "write8 reg 0x%04x=0x%02x failed: %d\n",
		reg, val, ret);
	return ret;
}

static int imx134_write_reg16(struct imx134 *sensor, u16 reg, u16 val)
{
	struct i2c_client *client = sensor->client;
	u8 buf[4];
	int ret = -EIO;
	int attempt;

	put_unaligned_be16(reg, buf);
	put_unaligned_be16(val, buf + 2);

	for (attempt = 0; attempt < 3; attempt++) {
		ret = i2c_master_send(client, buf, sizeof(buf));
		if (ret == sizeof(buf))
			return 0;
		usleep_range(1000, 2000);
	}

	ret = ret < 0 ? ret : -EIO;
	dev_err(&client->dev, "write16 reg 0x%04x=0x%04x failed: %d\n",
		reg, val, ret);
	return ret;
}

static int imx134_write_regs(struct imx134 *sensor,
			     const struct imx134_reg *regs, size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = imx134_write_reg8(sensor, regs[i].addr, regs[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

static u32 imx134_get_mbus_code(struct imx134 *sensor)
{
	unsigned int idx = ((sensor->vflip && sensor->vflip->val) ? BIT(1) : 0) |
			   ((sensor->hflip && sensor->hflip->val) ? BIT(0) : 0);

	return imx134_bayer_codes[idx];
}

static int imx134_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx134 *sensor = to_imx134(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(imx134_supply_names),
				    sensor->supplies);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(imx134_supply_names),
				       sensor->supplies);
		return ret;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(5000, 10000);

	return 0;
}

static int imx134_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx134 *sensor = to_imx134(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(imx134_supply_names),
			       sensor->supplies);

	return 0;
}

static int imx134_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx134 *sensor = container_of(ctrl->handler, struct imx134,
					     ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_HFLIP || ctrl->id == V4L2_CID_VFLIP)
		sensor->fmt.code = imx134_get_mbus_code(sensor);

	if (!pm_runtime_get_if_in_use(&sensor->client->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 1);
		ret = imx134_write_reg16(sensor, IMX134_REG_COARSE_INTG,
					 ctrl->val);
		imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 0);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 1);
		ret = imx134_write_reg8(sensor, IMX134_REG_ANALOGUE_GAIN,
					ctrl->val);
		imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 0);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP: {
		u8 orient = (sensor->hflip->val ? BIT(0) : 0) |
			    (sensor->vflip->val ? BIT(1) : 0);

		imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 1);
		ret = imx134_write_reg8(sensor, IMX134_REG_ORIENTATION, orient);
		imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 0);
		break;
	}
	case V4L2_CID_TEST_PATTERN:
		ret = imx134_write_reg16(sensor, IMX134_REG_TEST_PATTERN,
					 ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(&sensor->client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx134_ctrl_ops = {
	.s_ctrl = imx134_set_ctrl,
};

static int imx134_s_power(struct v4l2_subdev *sd, int on)
{
	struct imx134 *sensor = to_imx134(sd);

	if (on)
		return pm_runtime_resume_and_get(&sensor->client->dev);

	return pm_runtime_put(&sensor->client->dev);
}

static int imx134_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx134 *sensor = to_imx134(sd);
	struct device *dev = &sensor->client->dev;
	int ret = 0;

	mutex_lock(&sensor->lock);

	if (enable == sensor->streaming)
		goto unlock;

	if (enable) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			goto unlock;

		ret = imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 1);
		if (ret)
			goto err_pm;

		ret = imx134_write_regs(sensor, imx134_init_regs,
					ARRAY_SIZE(imx134_init_regs));
		if (ret)
			goto err_pm;

		ret = imx134_write_regs(sensor, sensor->cur_mode->regs,
					sensor->cur_mode->num_regs);
		if (ret)
			goto err_pm;

		ret = imx134_write_reg16(sensor, IMX134_REG_FRAME_LENGTH,
					 IMX134_FRAME_LENGTH);
		if (ret)
			goto err_pm;

		ret = imx134_write_reg16(sensor, IMX134_REG_LINE_LENGTH,
					 IMX134_LINE_LENGTH);
		if (ret)
			goto err_pm;

		ret = imx134_write_reg8(sensor, IMX134_REG_GROUP_HOLD, 0);
		if (ret)
			goto err_pm;

		ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
		if (ret)
			goto err_pm;

		ret = imx134_write_reg8(sensor, IMX134_REG_MODE_SELECT, 1);
		if (ret)
			goto err_pm;

		sensor->streaming = true;
	} else {
		ret = imx134_write_reg8(sensor, IMX134_REG_MODE_SELECT, 0);
		sensor->streaming = false;
		pm_runtime_put(dev);
	}

	mutex_unlock(&sensor->lock);
	return ret;

err_pm:
	pm_runtime_put(dev);
unlock:
	mutex_unlock(&sensor->lock);
	return ret;
}

static int imx134_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx134 *sensor = to_imx134(sd);

	if (code->index > 0)
		return -EINVAL;

	mutex_lock(&sensor->lock);
	code->code = imx134_get_mbus_code(sensor);
	mutex_unlock(&sensor->lock);
	return 0;
}

static int imx134_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx134 *sensor = to_imx134(sd);

	if (fse->index >= ARRAY_SIZE(imx134_modes))
		return -EINVAL;

	mutex_lock(&sensor->lock);
	if (fse->code != imx134_get_mbus_code(sensor)) {
		mutex_unlock(&sensor->lock);
		return -EINVAL;
	}
	mutex_unlock(&sensor->lock);

	fse->min_width = imx134_modes[fse->index].width;
	fse->max_width = imx134_modes[fse->index].width;
	fse->min_height = imx134_modes[fse->index].height;
	fse->max_height = imx134_modes[fse->index].height;
	return 0;
}

static void imx134_fill_format(struct imx134 *sensor,
			       const struct imx134_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = imx134_get_mbus_code(sensor);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
}

static int imx134_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	struct imx134 *sensor = to_imx134(sd);
	struct v4l2_mbus_framefmt *try_fmt;

	mutex_lock(&sensor->lock);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		try_fmt = sd_state ? v4l2_subdev_state_get_format(sd_state, 0) : NULL;
		if (!try_fmt) {
			mutex_unlock(&sensor->lock);
			return -EINVAL;
		}
		fmt->format = *try_fmt;
	} else {
		sensor->fmt.code = imx134_get_mbus_code(sensor);
		fmt->format = sensor->fmt;
	}
	mutex_unlock(&sensor->lock);
	return 0;
}

static int imx134_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	struct imx134 *sensor = to_imx134(sd);
	const struct imx134_mode *mode;
	struct v4l2_mbus_framefmt *try_fmt;

	mode = v4l2_find_nearest_size(imx134_modes, ARRAY_SIZE(imx134_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	mutex_lock(&sensor->lock);
	imx134_fill_format(sensor, mode, &fmt->format);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		try_fmt = sd_state ? v4l2_subdev_state_get_format(sd_state, 0) : NULL;
		if (!try_fmt) {
			mutex_unlock(&sensor->lock);
			return -EINVAL;
		}
		*try_fmt = fmt->format;
	} else {
		sensor->cur_mode = mode;
		sensor->fmt = fmt->format;
	}
	mutex_unlock(&sensor->lock);
	return 0;
}

static const struct v4l2_subdev_core_ops imx134_core_ops = {
	.s_power = imx134_s_power,
};

static const struct v4l2_subdev_video_ops imx134_video_ops = {
	.s_stream = imx134_s_stream,
};

static const struct v4l2_subdev_pad_ops imx134_pad_ops = {
	.enum_mbus_code = imx134_enum_mbus_code,
	.enum_frame_size = imx134_enum_frame_size,
	.get_fmt = imx134_get_fmt,
	.set_fmt = imx134_set_fmt,
};

static const struct v4l2_subdev_ops imx134_subdev_ops = {
	.core = &imx134_core_ops,
	.video = &imx134_video_ops,
	.pad = &imx134_pad_ops,
};

static int imx134_init_controls(struct imx134 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 7);
	if (ret)
		return ret;

	hdl->lock = &sensor->lock;

	sensor->exposure = v4l2_ctrl_new_std(hdl, &imx134_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX134_EXPOSURE_MIN,
					     IMX134_EXPOSURE_MAX, 1,
					     IMX134_EXPOSURE_DEF);
	sensor->gain = v4l2_ctrl_new_std(hdl, &imx134_ctrl_ops,
					 V4L2_CID_ANALOGUE_GAIN,
					 IMX134_GAIN_MIN, IMX134_GAIN_MAX, 1,
					 IMX134_GAIN_DEF);
	sensor->hflip = v4l2_ctrl_new_std(hdl, &imx134_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(hdl, &imx134_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	sensor->test_pattern =
		v4l2_ctrl_new_std_menu_items(hdl, &imx134_ctrl_ops,
					     V4L2_CID_TEST_PATTERN,
					     ARRAY_SIZE(imx134_test_pattern_menu) - 1,
					     0, 0, imx134_test_pattern_menu);

	ctrl = v4l2_ctrl_new_int_menu(hdl, &imx134_ctrl_ops,
				      V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(imx134_link_freq_menu) - 1, 0,
				      imx134_link_freq_menu);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ctrl = v4l2_ctrl_new_std(hdl, &imx134_ctrl_ops, V4L2_CID_PIXEL_RATE,
				 IMX134_PIXEL_RATE, IMX134_PIXEL_RATE, 1,
				 IMX134_PIXEL_RATE);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;
	return 0;
}

static int imx134_identify(struct imx134 *sensor)
{
	u16 id = 0;
	int ret;

	ret = imx134_read_reg16(sensor, IMX134_REG_CHIP_ID, &id);
	if (ret) {
		dev_err(&sensor->client->dev, "failed to read chip id: %d\n",
			ret);
		return ret;
	}

	if (id != IMX134_CHIP_ID) {
		dev_err(&sensor->client->dev,
			"unexpected chip id 0x%04x (expected 0x%04x)\n",
			id, IMX134_CHIP_ID);
		return -ENODEV;
	}

	dev_info(&sensor->client->dev, "found IMX134 (id=0x%04x)\n", id);
	return 0;
}

static int imx134_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx134 *sensor;
	u32 clk_freq = 24000000;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->client = client;
	sensor->cur_mode = &imx134_modes[0];
	mutex_init(&sensor->lock);

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get xclk\n");

	of_property_read_u32(dev->of_node, "clock-frequency", &clk_freq);
	ret = clk_set_rate(sensor->xclk, clk_freq);
	if (ret)
		return ret;

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	for (i = 0; i < ARRAY_SIZE(imx134_supply_names); i++)
		sensor->supplies[i].supply = imx134_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx134_supply_names),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx134_subdev_ops);
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = imx134_init_controls(sensor);
	if (ret)
		return ret;

	imx134_fill_format(sensor, sensor->cur_mode, &sensor->fmt);

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	ret = imx134_power_on(dev);
	if (ret)
		goto err_entity;

	ret = imx134_identify(sensor);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev(&sensor->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
err_power:
	imx134_power_off(dev);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void imx134_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx134 *sensor = to_imx134(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx134_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
}

static const struct dev_pm_ops imx134_pm_ops = {
	SET_RUNTIME_PM_OPS(imx134_power_off, imx134_power_on, NULL)
};

static const struct of_device_id imx134_of_match[] = {
	{ .compatible = "sony,imx134" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx134_of_match);

static struct i2c_driver imx134_i2c_driver = {
	.driver = {
		.name = "imx134",
		.of_match_table = imx134_of_match,
		.pm = &imx134_pm_ops,
	},
	.probe = imx134_probe,
	.remove = imx134_remove,
};
module_i2c_driver(imx134_i2c_driver);

MODULE_DESCRIPTION("Sony IMX134 camera sensor driver");
MODULE_LICENSE("GPL");
