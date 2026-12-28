// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K6B2 raw camera sensor driver.
 *
 * Register tables derived from the Intel atomisp s5k6b2yx driver:
 * Copyright (c) 2014 Intel Corporation. All Rights Reserved.
 * Copyright (C) 2026 eightscrow
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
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

#define S5K6B2_REG_MODEL_ID		0x0000
#define S5K6B2_MODEL_ID			0x6b20
#define S5K6B2_REG_REVISION		0x0002

#define S5K6B2_REG_MODE_SELECT		0x0100
#define S5K6B2_REG_ORIENTATION		0x0101
#define S5K6B2_REG_GROUP_HOLD		0x0104

#define S5K6B2_REG_COARSE_INTG		0x0202
#define S5K6B2_REG_ANALOGUE_GAIN	0x0204

#define S5K6B2_REG_TEST_PATTERN		0x0600
#define S5K6B2_REG_DPHY_LANE_EN		0x7339

#define S5K6B2_WIDTH			1936
#define S5K6B2_HEIGHT			1096
#define S5K6B2_FRAME_LENGTH		1126
#define S5K6B2_EXPOSURE_MIN		1
#define S5K6B2_EXPOSURE_MAX		(S5K6B2_FRAME_LENGTH - 6)
#define S5K6B2_EXPOSURE_DEF		0x0388
#define S5K6B2_GAIN_MIN			0x0020
#define S5K6B2_GAIN_MAX			0x0200
#define S5K6B2_GAIN_DEF			0x002a

#define S5K6B2_LINK_FREQ		372000000LL
#define S5K6B2_PIXEL_RATE		74400000LL

struct s5k6b2_reg {
	u16 addr;
	u8 val;
};

/*
 * 1936x1096 RAW10 at 30 fps from Intel s5k6b2yx_1936x1096_30fps,
 * with PLL recalculated for 24 MHz external clock:
 * 24 MHz / 4 * 124 = 744 MHz (372 MHz MIPI DDR link clock).
 */
static const struct s5k6b2_reg s5k6b2_1936x1096_regs[] = {
	{ 0x31d3, 0x01 },
	{ 0x3426, 0x3a },
	{ 0x340d, 0x30 },

	{ 0x3067, 0x25 },
	{ 0x307d, 0x08 },
	{ 0x307e, 0x08 },
	{ 0x307f, 0x08 },
	{ 0x3080, 0x04 },
	{ 0x3073, 0x73 },
	{ 0x3074, 0x45 },
	{ 0x3075, 0xd4 },
	{ 0x3085, 0xf0 },
	{ 0x3068, 0x55 },
	{ 0x3069, 0x00 },
	{ 0x3063, 0x08 },
	{ 0x3064, 0x00 },
	{ 0x3010, 0x04 },

	{ 0x3247, 0x11 },
	{ 0x3083, 0x00 },
	{ 0x3084, 0x10 },

	/* PLL: ext_clk = 24 MHz, pre_div = 4, multiplier = 124 -> 744 MHz */
	{ 0x0305, 0x04 },
	{ 0x0306, 0x00 },
	{ 0x0307, 0x7c },

	{ 0x3351, 0x02 },
	{ 0x3352, 0xdc },
	{ 0x3353, 0x00 },
	{ 0x3354, 0x00 },

	{ 0x0344, 0x00 },
	{ 0x0345, 0x00 },
	{ 0x0346, 0x00 },
	{ 0x0347, 0x00 },
	{ 0x0348, 0x07 },
	{ 0x0349, 0x8f },
	{ 0x034a, 0x04 },
	{ 0x034b, 0x47 },
	{ 0x034c, 0x07 },
	{ 0x034d, 0x90 },
	{ 0x034e, 0x04 },
	{ 0x034f, 0x48 },
	{ 0x0340, 0x04 },
	{ 0x0341, 0x66 },
	{ 0x0342, 0x08 },
	{ 0x0343, 0x9b },
};

static const s64 s5k6b2_link_freq_menu[] = {
	S5K6B2_LINK_FREQ,
};

static const char * const s5k6b2_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade to Gray Color Bars",
	"PN9",
};

static const u32 s5k6b2_bayer_codes[2][2] = {
	{ MEDIA_BUS_FMT_SGRBG10_1X10, MEDIA_BUS_FMT_SRGGB10_1X10 },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, MEDIA_BUS_FMT_SGBRG10_1X10 },
};

static const char * const s5k6b2_supply_names[] = {
	"vana",
	"vdig",
};

struct s5k6b2 {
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
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5k6b2_supply_names)];
	unsigned int num_lanes;

	struct mutex lock;
	struct v4l2_mbus_framefmt fmt;
	bool streaming;
};

static inline struct s5k6b2 *to_s5k6b2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k6b2, sd);
}

static int s5k6b2_read_reg(struct s5k6b2 *sensor, u16 reg, u8 len, u16 *val)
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
	msgs[1].len = len;
	msgs[1].buf = data_buf;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	*val = (len == 1) ? data_buf[0] : get_unaligned_be16(data_buf);
	return 0;
}

static int s5k6b2_write_reg8(struct s5k6b2 *sensor, u16 reg, u8 val)
{
	struct i2c_client *client = sensor->client;
	u8 buf[3];
	int ret;

	put_unaligned_be16(reg, buf);
	buf[2] = val;

	ret = i2c_master_send(client, buf, sizeof(buf));
	return ret == sizeof(buf) ? 0 : (ret < 0 ? ret : -EIO);
}

static int s5k6b2_write_reg16(struct s5k6b2 *sensor, u16 reg, u16 val)
{
	struct i2c_client *client = sensor->client;
	u8 buf[4];
	int ret;

	put_unaligned_be16(reg, buf);
	put_unaligned_be16(val, buf + 2);

	ret = i2c_master_send(client, buf, sizeof(buf));
	return ret == sizeof(buf) ? 0 : (ret < 0 ? ret : -EIO);
}

static int s5k6b2_write_regs(struct s5k6b2 *sensor,
			     const struct s5k6b2_reg *regs, size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = s5k6b2_write_reg8(sensor, regs[i].addr, regs[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

static u32 s5k6b2_get_mbus_code(struct s5k6b2 *sensor)
{
	int h = sensor->hflip ? sensor->hflip->val : 0;
	int v = sensor->vflip ? sensor->vflip->val : 0;

	return s5k6b2_bayer_codes[v ? 1 : 0][h ? 1 : 0];
}

static int s5k6b2_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k6b2 *sensor = to_s5k6b2(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(s5k6b2_supply_names),
				    sensor->supplies);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(s5k6b2_supply_names),
				       sensor->supplies);
		return ret;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(5000, 10000);

	return 0;
}

static int s5k6b2_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k6b2 *sensor = to_s5k6b2(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(s5k6b2_supply_names),
			       sensor->supplies);

	return 0;
}

static int s5k6b2_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k6b2 *sensor = container_of(ctrl->handler, struct s5k6b2,
					     ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_HFLIP || ctrl->id == V4L2_CID_VFLIP)
		sensor->fmt.code = s5k6b2_get_mbus_code(sensor);

	if (!pm_runtime_get_if_in_use(&sensor->client->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		s5k6b2_write_reg8(sensor, S5K6B2_REG_GROUP_HOLD, 1);
		ret = s5k6b2_write_reg16(sensor, S5K6B2_REG_COARSE_INTG,
					 ctrl->val);
		s5k6b2_write_reg8(sensor, S5K6B2_REG_GROUP_HOLD, 0);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		s5k6b2_write_reg8(sensor, S5K6B2_REG_GROUP_HOLD, 1);
		ret = s5k6b2_write_reg16(sensor, S5K6B2_REG_ANALOGUE_GAIN,
					 ctrl->val);
		s5k6b2_write_reg8(sensor, S5K6B2_REG_GROUP_HOLD, 0);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP: {
		u8 orient = (sensor->hflip->val ? BIT(0) : 0) |
			    (sensor->vflip->val ? BIT(1) : 0);

		s5k6b2_write_reg8(sensor, S5K6B2_REG_GROUP_HOLD, 1);
		ret = s5k6b2_write_reg8(sensor, S5K6B2_REG_ORIENTATION, orient);
		s5k6b2_write_reg8(sensor, S5K6B2_REG_GROUP_HOLD, 0);
		break;
	}
	case V4L2_CID_TEST_PATTERN:
		ret = s5k6b2_write_reg16(sensor, S5K6B2_REG_TEST_PATTERN,
					 ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(&sensor->client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k6b2_ctrl_ops = {
	.s_ctrl = s5k6b2_set_ctrl,
};

static int s5k6b2_s_power(struct v4l2_subdev *sd, int on)
{
	struct s5k6b2 *sensor = to_s5k6b2(sd);

	if (on)
		return pm_runtime_resume_and_get(&sensor->client->dev);

	return pm_runtime_put(&sensor->client->dev);
}

static int s5k6b2_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k6b2 *sensor = to_s5k6b2(sd);
	struct device *dev = &sensor->client->dev;
	u8 dphy_en;
	int ret = 0;

	mutex_lock(&sensor->lock);

	if (enable == sensor->streaming)
		goto unlock;

	if (enable) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			goto unlock;

		ret = s5k6b2_write_regs(sensor, s5k6b2_1936x1096_regs,
					ARRAY_SIZE(s5k6b2_1936x1096_regs));
		if (ret)
			goto err_pm;

		dphy_en = sensor->num_lanes == 2 ? 0x07 : 0x03;
		ret = s5k6b2_write_reg8(sensor, S5K6B2_REG_DPHY_LANE_EN,
					dphy_en);
		if (ret)
			goto err_pm;

		ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
		if (ret)
			goto err_pm;

		ret = s5k6b2_write_reg8(sensor, S5K6B2_REG_MODE_SELECT, 1);
		if (ret)
			goto err_pm;

		sensor->streaming = true;
	} else {
		ret = s5k6b2_write_reg8(sensor, S5K6B2_REG_MODE_SELECT, 0);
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

static int s5k6b2_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k6b2 *sensor = to_s5k6b2(sd);

	if (code->index > 0)
		return -EINVAL;

	mutex_lock(&sensor->lock);
	code->code = s5k6b2_get_mbus_code(sensor);
	mutex_unlock(&sensor->lock);
	return 0;
}

static int s5k6b2_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k6b2 *sensor = to_s5k6b2(sd);

	if (fse->index > 0)
		return -EINVAL;

	mutex_lock(&sensor->lock);
	if (fse->code != s5k6b2_get_mbus_code(sensor)) {
		mutex_unlock(&sensor->lock);
		return -EINVAL;
	}
	mutex_unlock(&sensor->lock);

	fse->min_width = S5K6B2_WIDTH;
	fse->max_width = S5K6B2_WIDTH;
	fse->min_height = S5K6B2_HEIGHT;
	fse->max_height = S5K6B2_HEIGHT;
	return 0;
}

static void s5k6b2_fill_format(struct s5k6b2 *sensor,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = S5K6B2_WIDTH;
	fmt->height = S5K6B2_HEIGHT;
	fmt->code = s5k6b2_get_mbus_code(sensor);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
}

static int s5k6b2_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5k6b2 *sensor = to_s5k6b2(sd);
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
		sensor->fmt.code = s5k6b2_get_mbus_code(sensor);
		fmt->format = sensor->fmt;
	}
	mutex_unlock(&sensor->lock);
	return 0;
}

static int s5k6b2_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *sd_state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5k6b2 *sensor = to_s5k6b2(sd);
	struct v4l2_mbus_framefmt *try_fmt;

	mutex_lock(&sensor->lock);
	s5k6b2_fill_format(sensor, &fmt->format);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		try_fmt = sd_state ? v4l2_subdev_state_get_format(sd_state, 0) : NULL;
		if (!try_fmt) {
			mutex_unlock(&sensor->lock);
			return -EINVAL;
		}
		*try_fmt = fmt->format;
	} else {
		sensor->fmt = fmt->format;
	}
	mutex_unlock(&sensor->lock);
	return 0;
}

static const struct v4l2_subdev_core_ops s5k6b2_core_ops = {
	.s_power = s5k6b2_s_power,
};

static const struct v4l2_subdev_video_ops s5k6b2_video_ops = {
	.s_stream = s5k6b2_s_stream,
};

static const struct v4l2_subdev_pad_ops s5k6b2_pad_ops = {
	.enum_mbus_code = s5k6b2_enum_mbus_code,
	.enum_frame_size = s5k6b2_enum_frame_size,
	.get_fmt = s5k6b2_get_fmt,
	.set_fmt = s5k6b2_set_fmt,
};

static const struct v4l2_subdev_ops s5k6b2_subdev_ops = {
	.core = &s5k6b2_core_ops,
	.video = &s5k6b2_video_ops,
	.pad = &s5k6b2_pad_ops,
};

static int s5k6b2_init_controls(struct s5k6b2 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 7);
	if (ret)
		return ret;

	hdl->lock = &sensor->lock;

	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5k6b2_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K6B2_EXPOSURE_MIN,
					     S5K6B2_EXPOSURE_MAX, 1,
					     S5K6B2_EXPOSURE_DEF);
	sensor->gain = v4l2_ctrl_new_std(hdl, &s5k6b2_ctrl_ops,
					 V4L2_CID_ANALOGUE_GAIN,
					 S5K6B2_GAIN_MIN, S5K6B2_GAIN_MAX, 1,
					 S5K6B2_GAIN_DEF);
	sensor->hflip = v4l2_ctrl_new_std(hdl, &s5k6b2_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(hdl, &s5k6b2_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	sensor->test_pattern =
		v4l2_ctrl_new_std_menu_items(hdl, &s5k6b2_ctrl_ops,
					     V4L2_CID_TEST_PATTERN,
					     ARRAY_SIZE(s5k6b2_test_pattern_menu) - 1,
					     0, 0, s5k6b2_test_pattern_menu);

	ctrl = v4l2_ctrl_new_int_menu(hdl, &s5k6b2_ctrl_ops,
				      V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(s5k6b2_link_freq_menu) - 1, 0,
				      s5k6b2_link_freq_menu);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ctrl = v4l2_ctrl_new_std(hdl, &s5k6b2_ctrl_ops, V4L2_CID_PIXEL_RATE,
				 S5K6B2_PIXEL_RATE, S5K6B2_PIXEL_RATE, 1,
				 S5K6B2_PIXEL_RATE);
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

static int s5k6b2_parse_dt(struct s5k6b2 *sensor)
{
	struct device *dev = &sensor->client->dev;
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	sensor->num_lanes = bus_cfg.bus.mipi_csi2.num_data_lanes;
	if (sensor->num_lanes < 1 || sensor->num_lanes > 2) {
		dev_err(dev, "unsupported data lane count: %u\n",
			sensor->num_lanes);
		return -EINVAL;
	}

	return 0;
}

static int s5k6b2_identify(struct s5k6b2 *sensor)
{
	u16 id = 0, rev = 0;
	int ret;

	ret = s5k6b2_read_reg(sensor, S5K6B2_REG_MODEL_ID, 2, &id);
	if (ret)
		return ret;

	if (id != S5K6B2_MODEL_ID) {
		dev_err(&sensor->client->dev,
			"unexpected chip id 0x%04x (expected 0x%04x)\n",
			id, S5K6B2_MODEL_ID);
		return -ENODEV;
	}

	s5k6b2_read_reg(sensor, S5K6B2_REG_REVISION, 1, &rev);
	dev_info(&sensor->client->dev,
		 "found S5K6B2 (id=0x%04x rev=0x%02x lanes=%u)\n",
		 id, rev, sensor->num_lanes);
	return 0;
}

static int s5k6b2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k6b2 *sensor;
	u32 clk_freq = 24000000;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->client = client;
	mutex_init(&sensor->lock);

	ret = s5k6b2_parse_dt(sensor);
	if (ret)
		return ret;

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

	for (i = 0; i < ARRAY_SIZE(s5k6b2_supply_names); i++)
		sensor->supplies[i].supply = s5k6b2_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5k6b2_supply_names),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k6b2_subdev_ops);
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = s5k6b2_init_controls(sensor);
	if (ret)
		return ret;

	s5k6b2_fill_format(sensor, &sensor->fmt);

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	ret = s5k6b2_power_on(dev);
	if (ret)
		goto err_entity;

	ret = s5k6b2_identify(sensor);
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
	s5k6b2_power_off(dev);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void s5k6b2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k6b2 *sensor = to_s5k6b2(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k6b2_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
}

static const struct dev_pm_ops s5k6b2_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k6b2_power_off, s5k6b2_power_on, NULL)
};

static const struct of_device_id s5k6b2_of_match[] = {
	{ .compatible = "samsung,s5k6b2" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k6b2_of_match);

static struct i2c_driver s5k6b2_i2c_driver = {
	.driver = {
		.name = "s5k6b2",
		.of_match_table = s5k6b2_of_match,
		.pm = &s5k6b2_pm_ops,
	},
	.probe = s5k6b2_probe,
	.remove = s5k6b2_remove,
};
module_i2c_driver(s5k6b2_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K6B2 camera sensor driver");
MODULE_LICENSE("GPL");
