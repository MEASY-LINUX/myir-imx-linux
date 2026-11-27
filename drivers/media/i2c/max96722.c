// SPDX-License-Identifier: GPL-2.0
/*
 * MAX96722 GMSL2 to CSI-2 bridge for ALI360-YH camera modules.
 *
 * Register sequences derived from the MYB-YR1126B driver.
 * Copyright (C) 2023 Rockchip Electronics Co., Ltd.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define MAX96722_LINKS			4
#define MAX96722_SRC_PAD		MAX96722_LINKS
#define MAX96722_LINK_MASK		GENMASK(3, 0)
#define MAX96722_GMSL2_TYPE_MASK		GENMASK(7, 4)
#define MAX96722_REMOTE_I2C		0x0003
#define MAX96722_LINK_ENABLE		0x0006
#define MAX96722_DEVICE_ID		0x000d
#define MAX96722_DEVICE_ID_VALUE		0xa1
#define MAX96722_LINK_RESET		0x0018
#define MAX96722_PIPE_ENABLE		0x00f4
#define MAX96722_DPLL_LOCK		0x0400
#define MAX96722_CSI_OUTPUT		0x040b
#define MAX96722_CSI_OUTPUT_EN		BIT(1)
#define MAX96722_CSI_PHY_MODE		0x08a0
#define MAX96722_CSI_PHY_2X4		BIT(2)
#define MAX96722_CSI_PHYS		4
#define MAX96722_CLOCK_RATE		25000000
#define MAX96722_LINK_FREQ		1000000000ULL
#define MAX96722_FPS			30

struct max96722 {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *serializer;
	struct regulator_bulk_data supplies[3];
	struct clk *xvclk;
	struct gpio_desc *reset;
	struct v4l2_mbus_config_mipi_csi2 csi2;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct media_pad pads[MAX96722_LINKS + 1];
	u32 fsync_hz;
	u8 links;
	u8 enabled_streams;
};

static const struct regmap_config max96722_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x1f17,
};

static const struct regmap_config max96722_serializer_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x0570,
};

static const struct v4l2_mbus_framefmt max96722_format = {
	.width = 1920,
	.height = 1536,
	.code = MEDIA_BUS_FMT_UYVY8_1X16,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_SRGB,
};

static const struct reg_sequence max96722_serializer_linkup[] = {
	{ 0x02d6, 0x80, 255000 },
	{ 0x02c7, 0x80 },
	{ 0x02c1, 0x80 },
	{ 0x02ca, 0x90 },
	{ 0x02be, 0x80, 15000 },
};

static const struct reg_sequence max96722_serializer_video[] = {
	{ 0x0383, 0x00 },
	{ 0x0318, 0x5e },
	{ 0x0570, 0x0c },
	{ 0x02c7, 0x90 },
};

/* Forward the frame trigger to the module through serializer GPIO0. */
static const struct reg_sequence max96722_serializer_fsync[] = {
	{ 0x02be, 0x84 },
	{ 0x02bf, 0x20 },
	{ 0x02c0, 0x00 },
};

static const struct reg_sequence max96722_video_setup[] = {
	/* The ALI360-YH reference uses 2x4 mode with both PHY pairs enabled. */
	{ MAX96722_CSI_PHY_MODE, MAX96722_CSI_PHY_2X4 },
	{ 0x08a3, 0xe4 },
	{ 0x08a4, 0xe4 },
	{ 0x00f0, 0x62 },
	{ 0x00f1, 0xea },
	{ 0x08a9, 0xc8 },
	{ 0x08aa, 0xe0 },
	{ 0x08a2, 0xf4 },
};

static inline struct max96722 *to_max96722(struct v4l2_subdev *sd)
{
	return container_of(sd, struct max96722, sd);
}

static int max96722_wait_for_links(struct max96722 *priv, unsigned int links)
{
	static const unsigned int lock_regs[] = { 0x001a, 0x000a, 0x000b, 0x000c };
	unsigned int attempt, link, status;
	unsigned int pending = links;
	int ret;

	for (attempt = 0; attempt < 25; attempt++) {
		for (link = 0; link < MAX96722_LINKS; link++) {
			if (!(pending & BIT(link)))
				continue;

			ret = regmap_read(priv->regmap, lock_regs[link], &status);
			if (ret)
				return ret;

			if (status & BIT(3))
				pending &= ~BIT(link);
		}

		if (!pending)
			return 0;

		fsleep(10000);
	}

	dev_err(priv->dev, "GMSL links %#x did not lock\n", pending);
	return -ETIMEDOUT;
}

static int max96722_configure_serializers(struct max96722 *priv, u8 links)
{
	unsigned int link;
	int ret = 0;
	int close_ret;

	for (link = 0; link < MAX96722_LINKS; link++) {
		if (!(links & BIT(link)))
			continue;

		/* Each remote serializer uses the same address. */
		ret = regmap_write(priv->regmap, MAX96722_REMOTE_I2C,
				   0xff & ~BIT(2 * link));
		if (ret)
			break;

		ret = regmap_multi_reg_write(priv->serializer,
					     max96722_serializer_linkup,
					     ARRAY_SIZE(max96722_serializer_linkup));
		if (ret)
			break;

		ret = regmap_multi_reg_write(priv->serializer,
					     max96722_serializer_video,
					     ARRAY_SIZE(max96722_serializer_video));
		if (ret)
			break;

		if (priv->fsync_hz)
			ret = regmap_multi_reg_write(priv->serializer,
						     max96722_serializer_fsync,
						     ARRAY_SIZE(max96722_serializer_fsync));
		if (ret)
			break;
	}

	close_ret = regmap_write(priv->regmap, MAX96722_REMOTE_I2C, 0xff);
	return ret ?: close_ret;
}

static int max96722_configure_pipes(struct max96722 *priv)
{
	unsigned int pipe;
	int ret;

	for (pipe = 0; pipe < MAX96722_LINKS; pipe++) {
		unsigned int base = 0x0900 + 0x40 * pipe;
		unsigned int vc = pipe << 6;
		const struct reg_sequence map[] = {
			/* Map YUV422, frame start and frame end from VC0. */
			{ base + 0x0b, 0x07 },
			{ base + 0x2d, 0x15 },
			{ base + 0x0d, MIPI_CSI2_DT_YUV422_8B },
			{ base + 0x0e, vc | MIPI_CSI2_DT_YUV422_8B },
			{ base + 0x0f, MIPI_CSI2_DT_FS },
			{ base + 0x10, vc | MIPI_CSI2_DT_FS },
			{ base + 0x11, MIPI_CSI2_DT_FE },
			{ base + 0x12, vc | MIPI_CSI2_DT_FE },
		};

		ret = regmap_multi_reg_write(priv->regmap, map, ARRAY_SIZE(map));
		if (ret)
			return ret;
	}

	return 0;
}

static int max96722_configure_dphy(struct max96722 *priv)
{
	unsigned int phy, status;
	int ret;

	for (phy = 0; phy < MAX96722_CSI_PHYS; phy++) {
		unsigned int dpll = 0x1c00 + 0x100 * phy;
		unsigned int rate = 0x0415 + 3 * phy;
		const struct reg_sequence setup[] = {
			{ dpll, 0xf4 },
			/* Frequency override in 100 Mb/s steps. */
			{ rate, BIT(5) | (MAX96722_LINK_FREQ * 2 / 100000000) },
			{ dpll, 0xf5 },
		};

		ret = regmap_multi_reg_write(priv->regmap, setup, ARRAY_SIZE(setup));
		if (ret)
			return ret;
	}

	ret = regmap_read_poll_timeout(priv->regmap, MAX96722_DPLL_LOCK,
					       status, status & GENMASK(7, 4), 1000, 10000);
	if (ret)
		return dev_err_probe(priv->dev, ret, "CSI-2 DPLL did not lock\n");

	for (phy = 0; phy < 2; phy++) {
		ret = regmap_write(priv->regmap, 0x0903 + 0x40 * phy, 0x80);
		if (ret)
			return ret;
	}

	return 0;
}

static int max96722_configure_fsync(struct max96722 *priv)
{
	u32 period = DIV_ROUND_UP(MAX96722_CLOCK_RATE, priv->fsync_hz) - 1;
	const struct reg_sequence fsync[] = {
		{ 0x0300, 0x83 },
		{ 0x0301, 0x00 },
		{ 0x0337, 0x20 },
		{ 0x036d, 0x20 },
		{ 0x03a4, 0x20 },
		{ 0x04a2, 0x00 },
		{ 0x04aa, 0x00 },
		{ 0x04ab, 0x00 },
		{ 0x04a7, (period >> 16) & 0xff },
		{ 0x04a6, (period >> 8) & 0xff },
		{ 0x04a5, period & 0xff },
		{ 0x04af, 0xcf },
		{ 0x04b1, 0x00 },
		{ 0x04a0, 0x04 },
	};

	return regmap_multi_reg_write(priv->regmap, fsync, ARRAY_SIZE(fsync));
}

static int max96722_start(struct max96722 *priv, u8 streams)
{
	const struct reg_sequence setup[] = {
		{ MAX96722_CSI_OUTPUT, 0x00 },
		{ MAX96722_REMOTE_I2C, 0xff },
		{ MAX96722_LINK_ENABLE, MAX96722_GMSL2_TYPE_MASK },
		/* All links use 3 Gb/s forward and 187.5 Mb/s reverse. */
		{ 0x0010, 0x11 },
		{ 0x0011, 0x11 },
		{ MAX96722_LINK_RESET, streams },
		{ MAX96722_LINK_ENABLE, MAX96722_GMSL2_TYPE_MASK | streams },
		{ 0x08a2, 0x04 },
	};
	int ret;

	ret = regmap_multi_reg_write(priv->regmap, setup, ARRAY_SIZE(setup));
	if (ret)
		return ret;

	msleep(50);
	ret = max96722_wait_for_links(priv, streams);
	if (ret)
		return ret;

	ret = max96722_configure_serializers(priv, streams);
	if (ret)
		return ret;

	ret = max96722_configure_pipes(priv);
	if (ret)
		return ret;

	ret = regmap_write(priv->regmap, MAX96722_LINK_RESET, streams);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(priv->regmap, max96722_video_setup,
				     ARRAY_SIZE(max96722_video_setup));
	if (ret)
		return ret;

	msleep(95);
	ret = max96722_wait_for_links(priv, streams);
	if (ret)
		return ret;

	ret = max96722_configure_dphy(priv);
	if (ret)
		return ret;

	if (priv->fsync_hz) {
		ret = max96722_configure_fsync(priv);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(priv->regmap, MAX96722_PIPE_ENABLE,
				 MAX96722_LINK_MASK, streams);
	if (ret)
		return ret;

	return regmap_update_bits(priv->regmap, MAX96722_CSI_OUTPUT,
				  MAX96722_CSI_OUTPUT_EN, MAX96722_CSI_OUTPUT_EN);
}

static int max96722_enable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct max96722 *priv = to_max96722(sd);
	int ret;

	if (pad != MAX96722_SRC_PAD || (streams_mask & ~((u64)priv->links)))
		return -EINVAL;

	if (priv->enabled_streams) {
		ret = regmap_set_bits(priv->regmap, MAX96722_LINK_ENABLE, streams_mask);
		if (ret)
			return ret;

		ret = max96722_wait_for_links(priv, streams_mask);
		if (!ret)
			ret = max96722_configure_serializers(priv, streams_mask);
		if (!ret)
			ret = regmap_set_bits(priv->regmap, MAX96722_PIPE_ENABLE, streams_mask);
		if (ret)
			regmap_clear_bits(priv->regmap, MAX96722_LINK_ENABLE, streams_mask);
	} else {
		ret = max96722_start(priv, streams_mask);
	}

	if (!ret)
		priv->enabled_streams |= streams_mask;

	return ret;
}

static int max96722_disable_streams(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state, u32 pad,
				    u64 streams_mask)
{
	struct max96722 *priv = to_max96722(sd);
	u8 remaining = priv->enabled_streams & ~streams_mask;
	int ret;

	if (pad != MAX96722_SRC_PAD)
		return -EINVAL;

	if (remaining) {
		ret = regmap_clear_bits(priv->regmap, MAX96722_PIPE_ENABLE, streams_mask);
		if (ret)
			return ret;

		ret = regmap_clear_bits(priv->regmap, MAX96722_LINK_ENABLE, streams_mask);
		if (ret)
			regmap_set_bits(priv->regmap, MAX96722_PIPE_ENABLE, streams_mask);
	} else {
		ret = regmap_update_bits(priv->regmap, MAX96722_CSI_OUTPUT,
					 MAX96722_CSI_OUTPUT_EN, 0);
	}
	if (ret)
		return ret;

	priv->enabled_streams = remaining;

	return 0;
}

static int max96722_set_routing(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				enum v4l2_subdev_format_whence which,
				struct v4l2_subdev_krouting *routing)
{
	struct max96722 *priv = to_max96722(sd);
	unsigned int i, seen = 0;

	if (which == V4L2_SUBDEV_FORMAT_ACTIVE && priv->enabled_streams)
		return -EBUSY;

	for (i = 0; i < routing->num_routes; i++) {
		const struct v4l2_subdev_route *route = &routing->routes[i];

		if (route->sink_pad >= MAX96722_LINKS ||
		    !(priv->links & BIT(route->sink_pad)) ||
		    (seen & BIT(route->sink_pad)) || route->sink_stream ||
		    route->source_pad != MAX96722_SRC_PAD ||
		    route->source_stream != route->sink_pad ||
		    (route->flags & ~V4L2_SUBDEV_ROUTE_FL_ACTIVE))
			return -EINVAL;

		seen |= BIT(route->sink_pad);
	}

	return v4l2_subdev_set_routing_with_fmt(sd, state, routing, &max96722_format);
}

static int max96722_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct max96722 *priv = to_max96722(sd);
	struct v4l2_subdev_route routes[MAX96722_LINKS] = {};
	struct v4l2_subdev_krouting routing = { .routes = routes };
	unsigned int link;

	for (link = 0; link < MAX96722_LINKS; link++) {
		struct v4l2_subdev_route *route = &routes[routing.num_routes];

		if (!(priv->links & BIT(link)))
			continue;

		route->sink_pad = link;
		route->source_pad = MAX96722_SRC_PAD;
		route->source_stream = link;
		route->flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE;
		routing.num_routes++;
	}

	return v4l2_subdev_set_routing_with_fmt(sd, state, &routing, &max96722_format);
}

static int max96722_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				   struct v4l2_mbus_frame_desc *fd)
{
	struct v4l2_subdev_state *state;
	struct v4l2_subdev_route *route;

	if (pad != MAX96722_SRC_PAD)
		return -EINVAL;

	memset(fd, 0, sizeof(*fd));
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	for_each_active_route(&state->routing, route) {
		struct v4l2_mbus_frame_desc_entry *entry = &fd->entry[fd->num_entries++];

		entry->stream = route->source_stream;
		entry->pixelcode = max96722_format.code;
		entry->bus.csi2.vc = route->sink_pad;
		entry->bus.csi2.dt = MIPI_CSI2_DT_YUV422_8B;
	}
	v4l2_subdev_unlock_state(state);

	return 0;
}

static int max96722_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				    struct v4l2_mbus_config *config)
{
	struct max96722 *priv = to_max96722(sd);

	if (pad != MAX96722_SRC_PAD)
		return -EINVAL;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->bus.mipi_csi2 = priv->csi2;
	config->link_freq = MAX96722_LINK_FREQ;

	return 0;
}

static int max96722_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index || !v4l2_subdev_state_get_format(state, code->pad, code->stream))
		return -EINVAL;

	code->code = max96722_format.code;
	return 0;
}

static int max96722_get_frame_interval(struct v4l2_subdev *sd,
				       struct v4l2_subdev_state *state,
				       struct v4l2_subdev_frame_interval *fi)
{
	struct max96722 *priv = to_max96722(sd);

	if (!v4l2_subdev_state_get_format(state, fi->pad, fi->stream))
		return -EINVAL;

	fi->interval.numerator = 1;
	fi->interval.denominator = priv->fsync_hz ?: MAX96722_FPS;

	return 0;
}

static const struct v4l2_subdev_pad_ops max96722_pad_ops = {
	.enum_mbus_code = max96722_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = v4l2_subdev_get_fmt,
	.get_frame_interval = max96722_get_frame_interval,
	.get_mbus_config = max96722_get_mbus_config,
	.get_frame_desc = max96722_get_frame_desc,
	.set_routing = max96722_set_routing,
	.enable_streams = max96722_enable_streams,
	.disable_streams = max96722_disable_streams,
};

static const struct v4l2_subdev_ops max96722_subdev_ops = {
	.pad = &max96722_pad_ops,
};

static const struct v4l2_subdev_internal_ops max96722_internal_ops = {
	.init_state = max96722_init_state,
};

static const struct media_entity_operations max96722_entity_ops = {
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
	.link_validate = v4l2_subdev_link_validate,
	.has_pad_interdep = v4l2_subdev_has_pad_interdep,
};

static int max96722_runtime_resume(struct device *dev)
{
	struct max96722 *priv = to_max96722(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(priv->supplies), priv->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Could not enable supplies\n");

	ret = clk_prepare_enable(priv->xvclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(priv->supplies), priv->supplies);
		return ret;
	}

	fsleep(1000);
	gpiod_set_value_cansleep(priv->reset, 0);
	/* Wait for the oscillator and I2C interface to start after PWDNB. */
	msleep(50);

	/* Enable manual regulation with the external 1.2 V core rail. */
	ret = regmap_set_bits(priv->regmap, 0x0017, BIT(2));
	if (!ret)
		ret = regmap_set_bits(priv->regmap, 0x0019, BIT(4));
	if (ret) {
		dev_err_probe(dev, ret, "Could not configure core regulator\n");
		gpiod_set_value_cansleep(priv->reset, 1);
		clk_disable_unprepare(priv->xvclk);
		regulator_bulk_disable(ARRAY_SIZE(priv->supplies), priv->supplies);
	}

	return ret;
}

static int max96722_runtime_suspend(struct device *dev)
{
	struct max96722 *priv = to_max96722(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(priv->reset, 1);
	clk_disable_unprepare(priv->xvclk);
	regulator_bulk_disable(ARRAY_SIZE(priv->supplies), priv->supplies);
	return 0;
}

static int max96722_parse_dt(struct max96722 *priv, u32 *ser_addr)
{
	struct device *dev = priv->dev;
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *endpoint;
	u32 mask = 0xff;
	unsigned int lane;
	int ret;

	device_property_read_u32(dev, "link-mask", &mask);
	priv->links = mask & MAX96722_LINK_MASK;
	if (mask > 0xff || !priv->links || ((mask >> 4) & priv->links) != priv->links)
		return dev_err_probe(dev, -EINVAL, "Expected enabled GMSL2 links\n");

	*ser_addr = 0x40;
	device_property_read_u32(dev, "ser-i2c-addr", ser_addr);
	if (*ser_addr < 0x08 || *ser_addr > 0x77)
		return dev_err_probe(dev, -EINVAL, "Invalid serializer address\n");

	device_property_read_u32(dev, "frame-sync-period", &priv->fsync_hz);
	if (priv->fsync_hz && (priv->fsync_hz < 2 || priv->fsync_hz > MAX96722_FPS))
		return dev_err_probe(dev, -EINVAL, "Invalid frame-sync frequency\n");

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), MAX96722_SRC_PAD,
						  0, 0);
	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "Missing CSI-2 output endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(endpoint, &bus);
	fwnode_handle_put(endpoint);
	if (ret)
		return ret;

	priv->csi2 = bus.bus.mipi_csi2;
	if (priv->csi2.num_data_lanes != 4 || priv->csi2.clock_lane ||
	    (priv->csi2.flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK))
		return dev_err_probe(dev, -EINVAL, "Expected four CSI-2 data lanes with continuous clock\n");

	for (lane = 0; lane < 4; lane++)
		if (priv->csi2.data_lanes[lane] != lane + 1)
			return dev_err_probe(dev, -EINVAL, "Unsupported CSI-2 lane order\n");

	for (lane = 0; lane <= 4; lane++)
		if (priv->csi2.lane_polarities[lane])
			return dev_err_probe(dev, -EINVAL, "Unsupported CSI-2 lane polarity\n");

	return 0;
}

static int max96722_probe(struct i2c_client *client)
{
	static const s64 link_freq[] = { MAX96722_LINK_FREQ };
	struct device *dev = &client->dev;
	struct i2c_client *serializer;
	struct v4l2_ctrl *ctrl;
	struct max96722 *priv;
	unsigned int id, i;
	u32 ser_addr;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	ret = max96722_parse_dt(priv, &ser_addr);
	if (ret)
		return ret;

	priv->regmap = devm_regmap_init_i2c(client, &max96722_regmap_config);
	if (IS_ERR(priv->regmap))
		return PTR_ERR(priv->regmap);

	serializer = devm_i2c_new_dummy_device(dev, client->adapter, ser_addr);
	if (IS_ERR(serializer))
		return dev_err_probe(dev, PTR_ERR(serializer), "Could not reserve serializer address\n");
	priv->serializer = devm_regmap_init_i2c(serializer, &max96722_serializer_regmap_config);
	if (IS_ERR(priv->serializer))
		return PTR_ERR(priv->serializer);

	priv->supplies[0].supply = "avdd";
	priv->supplies[1].supply = "dovdd";
	priv->supplies[2].supply = "dvdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(priv->supplies), priv->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Could not get power supplies\n");

	priv->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(priv->xvclk))
		return dev_err_probe(dev, PTR_ERR(priv->xvclk), "Could not get reference clock\n");
	if (clk_get_rate(priv->xvclk) != MAX96722_CLOCK_RATE)
		return dev_err_probe(dev, -EINVAL, "Expected a 25 MHz reference clock\n");

	priv->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(priv->reset))
		return dev_err_probe(dev, PTR_ERR(priv->reset), "Could not get reset GPIO\n");

	v4l2_i2c_subdev_init(&priv->sd, client, &max96722_subdev_ops);
	priv->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_STREAMS;
	priv->sd.internal_ops = &max96722_internal_ops;
	priv->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	priv->sd.entity.ops = &max96722_entity_ops;

	ret = v4l2_ctrl_handler_init(&priv->ctrls, 1);
	if (ret)
		return ret;
	ctrl = v4l2_ctrl_new_int_menu(&priv->ctrls, NULL, V4L2_CID_LINK_FREQ,
				     ARRAY_SIZE(link_freq) - 1, 0, link_freq);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ret = priv->ctrls.error;
	if (ret)
		goto free_ctrls;
	priv->sd.ctrl_handler = &priv->ctrls;

	for (i = 0; i < MAX96722_LINKS; i++)
		priv->pads[i].flags = MEDIA_PAD_FL_SINK;
	priv->pads[MAX96722_SRC_PAD].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&priv->sd.entity, ARRAY_SIZE(priv->pads), priv->pads);
	if (ret)
		goto free_ctrls;

	ret = v4l2_subdev_init_finalize(&priv->sd);
	if (ret) {
		dev_err_probe(dev, ret, "Could not initialize subdevice state\n");
		goto cleanup_entity;
	}

	ret = pm_runtime_set_suspended(dev);
	if (ret) {
		dev_err_probe(dev, ret, "Could not initialize runtime PM\n");
		goto cleanup_state;
	}
	pm_runtime_enable(dev);
	/*
	 * The CSI receiver starts its PHY before asking the bridge to stream.
	 * Keep PWDNB released so the receiver sees the clock lane at idle
	 * before stream-on. The CSI output is still gated at stream-off.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err_probe(dev, ret, "Could not power up deserializer\n");
		goto disable_pm;
	}

	ret = regmap_read(priv->regmap, MAX96722_DEVICE_ID, &id);
	if (ret)
		dev_err_probe(dev, ret, "Could not read device ID\n");
	if (!ret && id != MAX96722_DEVICE_ID_VALUE)
		ret = dev_err_probe(dev, -ENODEV, "Unexpected device ID %#x\n", id);
	if (ret)
		goto power_off;

	ret = regmap_clear_bits(priv->regmap, MAX96722_CSI_OUTPUT,
				MAX96722_CSI_OUTPUT_EN);
	if (ret)
		goto power_off;

	ret = v4l2_async_register_subdev(&priv->sd);
	if (ret) {
		dev_err_probe(dev, ret, "Could not register CSI-2 subdevice\n");
		goto power_off;
	}

	return 0;

power_off:
	pm_runtime_put_sync(dev);
disable_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
cleanup_state:
	v4l2_subdev_cleanup(&priv->sd);
cleanup_entity:
	media_entity_cleanup(&priv->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&priv->ctrls);
	return ret;
}

static void max96722_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct max96722 *priv = to_max96722(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		max96722_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&priv->ctrls);
}

static DEFINE_RUNTIME_DEV_PM_OPS(max96722_pm_ops, max96722_runtime_suspend,
				 max96722_runtime_resume, NULL);

static const struct of_device_id max96722_of_match[] = {
	{ .compatible = "maxim,max96722" },
	{}
};
MODULE_DEVICE_TABLE(of, max96722_of_match);

static struct i2c_driver max96722_i2c_driver = {
	.driver = {
		.name = "max96722",
		.of_match_table = max96722_of_match,
		.pm = pm_ptr(&max96722_pm_ops),
	},
	.probe = max96722_probe,
	.remove = max96722_remove,
};
module_i2c_driver(max96722_i2c_driver);

MODULE_DESCRIPTION("MAX96722 GMSL2 deserializer for ALI360-YH");
MODULE_LICENSE("GPL");
