// SPDX-License-Identifier: GPL-2.0-only
/*
 * IIO driver for the Lite-On LTR-579ALS ambient light and proximity sensor
 * (7-bit I2C address 0x53)
 *
 * Datasheet: LTR-579ALS-01, DS86-2015-0005 V1.1
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <linux/iio/iio.h>

#define LTR579_MAIN_CTRL		0x00
#define LTR579_ALS_ENABLE		BIT(1)
#define LTR579_PS_ENABLE		BIT(0)
#define LTR579_PS_LED			0x01
#define LTR579_PS_LED_60KHZ_100MA	0x36
#define LTR579_PS_PULSES		0x02
#define LTR579_PS_MEAS_RATE		0x03
#define LTR579_PS_11BIT_50MS		0x5c
#define LTR579_ALS_MEAS_RATE		0x04
#define LTR579_ALS_18BIT_100MS		0x22
#define LTR579_ALS_GAIN			0x05
#define LTR579_ALS_GAIN_3		0x01
#define LTR579_PART_ID			0x06
#define LTR579_PART_NUMBER		GENMASK(7, 4)
#define LTR579_PART_NUMBER_579		0xb
#define LTR579_PS_DATA			0x08
#define LTR579_PS_OVERFLOW		BIT(11)
#define LTR579_PS_DATA_MASK		GENMASK(10, 0)
#define LTR579_ALS_DATA			0x0d
#define LTR579_ALS_DATA_MASK		GENMASK(19, 0)
#define LTR579_MAX_REG			0x26

/* 10 ms wakeup and one 100 ms light conversion, with some margin. */
#define LTR579_STARTUP_MS		125
#define LTR579_AUTOSUSPEND_MS		2000

struct ltr579_data {
	struct regmap *regmap;
	u32 near_level;
};

static const struct regmap_config ltr579_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = LTR579_MAX_REG,
};

static const struct reg_sequence ltr579_init_regs[] = {
	{ LTR579_PS_LED, LTR579_PS_LED_60KHZ_100MA },
	{ LTR579_PS_PULSES, 8 },
	{ LTR579_PS_MEAS_RATE, LTR579_PS_11BIT_50MS },
	{ LTR579_ALS_MEAS_RATE, LTR579_ALS_18BIT_100MS },
	{ LTR579_ALS_GAIN, LTR579_ALS_GAIN_3 },
};

static ssize_t ltr579_read_near_level(struct iio_dev *indio_dev, uintptr_t priv,
				      const struct iio_chan_spec *chan, char *buf)
{
	struct ltr579_data *data = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info ltr579_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = ltr579_read_near_level,
	},
	{ }
};

static const struct iio_chan_spec ltr579_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.ext_info = ltr579_ext_info,
	},
};

static int ltr579_read_data(struct ltr579_data *data, enum iio_chan_type type,
			    int *val)
{
	struct device *dev = regmap_get_device(data->regmap);
	u8 buf[3];
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	/* The sensor locks the data registers during a burst read. */
	if (type == IIO_LIGHT) {
		ret = regmap_bulk_read(data->regmap, LTR579_ALS_DATA, buf, 3);
		if (!ret)
			*val = get_unaligned_le24(buf) & LTR579_ALS_DATA_MASK;
	} else {
		ret = regmap_bulk_read(data->regmap, LTR579_PS_DATA, buf, 2);
		if (!ret) {
			*val = get_unaligned_le16(buf);
			if (*val & LTR579_PS_OVERFLOW)
				*val = LTR579_PS_DATA_MASK;
			*val &= LTR579_PS_DATA_MASK;
		}
	}

	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int ltr579_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan, int *val,
			   int *val2, long mask)
{
	struct ltr579_data *data = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = ltr579_read_data(data, chan->type, val);
		return ret ? ret : IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* lux = 0.8 * counts / (gain 3 * integration factor 1) */
		*val = 8;
		*val2 = 30;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_info ltr579_info = {
	.read_raw = ltr579_read_raw,
};

static int ltr579_runtime_suspend(struct device *dev)
{
	struct ltr579_data *data = iio_priv(dev_get_drvdata(dev));

	return regmap_write(data->regmap, LTR579_MAIN_CTRL, 0);
}

static int ltr579_runtime_resume(struct device *dev)
{
	struct ltr579_data *data = iio_priv(dev_get_drvdata(dev));
	int ret;

	ret = regmap_write(data->regmap, LTR579_MAIN_CTRL,
			   LTR579_ALS_ENABLE | LTR579_PS_ENABLE);
	if (ret)
		return ret;
	msleep(LTR579_STARTUP_MS);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(ltr579_pm_ops, ltr579_runtime_suspend,
				 ltr579_runtime_resume, NULL);

static void ltr579_standby(void *regmap)
{
	regmap_write(regmap, LTR579_MAIN_CTRL, 0);
}

static int ltr579_probe(struct i2c_client *client)
{
	static const char * const supplies[] = { "vdd", "vid" };
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct ltr579_data *data;
	unsigned int id;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;
	data = iio_priv(indio_dev);
	i2c_set_clientdata(client, indio_dev);

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies), supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");
	fsleep(10 * USEC_PER_MSEC);

	data->regmap = devm_regmap_init_i2c(client, &ltr579_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap), "regmap failed\n");

	ret = regmap_read(data->regmap, LTR579_PART_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the part ID\n");
	if (FIELD_GET(LTR579_PART_NUMBER, id) != LTR579_PART_NUMBER_579)
		return dev_err_probe(dev, -ENODEV, "unknown part ID %#x\n", id);

	ret = regmap_multi_reg_write(data->regmap, ltr579_init_regs,
				     ARRAY_SIZE(ltr579_init_regs));
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure the sensor\n");

	device_property_read_u32(dev, "proximity-near-level", &data->near_level);

	ret = devm_add_action_or_reset(dev, ltr579_standby, data->regmap);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, LTR579_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	indio_dev->name = "ltr579";
	indio_dev->info = &ltr579_info;
	indio_dev->channels = ltr579_channels;
	indio_dev->num_channels = ARRAY_SIZE(ltr579_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct i2c_device_id ltr579_id[] = {
	{ .name = "ltr579" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ltr579_id);

static const struct of_device_id ltr579_of_match[] = {
	{ .compatible = "liteon,ltr579" },
	{ }
};
MODULE_DEVICE_TABLE(of, ltr579_of_match);

static struct i2c_driver ltr579_driver = {
	.driver = {
		.name = "ltr579",
		.of_match_table = ltr579_of_match,
		.pm = pm_ptr(&ltr579_pm_ops),
	},
	.probe = ltr579_probe,
	.id_table = ltr579_id,
};
module_i2c_driver(ltr579_driver);

MODULE_DESCRIPTION("Lite-On LTR-579ALS ambient light and proximity sensor");
MODULE_LICENSE("GPL");
