// SPDX-License-Identifier: GPL-2.0-only
/*
 * PMI8950 flash module, torch mode only.
 *
 * Register programming based on the downstream QPNP flash driver.
 * Copyright (c) 2014-2018, The Linux Foundation. All rights reserved.
 *
 * Flash strobes need the charger to cooperate and are not supported.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define TORCH_TYPE			0x04
#define TORCH_TYPE_LED			0x18
#define TORCH_SUBTYPE			0x05
#define TORCH_SUBTYPE_DUAL		0x01
#define TORCH_FAULT_STATUS		0x08
#define TORCH_OPEN_FAULT		GENMASK(3, 2)
#define TORCH_MAX_CURRENT		0x41
#define TORCH_CURRENT(n)		(0x42 + (n))
#define TORCH_CLAMP_CURRENT		0x44
#define TORCH_ENABLE			0x46
#define TORCH_MODULE_ENABLE		BIT(7)
#define TORCH_MODULE_MASK		GENMASK(7, 5)
#define TORCH_MODULE_DEFAULT		0x60
#define TORCH_STROBE			0x47
#define TORCH_STROBE_CH(n)		(BIT(7) >> (n))
#define TORCH_STROBE_MASK		0xc4
#define TORCH_HEADROOM_SENSE(n)		(0x5c + (n))
#define TORCH_SEC_ACCESS		0xd0
#define TORCH_UNLOCK			0xa5
#define TORCH_PERPH_RESET		0xda
#define TORCH_MODE			0xe4
#define TORCH_MODE_MASK			GENMASK(1, 0)
#define TORCH_LEVEL_MASK		GENMASK(6, 0)
#define TORCH_LEVEL			0x0f
#define TORCH_MAX_MA			200
#define TORCH_MIN_MA			13
#define TORCH_CHANNELS			2

struct pmi8950_torch;

struct pmi8950_torch_led {
	struct led_classdev cdev;
	struct pmi8950_torch *torch;
	unsigned int channel;
};

struct pmi8950_torch {
	struct regmap *regmap;
	struct regulator *supply;
	struct mutex lock; /* protects the module state */
	unsigned int base;
	unsigned int ma[TORCH_CHANNELS];
	bool on;
	bool shutting_down;
	struct pmi8950_torch_led leds[TORCH_CHANNELS];
};

/* 500 mV headroom, 128 us startup, 200 mA clamp, 3 V battery droop limit */
static const struct pmi8950_torch_setting {
	u8 reg;
	u8 mask;
	u8 value;
} pmi8950_torch_settings[] = {
	{ TORCH_ENABLE, TORCH_MODULE_MASK, TORCH_MODULE_DEFAULT },
	{ TORCH_STROBE, TORCH_STROBE_MASK, 0 },
	{ 0x48, 0x03, 0 },	/* Safety timer mode */
	{ 0x4a, 0x03, 0x03 },	/* Headroom */
	{ 0x4b, 0x03, 0x03 },	/* Startup delay */
	{ TORCH_CLAMP_CURRENT, TORCH_LEVEL_MASK, 0x0f },
	{ 0x4f, 0xc0, 0x40 },	/* Charger VREG_OK */
	{ 0x51, 0x80, 0x80 },	/* Fault detection */
	{ 0x4c, 0xe0, 0x20 },	/* Module mask */
	{ 0x52, 0xbf, 0xa0 },	/* Thermal derate */
	{ 0x54, 0xbf, 0xad },	/* 6.7 us current ramp */
	{ 0x5a, 0xf3, 0xd1 },	/* VPH droop, 3 V and 10 us debounce */
};

static int pmi8950_torch_update(struct pmi8950_torch *torch, unsigned int reg,
				unsigned int mask, unsigned int value)
{
	return regmap_update_bits(torch->regmap, torch->base + reg, mask, value);
}

static int pmi8950_torch_mode(struct pmi8950_torch *torch, bool enable)
{
	int ret;

	ret = regmap_write(torch->regmap, torch->base + TORCH_SEC_ACCESS,
			   TORCH_UNLOCK);
	if (ret)
		return ret;

	return pmi8950_torch_update(torch, TORCH_MODE, TORCH_MODE_MASK,
				    enable ? 0 : TORCH_MODE_MASK);
}

static int pmi8950_torch_off(struct pmi8950_torch *torch)
{
	int ret, err;

	if (!torch->on)
		return 0;

	ret = pmi8950_torch_update(torch, TORCH_STROBE, TORCH_STROBE_MASK, 0);
	usleep_range(2160, 2200);
	err = pmi8950_torch_update(torch, TORCH_ENABLE, TORCH_MODULE_MASK,
				   TORCH_MODULE_DEFAULT);
	if (!ret)
		ret = err;
	err = pmi8950_torch_mode(torch, false);
	if (!ret)
		ret = err;
	err = regulator_disable(torch->supply);
	if (!err)
		torch->on = false;

	return ret ? ret : err;
}

static int pmi8950_torch_on(struct pmi8950_torch *torch)
{
	unsigned int fault, strobe = 0;
	int i, ret;

	ret = regmap_read(torch->regmap, torch->base + TORCH_FAULT_STATUS, &fault);
	if (ret)
		return ret;
	if (fault & TORCH_OPEN_FAULT)
		return -EIO;

	ret = regulator_enable(torch->supply);
	if (ret)
		return ret;
	torch->on = true;

	ret = pmi8950_torch_mode(torch, true);
	if (ret)
		return ret;

	for (i = 0; i < TORCH_CHANNELS; i++) {
		unsigned int level = 0;

		if (torch->ma[i]) {
			level = clamp(torch->ma[i], TORCH_MIN_MA, TORCH_MAX_MA) *
				TORCH_LEVEL / TORCH_MAX_MA;
			strobe |= TORCH_STROBE_CH(i);
		}
		ret = pmi8950_torch_update(torch, TORCH_CURRENT(i),
					   TORCH_LEVEL_MASK, level);
		if (ret)
			return ret;
		ret = pmi8950_torch_update(torch, TORCH_HEADROOM_SENSE(i), 0x81,
					   torch->ma[i] ? 0x81 : 0x01);
		if (ret)
			return ret;
	}

	ret = pmi8950_torch_update(torch, TORCH_MAX_CURRENT, TORCH_LEVEL_MASK,
				   TORCH_LEVEL);
	if (ret)
		return ret;
	ret = pmi8950_torch_update(torch, TORCH_ENABLE, TORCH_MODULE_MASK,
				   TORCH_MODULE_ENABLE);
	if (ret)
		return ret;

	return pmi8950_torch_update(torch, TORCH_STROBE, TORCH_STROBE_MASK, strobe);
}

static int pmi8950_torch_set(struct led_classdev *cdev,
			     enum led_brightness brightness)
{
	struct pmi8950_torch_led *led =
		container_of(cdev, struct pmi8950_torch_led, cdev);
	struct pmi8950_torch *torch = led->torch;
	int ret;

	guard(mutex)(&torch->lock);

	torch->ma[led->channel] = brightness;
	ret = pmi8950_torch_off(torch);
	if (ret || torch->shutting_down || (!torch->ma[0] && !torch->ma[1]))
		return ret;

	ret = pmi8950_torch_on(torch);
	if (ret)
		pmi8950_torch_off(torch);

	return ret;
}

static void pmi8950_torch_stop(void *data)
{
	struct pmi8950_torch *torch = data;

	guard(mutex)(&torch->lock);
	torch->shutting_down = true;
	pmi8950_torch_off(torch);
}

static void pmi8950_torch_shutdown(struct platform_device *pdev)
{
	pmi8950_torch_stop(platform_get_drvdata(pdev));
}

static int pmi8950_torch_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pmi8950_torch *torch;
	unsigned int val, seen = 0;
	int i, ret;

	torch = devm_kzalloc(dev, sizeof(*torch), GFP_KERNEL);
	if (!torch)
		return -ENOMEM;
	platform_set_drvdata(pdev, torch);

	torch->regmap = dev_get_regmap(dev->parent, NULL);
	if (!torch->regmap)
		return -ENODEV;
	ret = device_property_read_u32(dev, "reg", &torch->base);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &torch->lock);
	if (ret)
		return ret;

	ret = regmap_read(torch->regmap, torch->base + TORCH_TYPE, &val);
	if (ret)
		return ret;
	if (val != TORCH_TYPE_LED)
		return dev_err_probe(dev, -ENODEV, "unknown type %#x\n", val);
	ret = regmap_read(torch->regmap, torch->base + TORCH_SUBTYPE, &val);
	if (ret)
		return ret;
	if (val != TORCH_SUBTYPE_DUAL)
		return dev_err_probe(dev, -ENODEV, "unknown subtype %#x\n", val);

	torch->supply = devm_regulator_get(dev, "flash-enable");
	if (IS_ERR(torch->supply))
		return dev_err_probe(dev, PTR_ERR(torch->supply), "no supply\n");

	for (i = 0; i < ARRAY_SIZE(pmi8950_torch_settings); i++) {
		ret = pmi8950_torch_update(torch, pmi8950_torch_settings[i].reg,
					   pmi8950_torch_settings[i].mask,
					   pmi8950_torch_settings[i].value);
		if (ret)
			return dev_err_probe(dev, ret, "setup failed\n");
	}
	ret = regmap_write(torch->regmap, torch->base + TORCH_SEC_ACCESS,
			   TORCH_UNLOCK);
	if (ret)
		return ret;
	ret = pmi8950_torch_update(torch, TORCH_PERPH_RESET, BIT(3), 0);
	if (ret)
		return ret;
	ret = pmi8950_torch_mode(torch, false);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, pmi8950_torch_stop, torch);
	if (ret)
		return ret;

	device_for_each_child_node_scoped(dev, child) {
		struct led_init_data init = { .fwnode = child };
		struct pmi8950_torch_led *led;
		u32 channel, max_ua;

		ret = fwnode_property_read_u32(child, "reg", &channel);
		if (ret)
			return ret;
		if (channel >= TORCH_CHANNELS || (seen & BIT(channel)))
			return -EINVAL;
		seen |= BIT(channel);

		ret = fwnode_property_read_u32(child, "led-max-microamp", &max_ua);
		if (ret)
			return ret;
		if (max_ua < TORCH_MIN_MA * 1000 || max_ua > TORCH_MAX_MA * 1000)
			return -EINVAL;

		led = &torch->leds[channel];
		led->torch = torch;
		led->channel = channel;
		led->cdev.max_brightness = max_ua / 1000;
		led->cdev.brightness_set_blocking = pmi8950_torch_set;
		ret = devm_led_classdev_register_ext(dev, &led->cdev, &init);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register LED\n");
	}

	return 0;
}

static const struct of_device_id pmi8950_torch_of_match[] = {
	{ .compatible = "qcom,pmi8950-flash-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, pmi8950_torch_of_match);

static struct platform_driver pmi8950_torch_driver = {
	.probe = pmi8950_torch_probe,
	.shutdown = pmi8950_torch_shutdown,
	.driver = {
		.name = "pmi8950-torch",
		.of_match_table = pmi8950_torch_of_match,
	},
};
module_platform_driver(pmi8950_torch_driver);

MODULE_DESCRIPTION("Qualcomm PMI8950 torch");
MODULE_LICENSE("GPL");
