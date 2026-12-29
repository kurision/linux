// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV12A10 and OV13880 raw image sensors, the rear wide and tele
 * cameras of the Xiaomi Mi A1.
 *
 * Structure based on the S5K5E8YX driver by Andrii Cherniavskyi. Register values
 * are the ones the phone's stock camera library programs.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define OV12A10_LINK_FREQ_498MHZ	498000000ULL
#define OV12A10_LINK_FREQ_292MHZ	292000000ULL
#define OV13880_LINK_FREQ_384MHZ	384000000ULL
#define OV12A10_MCLK_FREQ_24MHZ		24000000
#define OV12A10_DATA_LANES		4

/* The sensor counts lines in units of four pixels; timing here is in pixels */
#define OV12A10_PIXEL_RATE		431900000

#define OV12A10_REG_CHIP_ID		CCI_REG16(0x300b)
#define OV12A10_CHIP_ID			0x1241
#define OV13880_CHIP_ID			0x6880

#define OV12A10_REG_SOFTWARE_RESET	CCI_REG8(0x0103)

#define OV12A10_REG_CTRL_MODE		CCI_REG8(0x0100)
#define OV12A10_MODE_STREAMING		BIT(0)

/* In 1/16 of a line (OV12A10) or in lines (OV13880) */
#define OV12A10_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV12A10_EXPOSURE_MIN		4
#define OV12A10_EXPOSURE_STEP		1
#define OV12A10_EXPOSURE_MARGIN		16

/* 0x80 is 1x */
#define OV12A10_REG_AGAIN		CCI_REG16(0x3508)
#define OV13880_REG_AGAIN		CCI_REG16(0x350a)
#define OV12A10_AGAIN_MIN		0x080
#define OV12A10_AGAIN_MAX		0x7c0
#define OV12A10_AGAIN_STEP		1
#define OV12A10_AGAIN_DEFAULT		0x080

#define OV12A10_REG_VTS			CCI_REG16(0x380e)
#define OV12A10_VTS_MAX			0x7fff

#define to_ov12a10(_sd)		container_of(_sd, struct ov12a10, sd)

static const s64 ov12a10_link_freq_menu[] = {
	OV12A10_LINK_FREQ_498MHZ,
	OV12A10_LINK_FREQ_292MHZ,
	OV13880_LINK_FREQ_384MHZ,
};

#define OV12A10_MBUS_FORMAT		MEDIA_BUS_FMT_SBGGR10_1X10

struct ov12a10_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct ov12a10_mode {
	u32 width;				/* Frame width in pixels */
	u32 height;				/* Frame height in pixels */
	u32 hts;				/* Horizontal timing size */
	u32 vts;				/* Default vertical timing size */
	u32 exposure;				/* Default exposure value */
	u32 link_freq_index;
	u32 pixel_rate;
	struct ov12a10_reg_list reg_list;	/* Sensor register setting */
};

static const char *const ov12a10_supply_names[] = {
	"vdda",		/* Analog power */
	"vddd",		/* Digital core power */
	"vddio",	/* Digital I/O power */
};

#define OV12A10_NUM_SUPPLIES ARRAY_SIZE(ov12a10_supply_names)

/* What differs between the sensors */
struct ov12a10_chip {
	const char *name;
	u32 id;
	struct ov12a10_reg_list init;
	const struct ov12a10_mode *modes;
	unsigned int num_modes;
	unsigned int exposure_shift;
	u32 gain_reg;
};

struct ov12a10 {
	const struct ov12a10_chip *chip;
	struct v4l2_ctrl *pixel_rate;
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[OV12A10_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct ov12a10_mode *mode;
};

static const struct cci_reg_sequence ov12a10_init_regs[] = {
	{ CCI_REG8(0x0302), 0x49 },
	{ CCI_REG8(0x0303), 0x00 },
	{ CCI_REG8(0x0304), 0x00 },
	{ CCI_REG8(0x0305), 0x01 },
	{ CCI_REG8(0x0312), 0x11 },
	{ CCI_REG8(0x030b), 0x06 },
	{ CCI_REG8(0x030c), 0x02 },
	{ CCI_REG8(0x030d), 0x88 },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x0313), 0x05 },
	{ CCI_REG8(0x3002), 0x21 },
	{ CCI_REG8(0x3012), 0x40 },
	{ CCI_REG8(0x3013), 0x72 },
	{ CCI_REG8(0x3016), 0x72 },
	{ CCI_REG8(0x301b), 0xd0 },
	{ CCI_REG8(0x301d), 0xf0 },
	{ CCI_REG8(0x301f), 0xd0 },
	{ CCI_REG8(0x3021), 0x23 },
	{ CCI_REG8(0x3022), 0x01 },
	{ CCI_REG8(0x3106), 0x15 },
	{ CCI_REG8(0x3107), 0x23 },
	{ CCI_REG8(0x3500), 0x00 },
	{ CCI_REG8(0x3501), 0xd0 },
	{ CCI_REG8(0x3502), 0x00 },
	{ CCI_REG8(0x3505), 0x83 },
	{ CCI_REG8(0x3508), 0x02 },
	{ CCI_REG8(0x3509), 0x00 },
	{ CCI_REG8(0x3600), 0x43 },
	{ CCI_REG8(0x3611), 0x8a },
	{ CCI_REG8(0x3613), 0x97 },
	{ CCI_REG8(0x3620), 0x80 },
	{ CCI_REG8(0x3624), 0x2c },
	{ CCI_REG8(0x3625), 0xa0 },
	{ CCI_REG8(0x3626), 0x00 },
	{ CCI_REG8(0x3631), 0x60 },
	{ CCI_REG8(0x3632), 0x00 },
	{ CCI_REG8(0x3641), 0x80 },
	{ CCI_REG8(0x3642), 0x12 },
	{ CCI_REG8(0x3644), 0x78 },
	{ CCI_REG8(0x3645), 0xa7 },
	{ CCI_REG8(0x364e), 0x44 },
	{ CCI_REG8(0x364f), 0x44 },
	{ CCI_REG8(0x3650), 0x11 },
	{ CCI_REG8(0x3654), 0x00 },
	{ CCI_REG8(0x3657), 0x31 },
	{ CCI_REG8(0x3659), 0x0c },
	{ CCI_REG8(0x365f), 0x07 },
	{ CCI_REG8(0x3661), 0x17 },
	{ CCI_REG8(0x3662), 0x17 },
	{ CCI_REG8(0x3663), 0x17 },
	{ CCI_REG8(0x3664), 0x17 },
	{ CCI_REG8(0x3666), 0x08 },
	{ CCI_REG8(0x366b), 0x20 },
	{ CCI_REG8(0x366c), 0xa4 },
	{ CCI_REG8(0x366d), 0x20 },
	{ CCI_REG8(0x366e), 0xa4 },
	{ CCI_REG8(0x3680), 0x00 },
	{ CCI_REG8(0x3714), 0x24 },
	{ CCI_REG8(0x371a), 0x3e },
	{ CCI_REG8(0x3737), 0x04 },
	{ CCI_REG8(0x3739), 0x12 },
	{ CCI_REG8(0x3765), 0x20 },
	{ CCI_REG8(0x3767), 0x00 },
	{ CCI_REG8(0x37a1), 0x3e },
	{ CCI_REG8(0x37a8), 0x4d },
	{ CCI_REG8(0x37ab), 0x2c },
	{ CCI_REG8(0x37c2), 0x04 },
	{ CCI_REG8(0x37d8), 0x03 },
	{ CCI_REG8(0x37d9), 0x0c },
	{ CCI_REG8(0x37e0), 0x00 },
	{ CCI_REG8(0x37e1), 0x0a },
	{ CCI_REG8(0x37e2), 0x14 },
	{ CCI_REG8(0x37e3), 0x04 },
	{ CCI_REG8(0x37e4), 0x2a },
	{ CCI_REG8(0x37e5), 0x03 },
	{ CCI_REG8(0x37e6), 0x04 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0x0f },
	{ CCI_REG8(0x3806), 0x0c },
	{ CCI_REG8(0x3807), 0x0f },
	{ CCI_REG8(0x3808), 0x10 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x0c },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x28 },
	{ CCI_REG8(0x380e), 0x0d },
	{ CCI_REG8(0x380f), 0x12 },
	{ CCI_REG8(0x3811), 0x0a },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x01 },
	{ CCI_REG8(0x3815), 0x01 },
	{ CCI_REG8(0x3816), 0x01 },
	{ CCI_REG8(0x3817), 0x01 },
	{ CCI_REG8(0x3820), 0xa8 },
	{ CCI_REG8(0x3821), 0x00 },
	{ CCI_REG8(0x3822), 0x91 },
	{ CCI_REG8(0x3823), 0x18 },
	{ CCI_REG8(0x3826), 0x00 },
	{ CCI_REG8(0x3827), 0x00 },
	{ CCI_REG8(0x3829), 0x03 },
	{ CCI_REG8(0x3832), 0x08 },
	{ CCI_REG8(0x3833), 0x30 },
	{ CCI_REG8(0x3c80), 0x00 },
	{ CCI_REG8(0x3c87), 0x01 },
	{ CCI_REG8(0x3c8c), 0x1a },
	{ CCI_REG8(0x3c8d), 0x68 },
	{ CCI_REG8(0x3c97), 0x02 },
	{ CCI_REG8(0x3cc0), 0x40 },
	{ CCI_REG8(0x3cc1), 0x54 },
	{ CCI_REG8(0x3cc2), 0x34 },
	{ CCI_REG8(0x3cc3), 0x04 },
	{ CCI_REG8(0x3cc4), 0x00 },
	{ CCI_REG8(0x3cc5), 0x00 },
	{ CCI_REG8(0x3cc6), 0x00 },
	{ CCI_REG8(0x3cc7), 0x00 },
	{ CCI_REG8(0x3cc8), 0x00 },
	{ CCI_REG8(0x3cc9), 0x00 },
	{ CCI_REG8(0x3d8c), 0x73 },
	{ CCI_REG8(0x3d8d), 0xc0 },
	{ CCI_REG8(0x4001), 0x2b },
	{ CCI_REG8(0x4008), 0x02 },
	{ CCI_REG8(0x4009), 0x0f },
	{ CCI_REG8(0x4011), 0xff },
	{ CCI_REG8(0x4013), 0x08 },
	{ CCI_REG8(0x4014), 0x08 },
	{ CCI_REG8(0x4015), 0x08 },
	{ CCI_REG8(0x4017), 0x08 },
	{ CCI_REG8(0x401a), 0x58 },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0b },
	{ CCI_REG8(0x405e), 0x20 },
	{ CCI_REG8(0x4501), 0x00 },
	{ CCI_REG8(0x4503), 0x00 },
	{ CCI_REG8(0x450a), 0x04 },
	{ CCI_REG8(0x4601), 0x30 },
	{ CCI_REG8(0x4800), 0x00 },
	{ CCI_REG8(0x481f), 0x30 },
	{ CCI_REG8(0x4837), 0x0d },
	{ CCI_REG8(0x483c), 0x0f },
	{ CCI_REG8(0x484b), 0x01 },
	{ CCI_REG8(0x4d00), 0x05 },
	{ CCI_REG8(0x4d01), 0x19 },
	{ CCI_REG8(0x4d02), 0xfd },
	{ CCI_REG8(0x4d03), 0xd1 },
	{ CCI_REG8(0x4d04), 0xff },
	{ CCI_REG8(0x4d05), 0xff },
	{ CCI_REG8(0x5000), 0x09 },
	{ CCI_REG8(0x5001), 0x42 },
	{ CCI_REG8(0x5002), 0x45 },
	{ CCI_REG8(0x5005), 0x00 },
	{ CCI_REG8(0x5081), 0x04 },
	{ CCI_REG8(0x5180), 0x00 },
	{ CCI_REG8(0x5181), 0x10 },
	{ CCI_REG8(0x5182), 0x02 },
	{ CCI_REG8(0x5183), 0x0f },
	{ CCI_REG8(0x5185), 0x6c },
	{ CCI_REG8(0x5200), 0x03 },
	{ CCI_REG8(0x5203), 0x7c },
	{ CCI_REG8(0x5204), 0x1f },
	{ CCI_REG8(0x5205), 0x41 },
	{ CCI_REG8(0x520b), 0x07 },
	{ CCI_REG8(0x520c), 0x0f },
	{ CCI_REG8(0x0300), 0x02 },
	{ CCI_REG8(0x0302), 0x53 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x90 },
	{ CCI_REG8(0x380e), 0x0c },
	{ CCI_REG8(0x380f), 0xe6 },
	{ CCI_REG8(0x4837), 0x10 },
};

static const struct cci_reg_sequence ov12a10_4096x3072_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x01 },
	{ CCI_REG8(0x0302), 0xf2 },
	{ CCI_REG8(0x0307), 0x01 },
	{ CCI_REG8(0x0303), 0x00 },
	{ CCI_REG8(0x0313), 0x05 },
	{ CCI_REG8(0x3642), 0x12 },
	{ CCI_REG8(0x3666), 0x08 },
	{ CCI_REG8(0x366b), 0x20 },
	{ CCI_REG8(0x366c), 0xa4 },
	{ CCI_REG8(0x366d), 0x20 },
	{ CCI_REG8(0x366e), 0xa4 },
	{ CCI_REG8(0x3714), 0x24 },
	{ CCI_REG8(0x371a), 0x3e },
	{ CCI_REG8(0x3737), 0x04 },
	{ CCI_REG8(0x3739), 0x12 },
	{ CCI_REG8(0x37c2), 0x04 },
	{ CCI_REG8(0x37d9), 0x0c },
	{ CCI_REG8(0x37e3), 0x04 },
	{ CCI_REG8(0x37e4), 0x2a },
	{ CCI_REG8(0x37e6), 0x04 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0x0f },
	{ CCI_REG8(0x3806), 0x0c },
	{ CCI_REG8(0x3807), 0x0f },
	{ CCI_REG8(0x3808), 0x10 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x0c },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x90 },
	{ CCI_REG8(0x380e), 0x0e },
	{ CCI_REG8(0x380f), 0x72 },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x0a },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x01 },
	{ CCI_REG8(0x3816), 0x01 },
	{ CCI_REG8(0x3820), 0xa8 },
	{ CCI_REG8(0x4009), 0x0f },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0b },
	{ CCI_REG8(0x4501), 0x00 },
	{ CCI_REG8(0x4837), 0x10 },
	{ CCI_REG8(0x5001), 0x42 },
	{ CCI_REG8(0x5002), 0x45 },
	{ CCI_REG8(0x3501), 0xc0 },
	{ CCI_REG8(0x3502), 0x00 },
	{ CCI_REG8(0x3820), 0xa8 },
	{ CCI_REG8(0x3811), 0x0a },
	{ CCI_REG8(0x3813), 0x08 },
};

static const struct cci_reg_sequence ov12a10_3840x2160_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x01 },
	{ CCI_REG8(0x0302), 0xf2 },
	{ CCI_REG8(0x0307), 0x01 },
	{ CCI_REG8(0x0303), 0x00 },
	{ CCI_REG8(0x0313), 0x05 },
	{ CCI_REG8(0x3642), 0x12 },
	{ CCI_REG8(0x3666), 0x08 },
	{ CCI_REG8(0x366b), 0x20 },
	{ CCI_REG8(0x366c), 0xa4 },
	{ CCI_REG8(0x366d), 0x20 },
	{ CCI_REG8(0x366e), 0xa4 },
	{ CCI_REG8(0x3714), 0x24 },
	{ CCI_REG8(0x371a), 0x3e },
	{ CCI_REG8(0x3737), 0x04 },
	{ CCI_REG8(0x3739), 0x12 },
	{ CCI_REG8(0x37c2), 0x04 },
	{ CCI_REG8(0x37d9), 0x0c },
	{ CCI_REG8(0x37e3), 0x04 },
	{ CCI_REG8(0x37e4), 0x2a },
	{ CCI_REG8(0x37e6), 0x04 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x01 },
	{ CCI_REG8(0x3803), 0x78 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0x0f },
	{ CCI_REG8(0x3806), 0x0a },
	{ CCI_REG8(0x3807), 0x97 },
	{ CCI_REG8(0x3808), 0x0f },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x08 },
	{ CCI_REG8(0x380b), 0x70 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x90 },
	{ CCI_REG8(0x380e), 0x0c },
	{ CCI_REG8(0x380f), 0x08 },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x8a },
	{ CCI_REG8(0x3813), 0x58 },
	{ CCI_REG8(0x3814), 0x01 },
	{ CCI_REG8(0x3816), 0x01 },
	{ CCI_REG8(0x3820), 0xa8 },
	{ CCI_REG8(0x4009), 0x0f },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0b },
	{ CCI_REG8(0x4501), 0x00 },
	{ CCI_REG8(0x4837), 0x10 },
	{ CCI_REG8(0x5001), 0x42 },
	{ CCI_REG8(0x5002), 0x45 },
	{ CCI_REG8(0x3501), 0xc0 },
	{ CCI_REG8(0x3502), 0x00 },
	{ CCI_REG8(0x3820), 0xa8 },
	{ CCI_REG8(0x3811), 0x8a },
	{ CCI_REG8(0x3813), 0x58 },
};

static const struct cci_reg_sequence ov12a10_2048x1536_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x02 },
	{ CCI_REG8(0x0302), 0x48 },
	{ CCI_REG8(0x0307), 0x01 },
	{ CCI_REG8(0x0303), 0x01 },
	{ CCI_REG8(0x0313), 0x09 },
	{ CCI_REG8(0x3642), 0x10 },
	{ CCI_REG8(0x3666), 0x08 },
	{ CCI_REG8(0x366b), 0x20 },
	{ CCI_REG8(0x366c), 0xa4 },
	{ CCI_REG8(0x366d), 0x20 },
	{ CCI_REG8(0x366e), 0xa4 },
	{ CCI_REG8(0x3714), 0x28 },
	{ CCI_REG8(0x371a), 0x3e },
	{ CCI_REG8(0x3737), 0x08 },
	{ CCI_REG8(0x3739), 0x20 },
	{ CCI_REG8(0x37c2), 0x14 },
	{ CCI_REG8(0x37d9), 0x0c },
	{ CCI_REG8(0x37e3), 0x08 },
	{ CCI_REG8(0x37e4), 0x36 },
	{ CCI_REG8(0x37e6), 0x08 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0x1f },
	{ CCI_REG8(0x3806), 0x0c },
	{ CCI_REG8(0x3807), 0x0f },
	{ CCI_REG8(0x3808), 0x08 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x06 },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x28 },
	{ CCI_REG8(0x380e), 0x0d },
	{ CCI_REG8(0x380f), 0x12 },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x04 },
	{ CCI_REG8(0x3813), 0x04 },
	{ CCI_REG8(0x3814), 0x03 },
	{ CCI_REG8(0x3816), 0x03 },
	{ CCI_REG8(0x3820), 0xab },
	{ CCI_REG8(0x4009), 0x0d },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0b },
	{ CCI_REG8(0x4501), 0x00 },
	{ CCI_REG8(0x4837), 0x1b },
	{ CCI_REG8(0x5001), 0x42 },
	{ CCI_REG8(0x5002), 0x45 },
	{ CCI_REG8(0x3501), 0xd0 },
	{ CCI_REG8(0x3502), 0x00 },
	{ CCI_REG8(0x3820), 0xab },
	{ CCI_REG8(0x3811), 0x04 },
	{ CCI_REG8(0x3813), 0x04 },
};

static const struct cci_reg_sequence ov12a10_1920x1080_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x02 },
	{ CCI_REG8(0x0302), 0x48 },
	{ CCI_REG8(0x0307), 0x01 },
	{ CCI_REG8(0x0303), 0x01 },
	{ CCI_REG8(0x0313), 0x09 },
	{ CCI_REG8(0x3642), 0x10 },
	{ CCI_REG8(0x3666), 0x00 },
	{ CCI_REG8(0x366b), 0xa4 },
	{ CCI_REG8(0x366c), 0x20 },
	{ CCI_REG8(0x366d), 0xa4 },
	{ CCI_REG8(0x366e), 0x20 },
	{ CCI_REG8(0x3714), 0x28 },
	{ CCI_REG8(0x371a), 0x3e },
	{ CCI_REG8(0x3737), 0x08 },
	{ CCI_REG8(0x3739), 0x20 },
	{ CCI_REG8(0x37c2), 0x14 },
	{ CCI_REG8(0x37d9), 0x0c },
	{ CCI_REG8(0x37e3), 0x08 },
	{ CCI_REG8(0x37e4), 0x36 },
	{ CCI_REG8(0x37e6), 0x08 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x80 },
	{ CCI_REG8(0x3802), 0x01 },
	{ CCI_REG8(0x3803), 0xcc },
	{ CCI_REG8(0x3804), 0x0f },
	{ CCI_REG8(0x3805), 0x9f },
	{ CCI_REG8(0x3806), 0x0a },
	{ CCI_REG8(0x3807), 0x4b },
	{ CCI_REG8(0x3808), 0x07 },
	{ CCI_REG8(0x3809), 0x80 },
	{ CCI_REG8(0x380a), 0x04 },
	{ CCI_REG8(0x380b), 0x38 },
	{ CCI_REG8(0x380c), 0x04 },
	{ CCI_REG8(0x380d), 0x28 },
	{ CCI_REG8(0x380e), 0x0d },
	{ CCI_REG8(0x380f), 0x12 },
	{ CCI_REG8(0x3810), 0x00 },
	{ CCI_REG8(0x3811), 0x08 },
	{ CCI_REG8(0x3813), 0x04 },
	{ CCI_REG8(0x3814), 0x03 },
	{ CCI_REG8(0x3816), 0x03 },
	{ CCI_REG8(0x3820), 0xab },
	{ CCI_REG8(0x4009), 0x0d },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0b },
	{ CCI_REG8(0x4501), 0x00 },
	{ CCI_REG8(0x4837), 0x1b },
	{ CCI_REG8(0x5001), 0x42 },
	{ CCI_REG8(0x5002), 0x45 },
	{ CCI_REG8(0x3501), 0xd0 },
	{ CCI_REG8(0x3502), 0x00 },
	{ CCI_REG8(0x3820), 0xab },
	{ CCI_REG8(0x3811), 0x08 },
	{ CCI_REG8(0x3813), 0x04 },
};

static const struct ov12a10_mode ov12a10_supported_modes[] = {
	{
		.width = 4096,
		.height = 3072,
		.hts = 1168 * 4,
		.vts = 3698,
		.exposure = 1536,
		.link_freq_index = 0,
		.pixel_rate = OV12A10_PIXEL_RATE,
		.reg_list = {
			.regs = ov12a10_4096x3072_regs,
			.num_regs = ARRAY_SIZE(ov12a10_4096x3072_regs),
		},
	},
	{
		.width = 3840,
		.height = 2160,
		.hts = 1168 * 4,
		.vts = 3080,
		.exposure = 1536,
		.link_freq_index = 0,
		.pixel_rate = OV12A10_PIXEL_RATE,
		.reg_list = {
			.regs = ov12a10_3840x2160_regs,
			.num_regs = ARRAY_SIZE(ov12a10_3840x2160_regs),
		},
	},
	{
		.width = 2048,
		.height = 1536,
		.hts = 1064 * 4,
		.vts = 3346,
		.exposure = 1536,
		.link_freq_index = 1,
		.pixel_rate = OV12A10_PIXEL_RATE,
		.reg_list = {
			.regs = ov12a10_2048x1536_regs,
			.num_regs = ARRAY_SIZE(ov12a10_2048x1536_regs),
		},
	},
	{
		.width = 1920,
		.height = 1080,
		.hts = 1064 * 4,
		.vts = 3346,
		.exposure = 1536,
		.link_freq_index = 1,
		.pixel_rate = OV12A10_PIXEL_RATE,
		.reg_list = {
			.regs = ov12a10_1920x1080_regs,
			.num_regs = ARRAY_SIZE(ov12a10_1920x1080_regs),
		},
	},
};

static const struct cci_reg_sequence ov13880_init_regs[] = {
	{ CCI_REG8(0x0300), 0x00 },
	{ CCI_REG8(0x0303), 0x00 },
	{ CCI_REG8(0x0304), 0x07 },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x0312), 0x03 },
	{ CCI_REG8(0x0313), 0x03 },
	{ CCI_REG8(0x031e), 0x09 },
	{ CCI_REG8(0x2800), 0x60 },
	{ CCI_REG8(0x2801), 0x4c },
	{ CCI_REG8(0x2802), 0x45 },
	{ CCI_REG8(0x2803), 0x41 },
	{ CCI_REG8(0x2804), 0x3b },
	{ CCI_REG8(0x2805), 0x3a },
	{ CCI_REG8(0x2806), 0x39 },
	{ CCI_REG8(0x2807), 0x37 },
	{ CCI_REG8(0x2808), 0x36 },
	{ CCI_REG8(0x2809), 0x38 },
	{ CCI_REG8(0x280a), 0x3b },
	{ CCI_REG8(0x280b), 0x3d },
	{ CCI_REG8(0x280c), 0x43 },
	{ CCI_REG8(0x280d), 0x4a },
	{ CCI_REG8(0x280e), 0x52 },
	{ CCI_REG8(0x280f), 0x61 },
	{ CCI_REG8(0x2810), 0x47 },
	{ CCI_REG8(0x2811), 0x37 },
	{ CCI_REG8(0x2812), 0x33 },
	{ CCI_REG8(0x2813), 0x2e },
	{ CCI_REG8(0x2814), 0x2b },
	{ CCI_REG8(0x2815), 0x27 },
	{ CCI_REG8(0x2816), 0x26 },
	{ CCI_REG8(0x2817), 0x26 },
	{ CCI_REG8(0x2818), 0x26 },
	{ CCI_REG8(0x2819), 0x27 },
	{ CCI_REG8(0x281a), 0x29 },
	{ CCI_REG8(0x281b), 0x2c },
	{ CCI_REG8(0x281c), 0x30 },
	{ CCI_REG8(0x281d), 0x35 },
	{ CCI_REG8(0x281e), 0x3b },
	{ CCI_REG8(0x281f), 0x4c },
	{ CCI_REG8(0x2820), 0x3a },
	{ CCI_REG8(0x2821), 0x2d },
	{ CCI_REG8(0x2822), 0x29 },
	{ CCI_REG8(0x2823), 0x24 },
	{ CCI_REG8(0x2824), 0x20 },
	{ CCI_REG8(0x2825), 0x1d },
	{ CCI_REG8(0x2826), 0x1b },
	{ CCI_REG8(0x2827), 0x1a },
	{ CCI_REG8(0x2828), 0x1b },
	{ CCI_REG8(0x2829), 0x1c },
	{ CCI_REG8(0x282a), 0x1e },
	{ CCI_REG8(0x282b), 0x21 },
	{ CCI_REG8(0x282c), 0x26 },
	{ CCI_REG8(0x282d), 0x2b },
	{ CCI_REG8(0x282e), 0x30 },
	{ CCI_REG8(0x282f), 0x3f },
	{ CCI_REG8(0x2830), 0x2f },
	{ CCI_REG8(0x2831), 0x24 },
	{ CCI_REG8(0x2832), 0x20 },
	{ CCI_REG8(0x2833), 0x1a },
	{ CCI_REG8(0x2834), 0x16 },
	{ CCI_REG8(0x2835), 0x14 },
	{ CCI_REG8(0x2836), 0x12 },
	{ CCI_REG8(0x2837), 0x11 },
	{ CCI_REG8(0x2838), 0x11 },
	{ CCI_REG8(0x2839), 0x13 },
	{ CCI_REG8(0x283a), 0x15 },
	{ CCI_REG8(0x283b), 0x18 },
	{ CCI_REG8(0x283c), 0x1c },
	{ CCI_REG8(0x283d), 0x22 },
	{ CCI_REG8(0x283e), 0x27 },
	{ CCI_REG8(0x283f), 0x34 },
	{ CCI_REG8(0x2840), 0x28 },
	{ CCI_REG8(0x2841), 0x1d },
	{ CCI_REG8(0x2842), 0x18 },
	{ CCI_REG8(0x2843), 0x13 },
	{ CCI_REG8(0x2844), 0x0f },
	{ CCI_REG8(0x2845), 0x0d },
	{ CCI_REG8(0x2846), 0x0b },
	{ CCI_REG8(0x2847), 0x0a },
	{ CCI_REG8(0x2848), 0x0a },
	{ CCI_REG8(0x2849), 0x0b },
	{ CCI_REG8(0x284a), 0x0e },
	{ CCI_REG8(0x284b), 0x11 },
	{ CCI_REG8(0x284c), 0x15 },
	{ CCI_REG8(0x284d), 0x1a },
	{ CCI_REG8(0x284e), 0x20 },
	{ CCI_REG8(0x284f), 0x2c },
	{ CCI_REG8(0x2850), 0x21 },
	{ CCI_REG8(0x2851), 0x17 },
	{ CCI_REG8(0x2852), 0x12 },
	{ CCI_REG8(0x2853), 0x0e },
	{ CCI_REG8(0x2854), 0x0b },
	{ CCI_REG8(0x2855), 0x08 },
	{ CCI_REG8(0x2856), 0x06 },
	{ CCI_REG8(0x2857), 0x05 },
	{ CCI_REG8(0x2858), 0x05 },
	{ CCI_REG8(0x2859), 0x07 },
	{ CCI_REG8(0x285a), 0x09 },
	{ CCI_REG8(0x285b), 0x0c },
	{ CCI_REG8(0x285c), 0x10 },
	{ CCI_REG8(0x285d), 0x15 },
	{ CCI_REG8(0x285e), 0x1a },
	{ CCI_REG8(0x285f), 0x26 },
	{ CCI_REG8(0x2860), 0x1d },
	{ CCI_REG8(0x2861), 0x14 },
	{ CCI_REG8(0x2862), 0x10 },
	{ CCI_REG8(0x2863), 0x0b },
	{ CCI_REG8(0x2864), 0x07 },
	{ CCI_REG8(0x2865), 0x05 },
	{ CCI_REG8(0x2866), 0x03 },
	{ CCI_REG8(0x2867), 0x02 },
	{ CCI_REG8(0x2868), 0x02 },
	{ CCI_REG8(0x2869), 0x03 },
	{ CCI_REG8(0x286a), 0x05 },
	{ CCI_REG8(0x286b), 0x08 },
	{ CCI_REG8(0x286c), 0x0c },
	{ CCI_REG8(0x286d), 0x12 },
	{ CCI_REG8(0x286e), 0x17 },
	{ CCI_REG8(0x286f), 0x22 },
	{ CCI_REG8(0x2870), 0x1c },
	{ CCI_REG8(0x2871), 0x13 },
	{ CCI_REG8(0x2872), 0x0e },
	{ CCI_REG8(0x2873), 0x09 },
	{ CCI_REG8(0x2874), 0x06 },
	{ CCI_REG8(0x2875), 0x03 },
	{ CCI_REG8(0x2876), 0x01 },
	{ CCI_REG8(0x2877), 0x01 },
	{ CCI_REG8(0x2878), 0x01 },
	{ CCI_REG8(0x2879), 0x02 },
	{ CCI_REG8(0x287a), 0x04 },
	{ CCI_REG8(0x287b), 0x06 },
	{ CCI_REG8(0x287c), 0x0a },
	{ CCI_REG8(0x287d), 0x10 },
	{ CCI_REG8(0x287e), 0x15 },
	{ CCI_REG8(0x287f), 0x21 },
	{ CCI_REG8(0x2880), 0x1c },
	{ CCI_REG8(0x2881), 0x13 },
	{ CCI_REG8(0x2882), 0x0e },
	{ CCI_REG8(0x2883), 0x09 },
	{ CCI_REG8(0x2884), 0x06 },
	{ CCI_REG8(0x2885), 0x03 },
	{ CCI_REG8(0x2886), 0x01 },
	{ CCI_REG8(0x2887), 0x01 },
	{ CCI_REG8(0x2888), 0x01 },
	{ CCI_REG8(0x2889), 0x02 },
	{ CCI_REG8(0x288a), 0x03 },
	{ CCI_REG8(0x288b), 0x06 },
	{ CCI_REG8(0x288c), 0x0a },
	{ CCI_REG8(0x288d), 0x0f },
	{ CCI_REG8(0x288e), 0x15 },
	{ CCI_REG8(0x288f), 0x20 },
	{ CCI_REG8(0x2890), 0x1e },
	{ CCI_REG8(0x2891), 0x15 },
	{ CCI_REG8(0x2892), 0x10 },
	{ CCI_REG8(0x2893), 0x0b },
	{ CCI_REG8(0x2894), 0x08 },
	{ CCI_REG8(0x2895), 0x05 },
	{ CCI_REG8(0x2896), 0x03 },
	{ CCI_REG8(0x2897), 0x02 },
	{ CCI_REG8(0x2898), 0x03 },
	{ CCI_REG8(0x2899), 0x04 },
	{ CCI_REG8(0x289a), 0x06 },
	{ CCI_REG8(0x289b), 0x08 },
	{ CCI_REG8(0x289c), 0x0c },
	{ CCI_REG8(0x289d), 0x11 },
	{ CCI_REG8(0x289e), 0x16 },
	{ CCI_REG8(0x289f), 0x21 },
	{ CCI_REG8(0x28a0), 0x22 },
	{ CCI_REG8(0x28a1), 0x18 },
	{ CCI_REG8(0x28a2), 0x13 },
	{ CCI_REG8(0x28a3), 0x0f },
	{ CCI_REG8(0x28a4), 0x0b },
	{ CCI_REG8(0x28a5), 0x09 },
	{ CCI_REG8(0x28a6), 0x07 },
	{ CCI_REG8(0x28a7), 0x06 },
	{ CCI_REG8(0x28a8), 0x06 },
	{ CCI_REG8(0x28a9), 0x07 },
	{ CCI_REG8(0x28aa), 0x09 },
	{ CCI_REG8(0x28ab), 0x0c },
	{ CCI_REG8(0x28ac), 0x10 },
	{ CCI_REG8(0x28ad), 0x15 },
	{ CCI_REG8(0x28ae), 0x1b },
	{ CCI_REG8(0x28af), 0x26 },
	{ CCI_REG8(0x28b0), 0x29 },
	{ CCI_REG8(0x28b1), 0x1e },
	{ CCI_REG8(0x28b2), 0x19 },
	{ CCI_REG8(0x28b3), 0x14 },
	{ CCI_REG8(0x28b4), 0x11 },
	{ CCI_REG8(0x28b5), 0x0e },
	{ CCI_REG8(0x28b6), 0x0c },
	{ CCI_REG8(0x28b7), 0x0b },
	{ CCI_REG8(0x28b8), 0x0b },
	{ CCI_REG8(0x28b9), 0x0c },
	{ CCI_REG8(0x28ba), 0x0e },
	{ CCI_REG8(0x28bb), 0x11 },
	{ CCI_REG8(0x28bc), 0x16 },
	{ CCI_REG8(0x28bd), 0x1b },
	{ CCI_REG8(0x28be), 0x20 },
	{ CCI_REG8(0x28bf), 0x2d },
	{ CCI_REG8(0x28c0), 0x30 },
	{ CCI_REG8(0x28c1), 0x26 },
	{ CCI_REG8(0x28c2), 0x21 },
	{ CCI_REG8(0x28c3), 0x1b },
	{ CCI_REG8(0x28c4), 0x18 },
	{ CCI_REG8(0x28c5), 0x15 },
	{ CCI_REG8(0x28c6), 0x13 },
	{ CCI_REG8(0x28c7), 0x12 },
	{ CCI_REG8(0x28c8), 0x12 },
	{ CCI_REG8(0x28c9), 0x13 },
	{ CCI_REG8(0x28ca), 0x16 },
	{ CCI_REG8(0x28cb), 0x18 },
	{ CCI_REG8(0x28cc), 0x1d },
	{ CCI_REG8(0x28cd), 0x23 },
	{ CCI_REG8(0x28ce), 0x28 },
	{ CCI_REG8(0x28cf), 0x33 },
	{ CCI_REG8(0x28d0), 0x3c },
	{ CCI_REG8(0x28d1), 0x2f },
	{ CCI_REG8(0x28d2), 0x2a },
	{ CCI_REG8(0x28d3), 0x26 },
	{ CCI_REG8(0x28d4), 0x22 },
	{ CCI_REG8(0x28d5), 0x1e },
	{ CCI_REG8(0x28d6), 0x1c },
	{ CCI_REG8(0x28d7), 0x1c },
	{ CCI_REG8(0x28d8), 0x1c },
	{ CCI_REG8(0x28d9), 0x1d },
	{ CCI_REG8(0x28da), 0x1f },
	{ CCI_REG8(0x28db), 0x22 },
	{ CCI_REG8(0x28dc), 0x27 },
	{ CCI_REG8(0x28dd), 0x2c },
	{ CCI_REG8(0x28de), 0x31 },
	{ CCI_REG8(0x28df), 0x40 },
	{ CCI_REG8(0x28e0), 0x4a },
	{ CCI_REG8(0x28e1), 0x3a },
	{ CCI_REG8(0x28e2), 0x34 },
	{ CCI_REG8(0x28e3), 0x2f },
	{ CCI_REG8(0x28e4), 0x2c },
	{ CCI_REG8(0x28e5), 0x28 },
	{ CCI_REG8(0x28e6), 0x27 },
	{ CCI_REG8(0x28e7), 0x26 },
	{ CCI_REG8(0x28e8), 0x27 },
	{ CCI_REG8(0x28e9), 0x27 },
	{ CCI_REG8(0x28ea), 0x29 },
	{ CCI_REG8(0x28eb), 0x2d },
	{ CCI_REG8(0x28ec), 0x31 },
	{ CCI_REG8(0x28ed), 0x37 },
	{ CCI_REG8(0x28ee), 0x3d },
	{ CCI_REG8(0x28ef), 0x4e },
	{ CCI_REG8(0x28f0), 0x5c },
	{ CCI_REG8(0x28f1), 0x4d },
	{ CCI_REG8(0x28f2), 0x46 },
	{ CCI_REG8(0x28f3), 0x3d },
	{ CCI_REG8(0x28f4), 0x3a },
	{ CCI_REG8(0x28f5), 0x36 },
	{ CCI_REG8(0x28f6), 0x35 },
	{ CCI_REG8(0x28f7), 0x33 },
	{ CCI_REG8(0x28f8), 0x34 },
	{ CCI_REG8(0x28f9), 0x35 },
	{ CCI_REG8(0x28fa), 0x37 },
	{ CCI_REG8(0x28fb), 0x3a },
	{ CCI_REG8(0x28fc), 0x40 },
	{ CCI_REG8(0x28fd), 0x48 },
	{ CCI_REG8(0x28fe), 0x50 },
	{ CCI_REG8(0x28ff), 0x64 },
	{ CCI_REG8(0x2900), 0x74 },
	{ CCI_REG8(0x2901), 0x7d },
	{ CCI_REG8(0x2902), 0x7c },
	{ CCI_REG8(0x2903), 0x7b },
	{ CCI_REG8(0x2904), 0x7c },
	{ CCI_REG8(0x2905), 0x7b },
	{ CCI_REG8(0x2906), 0x7b },
	{ CCI_REG8(0x2907), 0x79 },
	{ CCI_REG8(0x2908), 0x7c },
	{ CCI_REG8(0x2909), 0x7a },
	{ CCI_REG8(0x290a), 0x79 },
	{ CCI_REG8(0x290b), 0x7b },
	{ CCI_REG8(0x290c), 0x7a },
	{ CCI_REG8(0x290d), 0x7b },
	{ CCI_REG8(0x290e), 0x79 },
	{ CCI_REG8(0x290f), 0x7d },
	{ CCI_REG8(0x2910), 0x7f },
	{ CCI_REG8(0x2911), 0x7d },
	{ CCI_REG8(0x2912), 0x7d },
	{ CCI_REG8(0x2913), 0x7d },
	{ CCI_REG8(0x2914), 0x7c },
	{ CCI_REG8(0x2915), 0x7c },
	{ CCI_REG8(0x2916), 0x7c },
	{ CCI_REG8(0x2917), 0x7c },
	{ CCI_REG8(0x2918), 0x7b },
	{ CCI_REG8(0x2919), 0x7c },
	{ CCI_REG8(0x291a), 0x7c },
	{ CCI_REG8(0x291b), 0x7d },
	{ CCI_REG8(0x291c), 0x7d },
	{ CCI_REG8(0x291d), 0x7c },
	{ CCI_REG8(0x291e), 0x7d },
	{ CCI_REG8(0x291f), 0x7c },
	{ CCI_REG8(0x2920), 0x7e },
	{ CCI_REG8(0x2921), 0x7d },
	{ CCI_REG8(0x2922), 0x7c },
	{ CCI_REG8(0x2923), 0x7d },
	{ CCI_REG8(0x2924), 0x7d },
	{ CCI_REG8(0x2925), 0x7d },
	{ CCI_REG8(0x2926), 0x7d },
	{ CCI_REG8(0x2927), 0x7c },
	{ CCI_REG8(0x2928), 0x7d },
	{ CCI_REG8(0x2929), 0x7d },
	{ CCI_REG8(0x292a), 0x7d },
	{ CCI_REG8(0x292b), 0x7d },
	{ CCI_REG8(0x292c), 0x7d },
	{ CCI_REG8(0x292d), 0x7d },
	{ CCI_REG8(0x292e), 0x7d },
	{ CCI_REG8(0x292f), 0x7f },
	{ CCI_REG8(0x2930), 0x80 },
	{ CCI_REG8(0x2931), 0x7d },
	{ CCI_REG8(0x2932), 0x7c },
	{ CCI_REG8(0x2933), 0x7d },
	{ CCI_REG8(0x2934), 0x7d },
	{ CCI_REG8(0x2935), 0x7e },
	{ CCI_REG8(0x2936), 0x7e },
	{ CCI_REG8(0x2937), 0x7e },
	{ CCI_REG8(0x2938), 0x7e },
	{ CCI_REG8(0x2939), 0x7e },
	{ CCI_REG8(0x293a), 0x7e },
	{ CCI_REG8(0x293b), 0x7e },
	{ CCI_REG8(0x293c), 0x7d },
	{ CCI_REG8(0x293d), 0x7d },
	{ CCI_REG8(0x293e), 0x7d },
	{ CCI_REG8(0x293f), 0x80 },
	{ CCI_REG8(0x2940), 0x80 },
	{ CCI_REG8(0x2941), 0x7d },
	{ CCI_REG8(0x2942), 0x7d },
	{ CCI_REG8(0x2943), 0x7d },
	{ CCI_REG8(0x2944), 0x7f },
	{ CCI_REG8(0x2945), 0x7f },
	{ CCI_REG8(0x2946), 0x80 },
	{ CCI_REG8(0x2947), 0x80 },
	{ CCI_REG8(0x2948), 0x80 },
	{ CCI_REG8(0x2949), 0x80 },
	{ CCI_REG8(0x294a), 0x7f },
	{ CCI_REG8(0x294b), 0x7f },
	{ CCI_REG8(0x294c), 0x7e },
	{ CCI_REG8(0x294d), 0x7e },
	{ CCI_REG8(0x294e), 0x7e },
	{ CCI_REG8(0x294f), 0x80 },
	{ CCI_REG8(0x2950), 0x7e },
	{ CCI_REG8(0x2951), 0x7d },
	{ CCI_REG8(0x2952), 0x7d },
	{ CCI_REG8(0x2953), 0x7e },
	{ CCI_REG8(0x2954), 0x7f },
	{ CCI_REG8(0x2955), 0x80 },
	{ CCI_REG8(0x2956), 0x81 },
	{ CCI_REG8(0x2957), 0x81 },
	{ CCI_REG8(0x2958), 0x81 },
	{ CCI_REG8(0x2959), 0x81 },
	{ CCI_REG8(0x295a), 0x81 },
	{ CCI_REG8(0x295b), 0x80 },
	{ CCI_REG8(0x295c), 0x7f },
	{ CCI_REG8(0x295d), 0x7e },
	{ CCI_REG8(0x295e), 0x7e },
	{ CCI_REG8(0x295f), 0x81 },
	{ CCI_REG8(0x2960), 0x80 },
	{ CCI_REG8(0x2961), 0x7c },
	{ CCI_REG8(0x2962), 0x7c },
	{ CCI_REG8(0x2963), 0x7e },
	{ CCI_REG8(0x2964), 0x7f },
	{ CCI_REG8(0x2965), 0x80 },
	{ CCI_REG8(0x2966), 0x81 },
	{ CCI_REG8(0x2967), 0x81 },
	{ CCI_REG8(0x2968), 0x81 },
	{ CCI_REG8(0x2969), 0x82 },
	{ CCI_REG8(0x296a), 0x81 },
	{ CCI_REG8(0x296b), 0x81 },
	{ CCI_REG8(0x296c), 0x80 },
	{ CCI_REG8(0x296d), 0x7e },
	{ CCI_REG8(0x296e), 0x7e },
	{ CCI_REG8(0x296f), 0x80 },
	{ CCI_REG8(0x2970), 0x7e },
	{ CCI_REG8(0x2971), 0x7c },
	{ CCI_REG8(0x2972), 0x7c },
	{ CCI_REG8(0x2973), 0x7e },
	{ CCI_REG8(0x2974), 0x7f },
	{ CCI_REG8(0x2975), 0x80 },
	{ CCI_REG8(0x2976), 0x81 },
	{ CCI_REG8(0x2977), 0x80 },
	{ CCI_REG8(0x2978), 0x81 },
	{ CCI_REG8(0x2979), 0x81 },
	{ CCI_REG8(0x297a), 0x81 },
	{ CCI_REG8(0x297b), 0x81 },
	{ CCI_REG8(0x297c), 0x80 },
	{ CCI_REG8(0x297d), 0x7e },
	{ CCI_REG8(0x297e), 0x7e },
	{ CCI_REG8(0x297f), 0x81 },
	{ CCI_REG8(0x2980), 0x7f },
	{ CCI_REG8(0x2981), 0x7b },
	{ CCI_REG8(0x2982), 0x7c },
	{ CCI_REG8(0x2983), 0x7d },
	{ CCI_REG8(0x2984), 0x7f },
	{ CCI_REG8(0x2985), 0x80 },
	{ CCI_REG8(0x2986), 0x81 },
	{ CCI_REG8(0x2987), 0x81 },
	{ CCI_REG8(0x2988), 0x81 },
	{ CCI_REG8(0x2989), 0x81 },
	{ CCI_REG8(0x298a), 0x81 },
	{ CCI_REG8(0x298b), 0x81 },
	{ CCI_REG8(0x298c), 0x80 },
	{ CCI_REG8(0x298d), 0x7e },
	{ CCI_REG8(0x298e), 0x7e },
	{ CCI_REG8(0x298f), 0x81 },
	{ CCI_REG8(0x2990), 0x7e },
	{ CCI_REG8(0x2991), 0x7c },
	{ CCI_REG8(0x2992), 0x7c },
	{ CCI_REG8(0x2993), 0x7d },
	{ CCI_REG8(0x2994), 0x7f },
	{ CCI_REG8(0x2995), 0x7f },
	{ CCI_REG8(0x2996), 0x80 },
	{ CCI_REG8(0x2997), 0x81 },
	{ CCI_REG8(0x2998), 0x81 },
	{ CCI_REG8(0x2999), 0x81 },
	{ CCI_REG8(0x299a), 0x81 },
	{ CCI_REG8(0x299b), 0x80 },
	{ CCI_REG8(0x299c), 0x80 },
	{ CCI_REG8(0x299d), 0x7e },
	{ CCI_REG8(0x299e), 0x7f },
	{ CCI_REG8(0x299f), 0x81 },
	{ CCI_REG8(0x29a0), 0x81 },
	{ CCI_REG8(0x29a1), 0x7b },
	{ CCI_REG8(0x29a2), 0x7c },
	{ CCI_REG8(0x29a3), 0x7d },
	{ CCI_REG8(0x29a4), 0x7e },
	{ CCI_REG8(0x29a5), 0x7e },
	{ CCI_REG8(0x29a6), 0x7f },
	{ CCI_REG8(0x29a7), 0x80 },
	{ CCI_REG8(0x29a8), 0x80 },
	{ CCI_REG8(0x29a9), 0x80 },
	{ CCI_REG8(0x29aa), 0x80 },
	{ CCI_REG8(0x29ab), 0x80 },
	{ CCI_REG8(0x29ac), 0x7f },
	{ CCI_REG8(0x29ad), 0x7e },
	{ CCI_REG8(0x29ae), 0x7e },
	{ CCI_REG8(0x29af), 0x81 },
	{ CCI_REG8(0x29b0), 0x7e },
	{ CCI_REG8(0x29b1), 0x7c },
	{ CCI_REG8(0x29b2), 0x7b },
	{ CCI_REG8(0x29b3), 0x7c },
	{ CCI_REG8(0x29b4), 0x7d },
	{ CCI_REG8(0x29b5), 0x7d },
	{ CCI_REG8(0x29b6), 0x7d },
	{ CCI_REG8(0x29b7), 0x7e },
	{ CCI_REG8(0x29b8), 0x7e },
	{ CCI_REG8(0x29b9), 0x7f },
	{ CCI_REG8(0x29ba), 0x7e },
	{ CCI_REG8(0x29bb), 0x7e },
	{ CCI_REG8(0x29bc), 0x7e },
	{ CCI_REG8(0x29bd), 0x7d },
	{ CCI_REG8(0x29be), 0x7e },
	{ CCI_REG8(0x29bf), 0x81 },
	{ CCI_REG8(0x29c0), 0x81 },
	{ CCI_REG8(0x29c1), 0x7c },
	{ CCI_REG8(0x29c2), 0x7c },
	{ CCI_REG8(0x29c3), 0x7c },
	{ CCI_REG8(0x29c4), 0x7c },
	{ CCI_REG8(0x29c5), 0x7c },
	{ CCI_REG8(0x29c6), 0x7c },
	{ CCI_REG8(0x29c7), 0x7c },
	{ CCI_REG8(0x29c8), 0x7d },
	{ CCI_REG8(0x29c9), 0x7d },
	{ CCI_REG8(0x29ca), 0x7d },
	{ CCI_REG8(0x29cb), 0x7d },
	{ CCI_REG8(0x29cc), 0x7d },
	{ CCI_REG8(0x29cd), 0x7d },
	{ CCI_REG8(0x29ce), 0x7e },
	{ CCI_REG8(0x29cf), 0x82 },
	{ CCI_REG8(0x29d0), 0x80 },
	{ CCI_REG8(0x29d1), 0x7d },
	{ CCI_REG8(0x29d2), 0x7c },
	{ CCI_REG8(0x29d3), 0x7c },
	{ CCI_REG8(0x29d4), 0x7c },
	{ CCI_REG8(0x29d5), 0x7c },
	{ CCI_REG8(0x29d6), 0x7c },
	{ CCI_REG8(0x29d7), 0x7c },
	{ CCI_REG8(0x29d8), 0x7c },
	{ CCI_REG8(0x29d9), 0x7d },
	{ CCI_REG8(0x29da), 0x7d },
	{ CCI_REG8(0x29db), 0x7e },
	{ CCI_REG8(0x29dc), 0x7e },
	{ CCI_REG8(0x29dd), 0x7e },
	{ CCI_REG8(0x29de), 0x7f },
	{ CCI_REG8(0x29df), 0x81 },
	{ CCI_REG8(0x29e0), 0x82 },
	{ CCI_REG8(0x29e1), 0x7d },
	{ CCI_REG8(0x29e2), 0x7b },
	{ CCI_REG8(0x29e3), 0x7c },
	{ CCI_REG8(0x29e4), 0x7b },
	{ CCI_REG8(0x29e5), 0x7b },
	{ CCI_REG8(0x29e6), 0x7b },
	{ CCI_REG8(0x29e7), 0x7a },
	{ CCI_REG8(0x29e8), 0x7a },
	{ CCI_REG8(0x29e9), 0x7b },
	{ CCI_REG8(0x29ea), 0x7c },
	{ CCI_REG8(0x29eb), 0x7c },
	{ CCI_REG8(0x29ec), 0x7d },
	{ CCI_REG8(0x29ed), 0x7d },
	{ CCI_REG8(0x29ee), 0x7f },
	{ CCI_REG8(0x29ef), 0x82 },
	{ CCI_REG8(0x29f0), 0x7e },
	{ CCI_REG8(0x29f1), 0x86 },
	{ CCI_REG8(0x29f2), 0x86 },
	{ CCI_REG8(0x29f3), 0x84 },
	{ CCI_REG8(0x29f4), 0x85 },
	{ CCI_REG8(0x29f5), 0x85 },
	{ CCI_REG8(0x29f6), 0x83 },
	{ CCI_REG8(0x29f7), 0x84 },
	{ CCI_REG8(0x29f8), 0x84 },
	{ CCI_REG8(0x29f9), 0x85 },
	{ CCI_REG8(0x29fa), 0x85 },
	{ CCI_REG8(0x29fb), 0x87 },
	{ CCI_REG8(0x29fc), 0x87 },
	{ CCI_REG8(0x29fd), 0x88 },
	{ CCI_REG8(0x29fe), 0x88 },
	{ CCI_REG8(0x29ff), 0x80 },
	{ CCI_REG8(0x2a00), 0x7f },
	{ CCI_REG8(0x2a01), 0x85 },
	{ CCI_REG8(0x2a02), 0x83 },
	{ CCI_REG8(0x2a03), 0x82 },
	{ CCI_REG8(0x2a04), 0x83 },
	{ CCI_REG8(0x2a05), 0x81 },
	{ CCI_REG8(0x2a06), 0x82 },
	{ CCI_REG8(0x2a07), 0x81 },
	{ CCI_REG8(0x2a08), 0x82 },
	{ CCI_REG8(0x2a09), 0x81 },
	{ CCI_REG8(0x2a0a), 0x83 },
	{ CCI_REG8(0x2a0b), 0x82 },
	{ CCI_REG8(0x2a0c), 0x83 },
	{ CCI_REG8(0x2a0d), 0x83 },
	{ CCI_REG8(0x2a0e), 0x83 },
	{ CCI_REG8(0x2a0f), 0x82 },
	{ CCI_REG8(0x2a10), 0x82 },
	{ CCI_REG8(0x2a11), 0x86 },
	{ CCI_REG8(0x2a12), 0x85 },
	{ CCI_REG8(0x2a13), 0x85 },
	{ CCI_REG8(0x2a14), 0x84 },
	{ CCI_REG8(0x2a15), 0x84 },
	{ CCI_REG8(0x2a16), 0x83 },
	{ CCI_REG8(0x2a17), 0x83 },
	{ CCI_REG8(0x2a18), 0x82 },
	{ CCI_REG8(0x2a19), 0x83 },
	{ CCI_REG8(0x2a1a), 0x83 },
	{ CCI_REG8(0x2a1b), 0x84 },
	{ CCI_REG8(0x2a1c), 0x84 },
	{ CCI_REG8(0x2a1d), 0x84 },
	{ CCI_REG8(0x2a1e), 0x86 },
	{ CCI_REG8(0x2a1f), 0x83 },
	{ CCI_REG8(0x2a20), 0x82 },
	{ CCI_REG8(0x2a21), 0x84 },
	{ CCI_REG8(0x2a22), 0x83 },
	{ CCI_REG8(0x2a23), 0x82 },
	{ CCI_REG8(0x2a24), 0x82 },
	{ CCI_REG8(0x2a25), 0x81 },
	{ CCI_REG8(0x2a26), 0x81 },
	{ CCI_REG8(0x2a27), 0x81 },
	{ CCI_REG8(0x2a28), 0x81 },
	{ CCI_REG8(0x2a29), 0x81 },
	{ CCI_REG8(0x2a2a), 0x81 },
	{ CCI_REG8(0x2a2b), 0x82 },
	{ CCI_REG8(0x2a2c), 0x82 },
	{ CCI_REG8(0x2a2d), 0x83 },
	{ CCI_REG8(0x2a2e), 0x84 },
	{ CCI_REG8(0x2a2f), 0x81 },
	{ CCI_REG8(0x2a30), 0x81 },
	{ CCI_REG8(0x2a31), 0x83 },
	{ CCI_REG8(0x2a32), 0x81 },
	{ CCI_REG8(0x2a33), 0x81 },
	{ CCI_REG8(0x2a34), 0x80 },
	{ CCI_REG8(0x2a35), 0x80 },
	{ CCI_REG8(0x2a36), 0x80 },
	{ CCI_REG8(0x2a37), 0x80 },
	{ CCI_REG8(0x2a38), 0x7f },
	{ CCI_REG8(0x2a39), 0x80 },
	{ CCI_REG8(0x2a3a), 0x80 },
	{ CCI_REG8(0x2a3b), 0x80 },
	{ CCI_REG8(0x2a3c), 0x80 },
	{ CCI_REG8(0x2a3d), 0x81 },
	{ CCI_REG8(0x2a3e), 0x83 },
	{ CCI_REG8(0x2a3f), 0x80 },
	{ CCI_REG8(0x2a40), 0x80 },
	{ CCI_REG8(0x2a41), 0x81 },
	{ CCI_REG8(0x2a42), 0x81 },
	{ CCI_REG8(0x2a43), 0x7f },
	{ CCI_REG8(0x2a44), 0x80 },
	{ CCI_REG8(0x2a45), 0x7f },
	{ CCI_REG8(0x2a46), 0x80 },
	{ CCI_REG8(0x2a47), 0x7f },
	{ CCI_REG8(0x2a48), 0x80 },
	{ CCI_REG8(0x2a49), 0x7f },
	{ CCI_REG8(0x2a4a), 0x80 },
	{ CCI_REG8(0x2a4b), 0x7f },
	{ CCI_REG8(0x2a4c), 0x80 },
	{ CCI_REG8(0x2a4d), 0x80 },
	{ CCI_REG8(0x2a4e), 0x82 },
	{ CCI_REG8(0x2a4f), 0x7f },
	{ CCI_REG8(0x2a50), 0x7f },
	{ CCI_REG8(0x2a51), 0x82 },
	{ CCI_REG8(0x2a52), 0x80 },
	{ CCI_REG8(0x2a53), 0x80 },
	{ CCI_REG8(0x2a54), 0x7f },
	{ CCI_REG8(0x2a55), 0x80 },
	{ CCI_REG8(0x2a56), 0x80 },
	{ CCI_REG8(0x2a57), 0x80 },
	{ CCI_REG8(0x2a58), 0x80 },
	{ CCI_REG8(0x2a59), 0x80 },
	{ CCI_REG8(0x2a5a), 0x80 },
	{ CCI_REG8(0x2a5b), 0x7f },
	{ CCI_REG8(0x2a5c), 0x7f },
	{ CCI_REG8(0x2a5d), 0x80 },
	{ CCI_REG8(0x2a5e), 0x81 },
	{ CCI_REG8(0x2a5f), 0x7f },
	{ CCI_REG8(0x2a60), 0x7f },
	{ CCI_REG8(0x2a61), 0x81 },
	{ CCI_REG8(0x2a62), 0x80 },
	{ CCI_REG8(0x2a63), 0x7f },
	{ CCI_REG8(0x2a64), 0x80 },
	{ CCI_REG8(0x2a65), 0x80 },
	{ CCI_REG8(0x2a66), 0x80 },
	{ CCI_REG8(0x2a67), 0x81 },
	{ CCI_REG8(0x2a68), 0x80 },
	{ CCI_REG8(0x2a69), 0x81 },
	{ CCI_REG8(0x2a6a), 0x80 },
	{ CCI_REG8(0x2a6b), 0x80 },
	{ CCI_REG8(0x2a6c), 0x80 },
	{ CCI_REG8(0x2a6d), 0x80 },
	{ CCI_REG8(0x2a6e), 0x81 },
	{ CCI_REG8(0x2a6f), 0x7e },
	{ CCI_REG8(0x2a70), 0x7e },
	{ CCI_REG8(0x2a71), 0x80 },
	{ CCI_REG8(0x2a72), 0x7f },
	{ CCI_REG8(0x2a73), 0x80 },
	{ CCI_REG8(0x2a74), 0x80 },
	{ CCI_REG8(0x2a75), 0x81 },
	{ CCI_REG8(0x2a76), 0x81 },
	{ CCI_REG8(0x2a77), 0x80 },
	{ CCI_REG8(0x2a78), 0x80 },
	{ CCI_REG8(0x2a79), 0x81 },
	{ CCI_REG8(0x2a7a), 0x80 },
	{ CCI_REG8(0x2a7b), 0x7f },
	{ CCI_REG8(0x2a7c), 0x7f },
	{ CCI_REG8(0x2a7d), 0x7f },
	{ CCI_REG8(0x2a7e), 0x81 },
	{ CCI_REG8(0x2a7f), 0x7e },
	{ CCI_REG8(0x2a80), 0x7e },
	{ CCI_REG8(0x2a81), 0x81 },
	{ CCI_REG8(0x2a82), 0x7f },
	{ CCI_REG8(0x2a83), 0x80 },
	{ CCI_REG8(0x2a84), 0x80 },
	{ CCI_REG8(0x2a85), 0x81 },
	{ CCI_REG8(0x2a86), 0x81 },
	{ CCI_REG8(0x2a87), 0x81 },
	{ CCI_REG8(0x2a88), 0x80 },
	{ CCI_REG8(0x2a89), 0x81 },
	{ CCI_REG8(0x2a8a), 0x80 },
	{ CCI_REG8(0x2a8b), 0x80 },
	{ CCI_REG8(0x2a8c), 0x7f },
	{ CCI_REG8(0x2a8d), 0x7f },
	{ CCI_REG8(0x2a8e), 0x80 },
	{ CCI_REG8(0x2a8f), 0x7e },
	{ CCI_REG8(0x2a90), 0x7f },
	{ CCI_REG8(0x2a91), 0x81 },
	{ CCI_REG8(0x2a92), 0x80 },
	{ CCI_REG8(0x2a93), 0x80 },
	{ CCI_REG8(0x2a94), 0x80 },
	{ CCI_REG8(0x2a95), 0x80 },
	{ CCI_REG8(0x2a96), 0x81 },
	{ CCI_REG8(0x2a97), 0x81 },
	{ CCI_REG8(0x2a98), 0x81 },
	{ CCI_REG8(0x2a99), 0x81 },
	{ CCI_REG8(0x2a9a), 0x81 },
	{ CCI_REG8(0x2a9b), 0x80 },
	{ CCI_REG8(0x2a9c), 0x80 },
	{ CCI_REG8(0x2a9d), 0x80 },
	{ CCI_REG8(0x2a9e), 0x81 },
	{ CCI_REG8(0x2a9f), 0x7e },
	{ CCI_REG8(0x2aa0), 0x7f },
	{ CCI_REG8(0x2aa1), 0x81 },
	{ CCI_REG8(0x2aa2), 0x80 },
	{ CCI_REG8(0x2aa3), 0x80 },
	{ CCI_REG8(0x2aa4), 0x80 },
	{ CCI_REG8(0x2aa5), 0x80 },
	{ CCI_REG8(0x2aa6), 0x80 },
	{ CCI_REG8(0x2aa7), 0x80 },
	{ CCI_REG8(0x2aa8), 0x80 },
	{ CCI_REG8(0x2aa9), 0x80 },
	{ CCI_REG8(0x2aaa), 0x80 },
	{ CCI_REG8(0x2aab), 0x80 },
	{ CCI_REG8(0x2aac), 0x7f },
	{ CCI_REG8(0x2aad), 0x80 },
	{ CCI_REG8(0x2aae), 0x81 },
	{ CCI_REG8(0x2aaf), 0x7e },
	{ CCI_REG8(0x2ab0), 0x80 },
	{ CCI_REG8(0x2ab1), 0x82 },
	{ CCI_REG8(0x2ab2), 0x81 },
	{ CCI_REG8(0x2ab3), 0x80 },
	{ CCI_REG8(0x2ab4), 0x80 },
	{ CCI_REG8(0x2ab5), 0x80 },
	{ CCI_REG8(0x2ab6), 0x7f },
	{ CCI_REG8(0x2ab7), 0x7f },
	{ CCI_REG8(0x2ab8), 0x7f },
	{ CCI_REG8(0x2ab9), 0x7f },
	{ CCI_REG8(0x2aba), 0x7f },
	{ CCI_REG8(0x2abb), 0x7f },
	{ CCI_REG8(0x2abc), 0x80 },
	{ CCI_REG8(0x2abd), 0x80 },
	{ CCI_REG8(0x2abe), 0x81 },
	{ CCI_REG8(0x2abf), 0x7f },
	{ CCI_REG8(0x2ac0), 0x81 },
};

static const struct cci_reg_sequence ov13880_4096x3072_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x01 },
	{ CCI_REG8(0x0302), 0xf2 },
	{ CCI_REG8(0x030a), 0x01 },
	{ CCI_REG8(0x030b), 0x06 },
	{ CCI_REG8(0x030c), 0x02 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x0311), 0x01 },
	{ CCI_REG8(0x030f), 0x03 },
	{ CCI_REG8(0x3501), 0x0c },
	{ CCI_REG8(0x3502), 0xda },
	{ CCI_REG8(0x350b), 0x40 },
	{ CCI_REG8(0x3726), 0x00 },
	{ CCI_REG8(0x3727), 0x22 },
	{ CCI_REG8(0x3729), 0x00 },
	{ CCI_REG8(0x372f), 0x92 },
	{ CCI_REG8(0x3760), 0x92 },
	{ CCI_REG8(0x37a1), 0x02 },
	{ CCI_REG8(0x37a2), 0x04 },
	{ CCI_REG8(0x37a3), 0x23 },
	{ CCI_REG8(0x37a5), 0x96 },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0x20 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0xe0 },
	{ CCI_REG8(0x3804), 0x11 },
	{ CCI_REG8(0x3805), 0x3f },
	{ CCI_REG8(0x3806), 0x0c },
	{ CCI_REG8(0x3807), 0xef },
	{ CCI_REG8(0x3808), 0x10 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x0c },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x15 },
	{ CCI_REG8(0x380d), 0xd0 },
	{ CCI_REG8(0x380e), 0x0e },
	{ CCI_REG8(0x380f), 0x70 },
	{ CCI_REG8(0x3811), 0x10 },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x80 },
	{ CCI_REG8(0x3821), 0x04 },
	{ CCI_REG8(0x3836), 0x14 },
	{ CCI_REG8(0x3841), 0x04 },
	{ CCI_REG8(0x4006), 0x00 },
	{ CCI_REG8(0x4007), 0x00 },
	{ CCI_REG8(0x4009), 0x0f },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0f },
	{ CCI_REG8(0x4501), 0x38 },
	{ CCI_REG8(0x4837), 0x10 },
	{ CCI_REG8(0x5201), 0x71 },
	{ CCI_REG8(0x5203), 0x10 },
	{ CCI_REG8(0x5205), 0x90 },
	{ CCI_REG8(0x5500), 0x00 },
	{ CCI_REG8(0x5501), 0x00 },
	{ CCI_REG8(0x5502), 0x00 },
	{ CCI_REG8(0x5503), 0x00 },
	{ CCI_REG8(0x5508), 0x20 },
	{ CCI_REG8(0x5509), 0x00 },
	{ CCI_REG8(0x550a), 0x20 },
	{ CCI_REG8(0x550b), 0x00 },
	{ CCI_REG8(0x5510), 0x00 },
	{ CCI_REG8(0x5511), 0x00 },
	{ CCI_REG8(0x5512), 0x00 },
	{ CCI_REG8(0x5513), 0x00 },
	{ CCI_REG8(0x5518), 0x20 },
	{ CCI_REG8(0x5519), 0x00 },
	{ CCI_REG8(0x551a), 0x20 },
	{ CCI_REG8(0x551b), 0x00 },
	{ CCI_REG8(0x5520), 0x00 },
	{ CCI_REG8(0x5521), 0x00 },
	{ CCI_REG8(0x5522), 0x00 },
	{ CCI_REG8(0x5523), 0x00 },
	{ CCI_REG8(0x5528), 0x00 },
	{ CCI_REG8(0x5529), 0x20 },
	{ CCI_REG8(0x552a), 0x00 },
	{ CCI_REG8(0x552b), 0x20 },
	{ CCI_REG8(0x5530), 0x00 },
	{ CCI_REG8(0x5531), 0x00 },
	{ CCI_REG8(0x5532), 0x00 },
	{ CCI_REG8(0x5533), 0x00 },
	{ CCI_REG8(0x5538), 0x00 },
	{ CCI_REG8(0x5539), 0x20 },
	{ CCI_REG8(0x553a), 0x00 },
	{ CCI_REG8(0x553b), 0x20 },
	{ CCI_REG8(0x5540), 0x00 },
	{ CCI_REG8(0x5541), 0x00 },
	{ CCI_REG8(0x5542), 0x00 },
	{ CCI_REG8(0x5543), 0x00 },
	{ CCI_REG8(0x5548), 0x20 },
	{ CCI_REG8(0x5549), 0x00 },
	{ CCI_REG8(0x554a), 0x20 },
	{ CCI_REG8(0x554b), 0x00 },
	{ CCI_REG8(0x5550), 0x00 },
	{ CCI_REG8(0x5551), 0x00 },
	{ CCI_REG8(0x5552), 0x00 },
	{ CCI_REG8(0x5553), 0x00 },
	{ CCI_REG8(0x5558), 0x20 },
	{ CCI_REG8(0x5559), 0x00 },
	{ CCI_REG8(0x555a), 0x20 },
	{ CCI_REG8(0x555b), 0x00 },
	{ CCI_REG8(0x5560), 0x00 },
	{ CCI_REG8(0x5561), 0x00 },
	{ CCI_REG8(0x5562), 0x00 },
	{ CCI_REG8(0x5563), 0x00 },
	{ CCI_REG8(0x5568), 0x00 },
	{ CCI_REG8(0x5569), 0x20 },
	{ CCI_REG8(0x556a), 0x00 },
	{ CCI_REG8(0x556b), 0x20 },
	{ CCI_REG8(0x5570), 0x00 },
	{ CCI_REG8(0x5571), 0x00 },
	{ CCI_REG8(0x5572), 0x00 },
	{ CCI_REG8(0x5573), 0x00 },
	{ CCI_REG8(0x5578), 0x00 },
	{ CCI_REG8(0x5579), 0x20 },
	{ CCI_REG8(0x557a), 0x00 },
	{ CCI_REG8(0x557b), 0x20 },
	{ CCI_REG8(0x5580), 0x00 },
	{ CCI_REG8(0x5581), 0x00 },
	{ CCI_REG8(0x5582), 0x00 },
	{ CCI_REG8(0x5583), 0x00 },
	{ CCI_REG8(0x5588), 0x20 },
	{ CCI_REG8(0x5589), 0x00 },
	{ CCI_REG8(0x558a), 0x20 },
	{ CCI_REG8(0x558b), 0x00 },
	{ CCI_REG8(0x5590), 0x00 },
	{ CCI_REG8(0x5591), 0x00 },
	{ CCI_REG8(0x5592), 0x00 },
	{ CCI_REG8(0x5593), 0x00 },
	{ CCI_REG8(0x5598), 0x20 },
	{ CCI_REG8(0x5599), 0x00 },
	{ CCI_REG8(0x559a), 0x20 },
	{ CCI_REG8(0x559b), 0x00 },
	{ CCI_REG8(0x55a0), 0x00 },
	{ CCI_REG8(0x55a1), 0x00 },
	{ CCI_REG8(0x55a2), 0x00 },
	{ CCI_REG8(0x55a3), 0x00 },
	{ CCI_REG8(0x55a8), 0x00 },
	{ CCI_REG8(0x55a9), 0x20 },
	{ CCI_REG8(0x55aa), 0x00 },
	{ CCI_REG8(0x55ab), 0x20 },
	{ CCI_REG8(0x55b0), 0x00 },
	{ CCI_REG8(0x55b1), 0x00 },
	{ CCI_REG8(0x55b2), 0x00 },
	{ CCI_REG8(0x55b3), 0x00 },
	{ CCI_REG8(0x55b8), 0x00 },
	{ CCI_REG8(0x55b9), 0x20 },
	{ CCI_REG8(0x55ba), 0x00 },
	{ CCI_REG8(0x55bb), 0x20 },
	{ CCI_REG8(0x55c0), 0x00 },
	{ CCI_REG8(0x55c1), 0x00 },
	{ CCI_REG8(0x55c2), 0x00 },
	{ CCI_REG8(0x55c3), 0x00 },
	{ CCI_REG8(0x55c8), 0x20 },
	{ CCI_REG8(0x55c9), 0x00 },
	{ CCI_REG8(0x55ca), 0x20 },
	{ CCI_REG8(0x55cb), 0x00 },
	{ CCI_REG8(0x55d0), 0x00 },
	{ CCI_REG8(0x55d1), 0x00 },
	{ CCI_REG8(0x55d2), 0x00 },
	{ CCI_REG8(0x55d3), 0x00 },
	{ CCI_REG8(0x55d8), 0x20 },
	{ CCI_REG8(0x55d9), 0x00 },
	{ CCI_REG8(0x55da), 0x20 },
	{ CCI_REG8(0x55db), 0x00 },
	{ CCI_REG8(0x55e0), 0x00 },
	{ CCI_REG8(0x55e1), 0x00 },
	{ CCI_REG8(0x55e2), 0x00 },
	{ CCI_REG8(0x55e3), 0x00 },
	{ CCI_REG8(0x55e8), 0x00 },
	{ CCI_REG8(0x55e9), 0x20 },
	{ CCI_REG8(0x55ea), 0x00 },
	{ CCI_REG8(0x55eb), 0x20 },
	{ CCI_REG8(0x55f0), 0x00 },
	{ CCI_REG8(0x55f1), 0x00 },
	{ CCI_REG8(0x55f2), 0x00 },
	{ CCI_REG8(0x55f3), 0x00 },
	{ CCI_REG8(0x55f8), 0x00 },
	{ CCI_REG8(0x55f9), 0x20 },
	{ CCI_REG8(0x55fa), 0x00 },
	{ CCI_REG8(0x55fb), 0x20 },
	{ CCI_REG8(0x5690), 0x00 },
	{ CCI_REG8(0x5691), 0xe0 },
	{ CCI_REG8(0x5692), 0x00 },
	{ CCI_REG8(0x5693), 0xc0 },
	{ CCI_REG8(0x5d24), 0x00 },
	{ CCI_REG8(0x5d25), 0xe0 },
	{ CCI_REG8(0x5d26), 0x00 },
	{ CCI_REG8(0x5d27), 0xc0 },
	{ CCI_REG8(0x5d3a), 0x58 },
	{ CCI_REG8(0x5001), 0x4e },
	{ CCI_REG8(0x3018), 0xda },
	{ CCI_REG8(0x366c), 0x10 },
	{ CCI_REG8(0x3641), 0x01 },
	{ CCI_REG8(0x5d29), 0x80 },
	{ CCI_REG8(0x3820), 0x80 },
	{ CCI_REG8(0x3821), 0x04 },
	{ CCI_REG8(0x4000), 0x17 },
};

static const struct cci_reg_sequence ov13880_3840x2160_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x01 },
	{ CCI_REG8(0x0302), 0xf2 },
	{ CCI_REG8(0x030a), 0x01 },
	{ CCI_REG8(0x030b), 0x00 },
	{ CCI_REG8(0x030c), 0x00 },
	{ CCI_REG8(0x030d), 0x40 },
	{ CCI_REG8(0x0311), 0x01 },
	{ CCI_REG8(0x030f), 0x03 },
	{ CCI_REG8(0x3501), 0x09 },
	{ CCI_REG8(0x3502), 0xa0 },
	{ CCI_REG8(0x350b), 0x40 },
	{ CCI_REG8(0x3726), 0x00 },
	{ CCI_REG8(0x3727), 0x22 },
	{ CCI_REG8(0x3729), 0x00 },
	{ CCI_REG8(0x372f), 0x92 },
	{ CCI_REG8(0x3760), 0x92 },
	{ CCI_REG8(0x37a1), 0x02 },
	{ CCI_REG8(0x37a2), 0x04 },
	{ CCI_REG8(0x37a3), 0x23 },
	{ CCI_REG8(0x37a5), 0x96 },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0xa0 },
	{ CCI_REG8(0x3802), 0x02 },
	{ CCI_REG8(0x3803), 0xa0 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0xbf },
	{ CCI_REG8(0x3806), 0x0b },
	{ CCI_REG8(0x3807), 0x1f },
	{ CCI_REG8(0x3808), 0x0f },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x08 },
	{ CCI_REG8(0x380b), 0x70 },
	{ CCI_REG8(0x380c), 0x14 },
	{ CCI_REG8(0x380d), 0x28 },
	{ CCI_REG8(0x380e), 0x09 },
	{ CCI_REG8(0x380f), 0xb0 },
	{ CCI_REG8(0x3811), 0x10 },
	{ CCI_REG8(0x3813), 0x08 },
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ CCI_REG8(0x3820), 0x80 },
	{ CCI_REG8(0x3821), 0x04 },
	{ CCI_REG8(0x3836), 0x14 },
	{ CCI_REG8(0x3841), 0x04 },
	{ CCI_REG8(0x4006), 0x00 },
	{ CCI_REG8(0x4007), 0x00 },
	{ CCI_REG8(0x4009), 0x0f },
	{ CCI_REG8(0x4050), 0x04 },
	{ CCI_REG8(0x4051), 0x0f },
	{ CCI_REG8(0x4501), 0x38 },
	{ CCI_REG8(0x4837), 0x10 },
	{ CCI_REG8(0x5201), 0x71 },
	{ CCI_REG8(0x5203), 0x10 },
	{ CCI_REG8(0x5205), 0x90 },
	{ CCI_REG8(0x5500), 0x00 },
	{ CCI_REG8(0x5501), 0x00 },
	{ CCI_REG8(0x5502), 0x00 },
	{ CCI_REG8(0x5503), 0x00 },
	{ CCI_REG8(0x5508), 0x20 },
	{ CCI_REG8(0x5509), 0x00 },
	{ CCI_REG8(0x550a), 0x20 },
	{ CCI_REG8(0x550b), 0x00 },
	{ CCI_REG8(0x5510), 0x00 },
	{ CCI_REG8(0x5511), 0x00 },
	{ CCI_REG8(0x5512), 0x00 },
	{ CCI_REG8(0x5513), 0x00 },
	{ CCI_REG8(0x5518), 0x20 },
	{ CCI_REG8(0x5519), 0x00 },
	{ CCI_REG8(0x551a), 0x20 },
	{ CCI_REG8(0x551b), 0x00 },
	{ CCI_REG8(0x5520), 0x00 },
	{ CCI_REG8(0x5521), 0x00 },
	{ CCI_REG8(0x5522), 0x00 },
	{ CCI_REG8(0x5523), 0x00 },
	{ CCI_REG8(0x5528), 0x00 },
	{ CCI_REG8(0x5529), 0x20 },
	{ CCI_REG8(0x552a), 0x00 },
	{ CCI_REG8(0x552b), 0x20 },
	{ CCI_REG8(0x5530), 0x00 },
	{ CCI_REG8(0x5531), 0x00 },
	{ CCI_REG8(0x5532), 0x00 },
	{ CCI_REG8(0x5533), 0x00 },
	{ CCI_REG8(0x5538), 0x00 },
	{ CCI_REG8(0x5539), 0x20 },
	{ CCI_REG8(0x553a), 0x00 },
	{ CCI_REG8(0x553b), 0x20 },
	{ CCI_REG8(0x5540), 0x00 },
	{ CCI_REG8(0x5541), 0x00 },
	{ CCI_REG8(0x5542), 0x00 },
	{ CCI_REG8(0x5543), 0x00 },
	{ CCI_REG8(0x5548), 0x20 },
	{ CCI_REG8(0x5549), 0x00 },
	{ CCI_REG8(0x554a), 0x20 },
	{ CCI_REG8(0x554b), 0x00 },
	{ CCI_REG8(0x5550), 0x00 },
	{ CCI_REG8(0x5551), 0x00 },
	{ CCI_REG8(0x5552), 0x00 },
	{ CCI_REG8(0x5553), 0x00 },
	{ CCI_REG8(0x5558), 0x20 },
	{ CCI_REG8(0x5559), 0x00 },
	{ CCI_REG8(0x555a), 0x20 },
	{ CCI_REG8(0x555b), 0x00 },
	{ CCI_REG8(0x5560), 0x00 },
	{ CCI_REG8(0x5561), 0x00 },
	{ CCI_REG8(0x5562), 0x00 },
	{ CCI_REG8(0x5563), 0x00 },
	{ CCI_REG8(0x5568), 0x00 },
	{ CCI_REG8(0x5569), 0x20 },
	{ CCI_REG8(0x556a), 0x00 },
	{ CCI_REG8(0x556b), 0x20 },
	{ CCI_REG8(0x5570), 0x00 },
	{ CCI_REG8(0x5571), 0x00 },
	{ CCI_REG8(0x5572), 0x00 },
	{ CCI_REG8(0x5573), 0x00 },
	{ CCI_REG8(0x5578), 0x00 },
	{ CCI_REG8(0x5579), 0x20 },
	{ CCI_REG8(0x557a), 0x00 },
	{ CCI_REG8(0x557b), 0x20 },
	{ CCI_REG8(0x5580), 0x00 },
	{ CCI_REG8(0x5581), 0x00 },
	{ CCI_REG8(0x5582), 0x00 },
	{ CCI_REG8(0x5583), 0x00 },
	{ CCI_REG8(0x5588), 0x20 },
	{ CCI_REG8(0x5589), 0x00 },
	{ CCI_REG8(0x558a), 0x20 },
	{ CCI_REG8(0x558b), 0x00 },
	{ CCI_REG8(0x5590), 0x00 },
	{ CCI_REG8(0x5591), 0x00 },
	{ CCI_REG8(0x5592), 0x00 },
	{ CCI_REG8(0x5593), 0x00 },
	{ CCI_REG8(0x5598), 0x20 },
	{ CCI_REG8(0x5599), 0x00 },
	{ CCI_REG8(0x559a), 0x20 },
	{ CCI_REG8(0x559b), 0x00 },
	{ CCI_REG8(0x55a0), 0x00 },
	{ CCI_REG8(0x55a1), 0x00 },
	{ CCI_REG8(0x55a2), 0x00 },
	{ CCI_REG8(0x55a3), 0x00 },
	{ CCI_REG8(0x55a8), 0x00 },
	{ CCI_REG8(0x55a9), 0x20 },
	{ CCI_REG8(0x55aa), 0x00 },
	{ CCI_REG8(0x55ab), 0x20 },
	{ CCI_REG8(0x55b0), 0x00 },
	{ CCI_REG8(0x55b1), 0x00 },
	{ CCI_REG8(0x55b2), 0x00 },
	{ CCI_REG8(0x55b3), 0x00 },
	{ CCI_REG8(0x55b8), 0x00 },
	{ CCI_REG8(0x55b9), 0x20 },
	{ CCI_REG8(0x55ba), 0x00 },
	{ CCI_REG8(0x55bb), 0x20 },
	{ CCI_REG8(0x55c0), 0x00 },
	{ CCI_REG8(0x55c1), 0x00 },
	{ CCI_REG8(0x55c2), 0x00 },
	{ CCI_REG8(0x55c3), 0x00 },
	{ CCI_REG8(0x55c8), 0x20 },
	{ CCI_REG8(0x55c9), 0x00 },
	{ CCI_REG8(0x55ca), 0x20 },
	{ CCI_REG8(0x55cb), 0x00 },
	{ CCI_REG8(0x55d0), 0x00 },
	{ CCI_REG8(0x55d1), 0x00 },
	{ CCI_REG8(0x55d2), 0x00 },
	{ CCI_REG8(0x55d3), 0x00 },
	{ CCI_REG8(0x55d8), 0x20 },
	{ CCI_REG8(0x55d9), 0x00 },
	{ CCI_REG8(0x55da), 0x20 },
	{ CCI_REG8(0x55db), 0x00 },
	{ CCI_REG8(0x55e0), 0x00 },
	{ CCI_REG8(0x55e1), 0x00 },
	{ CCI_REG8(0x55e2), 0x00 },
	{ CCI_REG8(0x55e3), 0x00 },
	{ CCI_REG8(0x55e8), 0x00 },
	{ CCI_REG8(0x55e9), 0x20 },
	{ CCI_REG8(0x55ea), 0x00 },
	{ CCI_REG8(0x55eb), 0x20 },
	{ CCI_REG8(0x55f0), 0x00 },
	{ CCI_REG8(0x55f1), 0x00 },
	{ CCI_REG8(0x55f2), 0x00 },
	{ CCI_REG8(0x55f3), 0x00 },
	{ CCI_REG8(0x55f8), 0x00 },
	{ CCI_REG8(0x55f9), 0x20 },
	{ CCI_REG8(0x55fa), 0x00 },
	{ CCI_REG8(0x55fb), 0x20 },
	{ CCI_REG8(0x5690), 0x00 },
	{ CCI_REG8(0x5691), 0xe0 },
	{ CCI_REG8(0x5692), 0x00 },
	{ CCI_REG8(0x5693), 0xc0 },
	{ CCI_REG8(0x5d24), 0x00 },
	{ CCI_REG8(0x5d25), 0xe0 },
	{ CCI_REG8(0x5d26), 0x00 },
	{ CCI_REG8(0x5d27), 0xc0 },
	{ CCI_REG8(0x5d3a), 0x58 },
	{ CCI_REG8(0x5001), 0x4a },
	{ CCI_REG8(0x3018), 0x5a },
	{ CCI_REG8(0x366c), 0x00 },
	{ CCI_REG8(0x3641), 0x00 },
	{ CCI_REG8(0x5d29), 0x00 },
	{ CCI_REG8(0x3820), 0x80 },
	{ CCI_REG8(0x3821), 0x04 },
	{ CCI_REG8(0x4000), 0x17 },
};

static const struct cci_reg_sequence ov13880_2048x1536_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x01 },
	{ CCI_REG8(0x0302), 0x80 },
	{ CCI_REG8(0x030a), 0x01 },
	{ CCI_REG8(0x030b), 0x00 },
	{ CCI_REG8(0x030c), 0x00 },
	{ CCI_REG8(0x030d), 0x48 },
	{ CCI_REG8(0x0311), 0x01 },
	{ CCI_REG8(0x030f), 0x05 },
	{ CCI_REG8(0x3501), 0x07 },
	{ CCI_REG8(0x3502), 0x70 },
	{ CCI_REG8(0x350b), 0x40 },
	{ CCI_REG8(0x3726), 0x22 },
	{ CCI_REG8(0x3727), 0x44 },
	{ CCI_REG8(0x3729), 0x22 },
	{ CCI_REG8(0x372f), 0x89 },
	{ CCI_REG8(0x3760), 0x90 },
	{ CCI_REG8(0x37a1), 0x00 },
	{ CCI_REG8(0x37a2), 0x00 },
	{ CCI_REG8(0x37a3), 0x42 },
	{ CCI_REG8(0x37a5), 0xaa },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3803), 0xd0 },
	{ CCI_REG8(0x3804), 0x11 },
	{ CCI_REG8(0x3805), 0x5f },
	{ CCI_REG8(0x3806), 0x0c },
	{ CCI_REG8(0x3807), 0xff },
	{ CCI_REG8(0x3808), 0x08 },
	{ CCI_REG8(0x3809), 0x00 },
	{ CCI_REG8(0x380a), 0x06 },
	{ CCI_REG8(0x380b), 0x00 },
	{ CCI_REG8(0x380c), 0x13 },
	{ CCI_REG8(0x380d), 0xa0 },
	{ CCI_REG8(0x380e), 0x07 },
	{ CCI_REG8(0x380f), 0x76 },
	{ CCI_REG8(0x3811), 0x08 },
	{ CCI_REG8(0x3813), 0x04 },
	{ CCI_REG8(0x3814), 0x31 },
	{ CCI_REG8(0x3815), 0x31 },
	{ CCI_REG8(0x3820), 0x81 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x3836), 0x0c },
	{ CCI_REG8(0x3841), 0x02 },
	{ CCI_REG8(0x4006), 0x01 },
	{ CCI_REG8(0x4007), 0x80 },
	{ CCI_REG8(0x4009), 0x05 },
	{ CCI_REG8(0x4050), 0x00 },
	{ CCI_REG8(0x4051), 0x01 },
	{ CCI_REG8(0x4501), 0x3c },
	{ CCI_REG8(0x4837), 0x14 },
	{ CCI_REG8(0x5201), 0x62 },
	{ CCI_REG8(0x5203), 0x08 },
	{ CCI_REG8(0x5205), 0x48 },
	{ CCI_REG8(0x5500), 0x80 },
	{ CCI_REG8(0x5501), 0x80 },
	{ CCI_REG8(0x5502), 0x80 },
	{ CCI_REG8(0x5503), 0x80 },
	{ CCI_REG8(0x5508), 0x80 },
	{ CCI_REG8(0x5509), 0x80 },
	{ CCI_REG8(0x550a), 0x80 },
	{ CCI_REG8(0x550b), 0x80 },
	{ CCI_REG8(0x5510), 0x08 },
	{ CCI_REG8(0x5511), 0x08 },
	{ CCI_REG8(0x5512), 0x08 },
	{ CCI_REG8(0x5513), 0x08 },
	{ CCI_REG8(0x5518), 0x08 },
	{ CCI_REG8(0x5519), 0x08 },
	{ CCI_REG8(0x551a), 0x08 },
	{ CCI_REG8(0x551b), 0x08 },
	{ CCI_REG8(0x5520), 0x80 },
	{ CCI_REG8(0x5521), 0x80 },
	{ CCI_REG8(0x5522), 0x80 },
	{ CCI_REG8(0x5523), 0x80 },
	{ CCI_REG8(0x5528), 0x80 },
	{ CCI_REG8(0x5529), 0x80 },
	{ CCI_REG8(0x552a), 0x80 },
	{ CCI_REG8(0x552b), 0x80 },
	{ CCI_REG8(0x5530), 0x08 },
	{ CCI_REG8(0x5531), 0x08 },
	{ CCI_REG8(0x5532), 0x08 },
	{ CCI_REG8(0x5533), 0x08 },
	{ CCI_REG8(0x5538), 0x08 },
	{ CCI_REG8(0x5539), 0x08 },
	{ CCI_REG8(0x553a), 0x08 },
	{ CCI_REG8(0x553b), 0x08 },
	{ CCI_REG8(0x5540), 0x80 },
	{ CCI_REG8(0x5541), 0x80 },
	{ CCI_REG8(0x5542), 0x80 },
	{ CCI_REG8(0x5543), 0x80 },
	{ CCI_REG8(0x5548), 0x80 },
	{ CCI_REG8(0x5549), 0x80 },
	{ CCI_REG8(0x554a), 0x80 },
	{ CCI_REG8(0x554b), 0x80 },
	{ CCI_REG8(0x5550), 0x08 },
	{ CCI_REG8(0x5551), 0x08 },
	{ CCI_REG8(0x5552), 0x08 },
	{ CCI_REG8(0x5553), 0x08 },
	{ CCI_REG8(0x5558), 0x08 },
	{ CCI_REG8(0x5559), 0x08 },
	{ CCI_REG8(0x555a), 0x08 },
	{ CCI_REG8(0x555b), 0x08 },
	{ CCI_REG8(0x5560), 0x80 },
	{ CCI_REG8(0x5561), 0x80 },
	{ CCI_REG8(0x5562), 0x80 },
	{ CCI_REG8(0x5563), 0x80 },
	{ CCI_REG8(0x5568), 0x80 },
	{ CCI_REG8(0x5569), 0x80 },
	{ CCI_REG8(0x556a), 0x80 },
	{ CCI_REG8(0x556b), 0x80 },
	{ CCI_REG8(0x5570), 0x08 },
	{ CCI_REG8(0x5571), 0x08 },
	{ CCI_REG8(0x5572), 0x08 },
	{ CCI_REG8(0x5573), 0x08 },
	{ CCI_REG8(0x5578), 0x08 },
	{ CCI_REG8(0x5579), 0x08 },
	{ CCI_REG8(0x557a), 0x08 },
	{ CCI_REG8(0x557b), 0x08 },
	{ CCI_REG8(0x5580), 0x80 },
	{ CCI_REG8(0x5581), 0x80 },
	{ CCI_REG8(0x5582), 0x80 },
	{ CCI_REG8(0x5583), 0x80 },
	{ CCI_REG8(0x5588), 0x80 },
	{ CCI_REG8(0x5589), 0x80 },
	{ CCI_REG8(0x558a), 0x80 },
	{ CCI_REG8(0x558b), 0x80 },
	{ CCI_REG8(0x5590), 0x08 },
	{ CCI_REG8(0x5591), 0x08 },
	{ CCI_REG8(0x5592), 0x08 },
	{ CCI_REG8(0x5593), 0x08 },
	{ CCI_REG8(0x5598), 0x08 },
	{ CCI_REG8(0x5599), 0x08 },
	{ CCI_REG8(0x559a), 0x08 },
	{ CCI_REG8(0x559b), 0x08 },
	{ CCI_REG8(0x55a0), 0x80 },
	{ CCI_REG8(0x55a1), 0x80 },
	{ CCI_REG8(0x55a2), 0x80 },
	{ CCI_REG8(0x55a3), 0x80 },
	{ CCI_REG8(0x55a8), 0x80 },
	{ CCI_REG8(0x55a9), 0x80 },
	{ CCI_REG8(0x55aa), 0x80 },
	{ CCI_REG8(0x55ab), 0x80 },
	{ CCI_REG8(0x55b0), 0x08 },
	{ CCI_REG8(0x55b1), 0x08 },
	{ CCI_REG8(0x55b2), 0x08 },
	{ CCI_REG8(0x55b3), 0x08 },
	{ CCI_REG8(0x55b8), 0x08 },
	{ CCI_REG8(0x55b9), 0x08 },
	{ CCI_REG8(0x55ba), 0x08 },
	{ CCI_REG8(0x55bb), 0x08 },
	{ CCI_REG8(0x55c0), 0x80 },
	{ CCI_REG8(0x55c1), 0x80 },
	{ CCI_REG8(0x55c2), 0x80 },
	{ CCI_REG8(0x55c3), 0x80 },
	{ CCI_REG8(0x55c8), 0x80 },
	{ CCI_REG8(0x55c9), 0x80 },
	{ CCI_REG8(0x55ca), 0x80 },
	{ CCI_REG8(0x55cb), 0x80 },
	{ CCI_REG8(0x55d0), 0x08 },
	{ CCI_REG8(0x55d1), 0x08 },
	{ CCI_REG8(0x55d2), 0x08 },
	{ CCI_REG8(0x55d3), 0x08 },
	{ CCI_REG8(0x55d8), 0x08 },
	{ CCI_REG8(0x55d9), 0x08 },
	{ CCI_REG8(0x55da), 0x08 },
	{ CCI_REG8(0x55db), 0x08 },
	{ CCI_REG8(0x55e0), 0x80 },
	{ CCI_REG8(0x55e1), 0x80 },
	{ CCI_REG8(0x55e2), 0x80 },
	{ CCI_REG8(0x55e3), 0x80 },
	{ CCI_REG8(0x55e8), 0x80 },
	{ CCI_REG8(0x55e9), 0x80 },
	{ CCI_REG8(0x55ea), 0x80 },
	{ CCI_REG8(0x55eb), 0x80 },
	{ CCI_REG8(0x55f0), 0x08 },
	{ CCI_REG8(0x55f1), 0x08 },
	{ CCI_REG8(0x55f2), 0x08 },
	{ CCI_REG8(0x55f3), 0x08 },
	{ CCI_REG8(0x55f8), 0x08 },
	{ CCI_REG8(0x55f9), 0x08 },
	{ CCI_REG8(0x55fa), 0x08 },
	{ CCI_REG8(0x55fb), 0x08 },
	{ CCI_REG8(0x5690), 0x00 },
	{ CCI_REG8(0x5691), 0x00 },
	{ CCI_REG8(0x5692), 0x00 },
	{ CCI_REG8(0x5693), 0x04 },
	{ CCI_REG8(0x5d24), 0x00 },
	{ CCI_REG8(0x5d25), 0x00 },
	{ CCI_REG8(0x5d26), 0x00 },
	{ CCI_REG8(0x5d27), 0x04 },
	{ CCI_REG8(0x5d3a), 0x50 },
	{ CCI_REG8(0x5001), 0x4a },
	{ CCI_REG8(0x3018), 0x5a },
	{ CCI_REG8(0x366c), 0x00 },
	{ CCI_REG8(0x3641), 0x00 },
	{ CCI_REG8(0x5d29), 0x00 },
	{ CCI_REG8(0x3820), 0x81 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x4000), 0x17 },
};

static const struct cci_reg_sequence ov13880_1920x1080_regs[] = {
	{ CCI_REG8(0x0300), 0x06 },
	{ CCI_REG8(0x0301), 0x01 },
	{ CCI_REG8(0x0302), 0x80 },
	{ CCI_REG8(0x030a), 0x01 },
	{ CCI_REG8(0x030b), 0x00 },
	{ CCI_REG8(0x030c), 0x00 },
	{ CCI_REG8(0x030d), 0x48 },
	{ CCI_REG8(0x0311), 0x01 },
	{ CCI_REG8(0x030f), 0x05 },
	{ CCI_REG8(0x3501), 0x04 },
	{ CCI_REG8(0x3502), 0xf4 },
	{ CCI_REG8(0x350b), 0x40 },
	{ CCI_REG8(0x3726), 0x22 },
	{ CCI_REG8(0x3727), 0x44 },
	{ CCI_REG8(0x3729), 0x22 },
	{ CCI_REG8(0x372f), 0x89 },
	{ CCI_REG8(0x3760), 0x90 },
	{ CCI_REG8(0x37a1), 0x00 },
	{ CCI_REG8(0x37a2), 0x00 },
	{ CCI_REG8(0x37a3), 0x42 },
	{ CCI_REG8(0x37a5), 0xaa },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0xa0 },
	{ CCI_REG8(0x3802), 0x02 },
	{ CCI_REG8(0x3803), 0xa8 },
	{ CCI_REG8(0x3804), 0x10 },
	{ CCI_REG8(0x3805), 0xbf },
	{ CCI_REG8(0x3806), 0x0b },
	{ CCI_REG8(0x3807), 0x27 },
	{ CCI_REG8(0x3808), 0x07 },
	{ CCI_REG8(0x3809), 0x80 },
	{ CCI_REG8(0x380a), 0x04 },
	{ CCI_REG8(0x380b), 0x38 },
	{ CCI_REG8(0x380c), 0x1d },
	{ CCI_REG8(0x380d), 0x70 },
	{ CCI_REG8(0x380e), 0x04 },
	{ CCI_REG8(0x380f), 0xfa },
	{ CCI_REG8(0x3811), 0x08 },
	{ CCI_REG8(0x3813), 0x04 },
	{ CCI_REG8(0x3814), 0x31 },
	{ CCI_REG8(0x3815), 0x31 },
	{ CCI_REG8(0x3820), 0x81 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x3836), 0x0c },
	{ CCI_REG8(0x3841), 0x02 },
	{ CCI_REG8(0x4006), 0x01 },
	{ CCI_REG8(0x4007), 0x80 },
	{ CCI_REG8(0x4009), 0x05 },
	{ CCI_REG8(0x4050), 0x00 },
	{ CCI_REG8(0x4051), 0x01 },
	{ CCI_REG8(0x4501), 0x3c },
	{ CCI_REG8(0x4837), 0x14 },
	{ CCI_REG8(0x5201), 0x62 },
	{ CCI_REG8(0x5203), 0x08 },
	{ CCI_REG8(0x5205), 0x48 },
	{ CCI_REG8(0x5500), 0x80 },
	{ CCI_REG8(0x5501), 0x80 },
	{ CCI_REG8(0x5502), 0x80 },
	{ CCI_REG8(0x5503), 0x80 },
	{ CCI_REG8(0x5508), 0x80 },
	{ CCI_REG8(0x5509), 0x80 },
	{ CCI_REG8(0x550a), 0x80 },
	{ CCI_REG8(0x550b), 0x80 },
	{ CCI_REG8(0x5510), 0x08 },
	{ CCI_REG8(0x5511), 0x08 },
	{ CCI_REG8(0x5512), 0x08 },
	{ CCI_REG8(0x5513), 0x08 },
	{ CCI_REG8(0x5518), 0x08 },
	{ CCI_REG8(0x5519), 0x08 },
	{ CCI_REG8(0x551a), 0x08 },
	{ CCI_REG8(0x551b), 0x08 },
	{ CCI_REG8(0x5520), 0x80 },
	{ CCI_REG8(0x5521), 0x80 },
	{ CCI_REG8(0x5522), 0x80 },
	{ CCI_REG8(0x5523), 0x80 },
	{ CCI_REG8(0x5528), 0x80 },
	{ CCI_REG8(0x5529), 0x80 },
	{ CCI_REG8(0x552a), 0x80 },
	{ CCI_REG8(0x552b), 0x80 },
	{ CCI_REG8(0x5530), 0x08 },
	{ CCI_REG8(0x5531), 0x08 },
	{ CCI_REG8(0x5532), 0x08 },
	{ CCI_REG8(0x5533), 0x08 },
	{ CCI_REG8(0x5538), 0x08 },
	{ CCI_REG8(0x5539), 0x08 },
	{ CCI_REG8(0x553a), 0x08 },
	{ CCI_REG8(0x553b), 0x08 },
	{ CCI_REG8(0x5540), 0x80 },
	{ CCI_REG8(0x5541), 0x80 },
	{ CCI_REG8(0x5542), 0x80 },
	{ CCI_REG8(0x5543), 0x80 },
	{ CCI_REG8(0x5548), 0x80 },
	{ CCI_REG8(0x5549), 0x80 },
	{ CCI_REG8(0x554a), 0x80 },
	{ CCI_REG8(0x554b), 0x80 },
	{ CCI_REG8(0x5550), 0x08 },
	{ CCI_REG8(0x5551), 0x08 },
	{ CCI_REG8(0x5552), 0x08 },
	{ CCI_REG8(0x5553), 0x08 },
	{ CCI_REG8(0x5558), 0x08 },
	{ CCI_REG8(0x5559), 0x08 },
	{ CCI_REG8(0x555a), 0x08 },
	{ CCI_REG8(0x555b), 0x08 },
	{ CCI_REG8(0x5560), 0x80 },
	{ CCI_REG8(0x5561), 0x80 },
	{ CCI_REG8(0x5562), 0x80 },
	{ CCI_REG8(0x5563), 0x80 },
	{ CCI_REG8(0x5568), 0x80 },
	{ CCI_REG8(0x5569), 0x80 },
	{ CCI_REG8(0x556a), 0x80 },
	{ CCI_REG8(0x556b), 0x80 },
	{ CCI_REG8(0x5570), 0x08 },
	{ CCI_REG8(0x5571), 0x08 },
	{ CCI_REG8(0x5572), 0x08 },
	{ CCI_REG8(0x5573), 0x08 },
	{ CCI_REG8(0x5578), 0x08 },
	{ CCI_REG8(0x5579), 0x08 },
	{ CCI_REG8(0x557a), 0x08 },
	{ CCI_REG8(0x557b), 0x08 },
	{ CCI_REG8(0x5580), 0x80 },
	{ CCI_REG8(0x5581), 0x80 },
	{ CCI_REG8(0x5582), 0x80 },
	{ CCI_REG8(0x5583), 0x80 },
	{ CCI_REG8(0x5588), 0x80 },
	{ CCI_REG8(0x5589), 0x80 },
	{ CCI_REG8(0x558a), 0x80 },
	{ CCI_REG8(0x558b), 0x80 },
	{ CCI_REG8(0x5590), 0x08 },
	{ CCI_REG8(0x5591), 0x08 },
	{ CCI_REG8(0x5592), 0x08 },
	{ CCI_REG8(0x5593), 0x08 },
	{ CCI_REG8(0x5598), 0x08 },
	{ CCI_REG8(0x5599), 0x08 },
	{ CCI_REG8(0x559a), 0x08 },
	{ CCI_REG8(0x559b), 0x08 },
	{ CCI_REG8(0x55a0), 0x80 },
	{ CCI_REG8(0x55a1), 0x80 },
	{ CCI_REG8(0x55a2), 0x80 },
	{ CCI_REG8(0x55a3), 0x80 },
	{ CCI_REG8(0x55a8), 0x80 },
	{ CCI_REG8(0x55a9), 0x80 },
	{ CCI_REG8(0x55aa), 0x80 },
	{ CCI_REG8(0x55ab), 0x80 },
	{ CCI_REG8(0x55b0), 0x08 },
	{ CCI_REG8(0x55b1), 0x08 },
	{ CCI_REG8(0x55b2), 0x08 },
	{ CCI_REG8(0x55b3), 0x08 },
	{ CCI_REG8(0x55b8), 0x08 },
	{ CCI_REG8(0x55b9), 0x08 },
	{ CCI_REG8(0x55ba), 0x08 },
	{ CCI_REG8(0x55bb), 0x08 },
	{ CCI_REG8(0x55c0), 0x80 },
	{ CCI_REG8(0x55c1), 0x80 },
	{ CCI_REG8(0x55c2), 0x80 },
	{ CCI_REG8(0x55c3), 0x80 },
	{ CCI_REG8(0x55c8), 0x80 },
	{ CCI_REG8(0x55c9), 0x80 },
	{ CCI_REG8(0x55ca), 0x80 },
	{ CCI_REG8(0x55cb), 0x80 },
	{ CCI_REG8(0x55d0), 0x08 },
	{ CCI_REG8(0x55d1), 0x08 },
	{ CCI_REG8(0x55d2), 0x08 },
	{ CCI_REG8(0x55d3), 0x08 },
	{ CCI_REG8(0x55d8), 0x08 },
	{ CCI_REG8(0x55d9), 0x08 },
	{ CCI_REG8(0x55da), 0x08 },
	{ CCI_REG8(0x55db), 0x08 },
	{ CCI_REG8(0x55e0), 0x80 },
	{ CCI_REG8(0x55e1), 0x80 },
	{ CCI_REG8(0x55e2), 0x80 },
	{ CCI_REG8(0x55e3), 0x80 },
	{ CCI_REG8(0x55e8), 0x80 },
	{ CCI_REG8(0x55e9), 0x80 },
	{ CCI_REG8(0x55ea), 0x80 },
	{ CCI_REG8(0x55eb), 0x80 },
	{ CCI_REG8(0x55f0), 0x08 },
	{ CCI_REG8(0x55f1), 0x08 },
	{ CCI_REG8(0x55f2), 0x08 },
	{ CCI_REG8(0x55f3), 0x08 },
	{ CCI_REG8(0x55f8), 0x08 },
	{ CCI_REG8(0x55f9), 0x08 },
	{ CCI_REG8(0x55fa), 0x08 },
	{ CCI_REG8(0x55fb), 0x08 },
	{ CCI_REG8(0x5690), 0x00 },
	{ CCI_REG8(0x5691), 0xd0 },
	{ CCI_REG8(0x5692), 0x01 },
	{ CCI_REG8(0x5693), 0x54 },
	{ CCI_REG8(0x5d24), 0x00 },
	{ CCI_REG8(0x5d25), 0xd0 },
	{ CCI_REG8(0x5d26), 0x01 },
	{ CCI_REG8(0x5d27), 0x54 },
	{ CCI_REG8(0x5d3a), 0x58 },
	{ CCI_REG8(0x5001), 0x4a },
	{ CCI_REG8(0x3018), 0x5a },
	{ CCI_REG8(0x366c), 0x00 },
	{ CCI_REG8(0x3641), 0x00 },
	{ CCI_REG8(0x5d29), 0x00 },
	{ CCI_REG8(0x3820), 0x81 },
	{ CCI_REG8(0x3821), 0x06 },
	{ CCI_REG8(0x4000), 0x17 },
};

static const struct ov12a10_mode ov13880_supported_modes[] = {
	{
		.width = 4096,
		.height = 3072,
		.hts = 5584,
		.vts = 3696,
		.exposure = 1200,
		.link_freq_index = 0,
		.pixel_rate = 515961600,
		.reg_list = {
			.regs = ov13880_4096x3072_regs,
			.num_regs = ARRAY_SIZE(ov13880_4096x3072_regs),
		},
	},
	{
		.width = 3840,
		.height = 2160,
		.hts = 5160,
		.vts = 2480,
		.exposure = 1200,
		.link_freq_index = 0,
		.pixel_rate = 383904000,
		.reg_list = {
			.regs = ov13880_3840x2160_regs,
			.num_regs = ARRAY_SIZE(ov13880_3840x2160_regs),
		},
	},
	{
		.width = 2048,
		.height = 1536,
		.hts = 5024,
		.vts = 1910,
		.exposure = 1200,
		.link_freq_index = 2,
		.pixel_rate = 287875200,
		.reg_list = {
			.regs = ov13880_2048x1536_regs,
			.num_regs = ARRAY_SIZE(ov13880_2048x1536_regs),
		},
	},
	{
		.width = 1920,
		.height = 1080,
		.hts = 7536,
		.vts = 1274,
		.exposure = 1200,
		.link_freq_index = 2,
		.pixel_rate = 288025920,
		.reg_list = {
			.regs = ov13880_1920x1080_regs,
			.num_regs = ARRAY_SIZE(ov13880_1920x1080_regs),
		},
	},
};

static const struct ov12a10_chip ov12a10_chip = {
	.name = "ov12a10",
	.id = OV12A10_CHIP_ID,
	.init = { ov12a10_init_regs, ARRAY_SIZE(ov12a10_init_regs) },
	.modes = ov12a10_supported_modes,
	.num_modes = ARRAY_SIZE(ov12a10_supported_modes),
	.exposure_shift = 4,
	.gain_reg = OV12A10_REG_AGAIN,
};

static const struct ov12a10_chip ov13880_chip = {
	.name = "ov13880",
	.id = OV13880_CHIP_ID,
	.init = { ov13880_init_regs, ARRAY_SIZE(ov13880_init_regs) },
	.modes = ov13880_supported_modes,
	.num_modes = ARRAY_SIZE(ov13880_supported_modes),
	.exposure_shift = 0,
	.gain_reg = OV13880_REG_AGAIN,
};

static int ov12a10_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov12a10 *ov12a10 =
		container_of(ctrl->handler, struct ov12a10, ctrl_handler);
	const struct ov12a10_mode *mode = ov12a10->mode;
	s64 exposure_max;
	int ret;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max =
			mode->height + ctrl->val - OV12A10_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(ov12a10->exposure,
					 ov12a10->exposure->minimum,
					 exposure_max, ov12a10->exposure->step,
					 ov12a10->exposure->default_value);
		break;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(ov12a10->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(ov12a10->regmap, ov12a10->chip->gain_reg,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(ov12a10->regmap, OV12A10_REG_EXPOSURE,
				ctrl->val << ov12a10->chip->exposure_shift, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(ov12a10->regmap, OV12A10_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_HBLANK:
	case V4L2_CID_PIXEL_RATE:
		/* Part of the mode registers */
		ret = 0;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov12a10->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov12a10_ctrl_ops = {
	.s_ctrl = ov12a10_set_ctrl,
};

static int ov12a10_init_controls(struct ov12a10 *ov12a10)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &ov12a10->ctrl_handler;
	const struct ov12a10_mode *mode = ov12a10->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 8);

	ov12a10->link_freq = v4l2_ctrl_new_int_menu(
		ctrl_hdlr, &ov12a10_ctrl_ops, V4L2_CID_LINK_FREQ,
		ARRAY_SIZE(ov12a10_link_freq_menu) - 1, 0,
		ov12a10_link_freq_menu);
	if (ov12a10->link_freq)
		ov12a10->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov12a10->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &ov12a10_ctrl_ops,
						V4L2_CID_PIXEL_RATE,
						mode->pixel_rate,
						mode->pixel_rate, 1,
						mode->pixel_rate);

	hblank = mode->hts - mode->width;
	ov12a10->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov12a10_ctrl_ops,
					     V4L2_CID_HBLANK, hblank, hblank, 1,
					     hblank);
	if (ov12a10->hblank)
		ov12a10->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	ov12a10->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &ov12a10_ctrl_ops,
					     V4L2_CID_VBLANK, vblank,
					     OV12A10_VTS_MAX - mode->height, 1,
					     vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &ov12a10_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV12A10_AGAIN_MIN, OV12A10_AGAIN_MAX,
			  OV12A10_AGAIN_STEP, OV12A10_AGAIN_DEFAULT);

	exposure_max = mode->vts - OV12A10_EXPOSURE_MARGIN;
	ov12a10->exposure = v4l2_ctrl_new_std(
		ctrl_hdlr, &ov12a10_ctrl_ops, V4L2_CID_EXPOSURE,
		OV12A10_EXPOSURE_MIN, exposure_max, OV12A10_EXPOSURE_STEP,
		mode->exposure);

	ret = v4l2_fwnode_device_parse(ov12a10->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &ov12a10_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	ov12a10->sd.ctrl_handler = ctrl_hdlr;

	return 0;
error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int ov12a10_enable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov12a10 *ov12a10 = to_ov12a10(sd);
	const struct ov12a10_reg_list *reg_list = &ov12a10->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(ov12a10->dev);
	if (ret)
		return ret;

	cci_write(ov12a10->regmap, OV12A10_REG_SOFTWARE_RESET, 1, &ret);
	usleep_range(5000, 6000);
	cci_multi_reg_write(ov12a10->regmap, ov12a10->chip->init.regs,
			    ov12a10->chip->init.num_regs, &ret);
	cci_multi_reg_write(ov12a10->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(ov12a10->sd.ctrl_handler);

	cci_write(ov12a10->regmap, OV12A10_REG_CTRL_MODE,
		  OV12A10_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(ov12a10->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(ov12a10->dev);

	return ret;
}

static int ov12a10_disable_streams(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state, u32 pad,
				    u64 streams_mask)
{
	struct ov12a10 *ov12a10 = to_ov12a10(sd);
	int ret;

	ret = cci_write(ov12a10->regmap, OV12A10_REG_CTRL_MODE, 0, NULL);
	if (ret)
		dev_err(ov12a10->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(ov12a10->dev);

	return ret;
}

static void ov12a10_update_pad_format(struct ov12a10 *ov12a10,
				       const struct ov12a10_mode *mode,
				       struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = OV12A10_MBUS_FORMAT;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov12a10_set_pad_format(struct v4l2_subdev *sd,
				   const struct v4l2_subdev_client_info *ci,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_format *fmt)
{
	struct ov12a10 *ov12a10 = to_ov12a10(sd);
	s64 hblank, vblank, exposure_max;
	const struct ov12a10_mode *mode;

	mode = v4l2_find_nearest_size(ov12a10->chip->modes,
				      ov12a10->chip->num_modes,
				      width, height, fmt->format.width,
				      fmt->format.height);

	ov12a10_update_pad_format(ov12a10, mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || ov12a10->mode == mode)
		goto set_format;

	ov12a10->mode = mode;

	__v4l2_ctrl_s_ctrl(ov12a10->link_freq, mode->link_freq_index);
	__v4l2_ctrl_modify_range(ov12a10->pixel_rate, mode->pixel_rate,
				 mode->pixel_rate, 1, mode->pixel_rate);

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(ov12a10->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(ov12a10->vblank, vblank,
				 OV12A10_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(ov12a10->vblank, vblank);

	exposure_max = mode->vts - OV12A10_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(ov12a10->exposure, OV12A10_EXPOSURE_MIN,
				 exposure_max, OV12A10_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(ov12a10->exposure, mode->exposure);

	if (ov12a10->sd.ctrl_handler->error)
		return ov12a10->sd.ctrl_handler->error;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ov12a10_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = OV12A10_MBUS_FORMAT;

	return 0;
}

static int ov12a10_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *sd_state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	const struct ov12a10 *ov12a10 = to_ov12a10(sd);

	if (fse->index >= ov12a10->chip->num_modes)
		return -EINVAL;

	if (fse->code != OV12A10_MBUS_FORMAT)
		return -EINVAL;

	fse->min_width = ov12a10->chip->modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = ov12a10->chip->modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov12a10_get_selection(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_selection *sel)
{
	struct ov12a10 *ov12a10 = to_ov12a10(sd);

	if (sel->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = ov12a10->mode->width;
		sel->r.height = ov12a10->mode->height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov12a10_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct ov12a10 *ov12a10 = to_ov12a10(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = ov12a10->mode->width,
			.height = ov12a10->mode->height,
		},
	};

	ov12a10_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops ov12a10_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov12a10_pad_ops = {
	.set_fmt = ov12a10_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = ov12a10_get_selection,
	.enum_mbus_code = ov12a10_enum_mbus_code,
	.enum_frame_size = ov12a10_enum_frame_size,
	.enable_streams = ov12a10_enable_streams,
	.disable_streams = ov12a10_disable_streams,
};

static const struct v4l2_subdev_ops ov12a10_subdev_ops = {
	.video = &ov12a10_video_ops,
	.pad = &ov12a10_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov12a10_internal_ops = {
	.init_state = ov12a10_init_state,
};

static const struct media_entity_operations ov12a10_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ov12a10_identify_sensor(struct ov12a10 *ov12a10)
{
	u64 val;
	int ret;

	ret = cci_read(ov12a10->regmap, OV12A10_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(ov12a10->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != ov12a10->chip->id) {
		dev_err(ov12a10->dev, "chip id mismatch: %x!=%llx\n",
			ov12a10->chip->id, val);
		return -ENODEV;
	}

	return 0;
}

static int ov12a10_check_hwcfg(struct ov12a10 *ov12a10)
{
	struct fwnode_handle *fwnode = dev_fwnode(ov12a10->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = OV12A10_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV12A10_DATA_LANES) {
		dev_err(ov12a10->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(ov12a10->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov12a10_link_freq_menu,
				       ARRAY_SIZE(ov12a10_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int ov12a10_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov12a10 *ov12a10 = to_ov12a10(sd);
	int ret;

	ret = regulator_bulk_enable(OV12A10_NUM_SUPPLIES, ov12a10->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ov12a10->mclk);
	if (ret)
		goto disable_regulators;

	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(ov12a10->reset_gpio, 0);

	usleep_range(10000, 11000);

	return 0;

disable_regulators:
	regulator_bulk_disable(OV12A10_NUM_SUPPLIES, ov12a10->supplies);

	return ret;
}

static int ov12a10_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov12a10 *ov12a10 = to_ov12a10(sd);

	gpiod_set_value_cansleep(ov12a10->reset_gpio, 1);

	clk_disable_unprepare(ov12a10->mclk);

	regulator_bulk_disable(OV12A10_NUM_SUPPLIES, ov12a10->supplies);

	return 0;
}

static int ov12a10_probe(struct i2c_client *client)
{
	struct ov12a10 *ov12a10;
	unsigned long freq;
	unsigned int i;
	int ret;

	ov12a10 = devm_kzalloc(&client->dev, sizeof(*ov12a10), GFP_KERNEL);
	if (!ov12a10)
		return -ENOMEM;

	ov12a10->dev = &client->dev;
	ov12a10->chip = device_get_match_data(ov12a10->dev);
	if (!ov12a10->chip)
		return -ENODEV;

	v4l2_i2c_subdev_init(&ov12a10->sd, client, &ov12a10_subdev_ops);
	v4l2_i2c_subdev_set_name(&ov12a10->sd, client, ov12a10->chip->name, NULL);

	ov12a10->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov12a10->regmap))
		return dev_err_probe(ov12a10->dev, PTR_ERR(ov12a10->regmap),
				     "failed to init CCI\n");

	ov12a10->mclk = devm_v4l2_sensor_clk_get(ov12a10->dev, NULL);
	if (IS_ERR(ov12a10->mclk))
		return dev_err_probe(ov12a10->dev, PTR_ERR(ov12a10->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(ov12a10->mclk);
	if (freq != OV12A10_MCLK_FREQ_24MHZ)
		return dev_err_probe(
			ov12a10->dev, -EINVAL,
			"MCLK clock frequency %lu is not supported\n", freq);

	ret = ov12a10_check_hwcfg(ov12a10);
	if (ret)
		return dev_err_probe(ov12a10->dev, ret,
				     "failed to check HW configuration\n");

	ov12a10->reset_gpio =
		devm_gpiod_get_optional(ov12a10->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov12a10->reset_gpio))
		return dev_err_probe(ov12a10->dev,
				     PTR_ERR(ov12a10->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < OV12A10_NUM_SUPPLIES; i++)
		ov12a10->supplies[i].supply = ov12a10_supply_names[i];

	ret = devm_regulator_bulk_get(ov12a10->dev, OV12A10_NUM_SUPPLIES,
				      ov12a10->supplies);
	if (ret)
		return dev_err_probe(ov12a10->dev, ret,
				     "failed to get supply regulators\n");

	ret = ov12a10_power_on(ov12a10->dev);
	if (ret)
		return ret;

	ret = ov12a10_identify_sensor(ov12a10);
	if (ret) {
		dev_err_probe(ov12a10->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	ov12a10->mode = &ov12a10->chip->modes[0];
	ret = ov12a10_init_controls(ov12a10);
	if (ret) {
		dev_err_probe(ov12a10->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	ov12a10->sd.state_lock = ov12a10->ctrl_handler.lock;
	ov12a10->sd.internal_ops = &ov12a10_internal_ops;
	ov12a10->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov12a10->sd.entity.ops = &ov12a10_subdev_entity_ops;
	ov12a10->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov12a10->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov12a10->sd.entity, 1, &ov12a10->pad);
	if (ret) {
		dev_err_probe(ov12a10->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&ov12a10->sd);
	if (ret < 0) {
		dev_err_probe(ov12a10->dev, ret,
			      "failed to init media entity pads\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(ov12a10->dev);
	pm_runtime_enable(ov12a10->dev);

	ret = v4l2_async_register_subdev_sensor(&ov12a10->sd);
	if (ret < 0) {
		dev_err_probe(ov12a10->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(ov12a10->dev, 1000);
	pm_runtime_use_autosuspend(ov12a10->dev);
	pm_runtime_idle(ov12a10->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&ov12a10->sd);
	pm_runtime_disable(ov12a10->dev);
	pm_runtime_set_suspended(ov12a10->dev);

media_entity_cleanup:
	media_entity_cleanup(&ov12a10->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(ov12a10->sd.ctrl_handler);

power_off:
	ov12a10_power_off(ov12a10->dev);

	return ret;
}

static void ov12a10_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov12a10 *ov12a10 = to_ov12a10(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(ov12a10->dev);

	if (!pm_runtime_status_suspended(ov12a10->dev)) {
		ov12a10_power_off(ov12a10->dev);
		pm_runtime_set_suspended(ov12a10->dev);
	}
}

static const struct dev_pm_ops ov12a10_pm_ops = { SET_RUNTIME_PM_OPS(
	ov12a10_power_off, ov12a10_power_on, NULL) };

static const struct of_device_id ov12a10_of_match[] = {
	{ .compatible = "ovti,ov12a10", .data = &ov12a10_chip },
	{ .compatible = "ovti,ov13880", .data = &ov13880_chip },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov12a10_of_match);

static struct i2c_driver ov12a10_i2c_driver = {
	.driver = {
		.name = "ov12a10",
		.pm = &ov12a10_pm_ops,
		.of_match_table = ov12a10_of_match,
	},
	.probe = ov12a10_probe,
	.remove = ov12a10_remove,
};

module_i2c_driver(ov12a10_i2c_driver);

MODULE_AUTHOR("Andrii Cherniavskyi <chernyav.a@gmail.com>");
MODULE_DESCRIPTION("OmniVision OV12A10 and OV13880 image sensor driver");
MODULE_LICENSE("GPL");
