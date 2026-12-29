// SPDX-License-Identifier: GPL-2.0
/*
 * GalaxyCore GC13A2 image sensor driver
 *
 * Copyright (c) 2026 PadProGT / Lenovo TB710FU mainline bring-up
 * Copyright (c) 2026 Jun Bo Bi
 *
 * Based on the driver of the Arch Linux port to the Lenovo TB710FU:
 * https://github.com/deinthoedoka/TB710FU-Archlinux
 */

#include <linux/array_size.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/time.h>
#include <linux/types.h>
#include <linux/units.h>

#include <media/media-entity.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC13A2_REG_MODE			CCI_REG8(0x0100)
#define GC13A2_MODE_STREAMING		0x01
#define GC13A2_MODE_STANDBY		0x80
#define GC13A2_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC13A2_REG_GAIN			CCI_REG24(0x0204)
#define GC13A2_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define GC13A2_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC13A2_CHIP_ID			0x13a2

#define GC13A2_XCLK_FREQ		(19200 * HZ_PER_KHZ)
#define GC13A2_DATA_LANES		4
#define GC13A2_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10

#define GC13A2_WIDTH			4208
#define GC13A2_HEIGHT			3120

#define GC13A2_VTS_MAX			0xffff
#define GC13A2_EXPOSURE_MIN		4
#define GC13A2_EXPOSURE_MARGIN		16
#define GC13A2_EXPOSURE_DEFAULT	0x0b64

/* In units of 1/1024 */
#define GC13A2_GAIN_MIN			1024
#define GC13A2_GAIN_MAX			16384

static const s64 gc13a2_link_freqs[] = {
	595200000,
	297600000,
};

static const char * const gc13a2_supply_names[] = {
	"dovdd",
	"dvdd",
	"avdd",
};

struct gc13a2_mode {
	u32 width;
	u32 height;
	/* Line length in pixels, blanking included */
	u32 hts;
	/* Default frame length in lines */
	u32 vts;
	/* Pixels read from the array in a second */
	u32 pixel_rate;
	/* Index in gc13a2_link_freqs */
	unsigned int link_freq;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct gc13a2 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc13a2_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	/* Link frequencies that the board supports */
	unsigned long link_freq_bitmap;
};

static const struct cci_reg_sequence gc13a2_init_regs[] = {
	{ CCI_REG8(0x031c), 0x20 },
	{ CCI_REG8(0x0fbd), 0x04 },
	{ CCI_REG8(0x0900), 0x10 },
	{ CCI_REG8(0x0136), 0x02 },
	{ CCI_REG8(0x013c), 0x00 },
	{ CCI_REG8(0x013d), 0x7c },
	{ CCI_REG8(0x013e), 0x10 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0134), 0x10 },
	{ CCI_REG8(0x0135), 0x02 },
	{ CCI_REG8(0x0137), 0x77 },
	{ CCI_REG8(0x0f61), 0x02 },
	{ CCI_REG8(0x0f63), 0x00 },
	{ CCI_REG8(0x0f64), 0xac },
	{ CCI_REG8(0x0f66), 0x77 },
	{ CCI_REG8(0x0f65), 0x50 },
	{ CCI_REG8(0x0fbe), 0xf7 },
	{ CCI_REG8(0x0314), 0x01 },
	{ CCI_REG8(0x0315), 0xd8 },
	{ CCI_REG8(0x031a), 0x06 },
	{ CCI_REG8(0x013f), 0x00 },
	{ CCI_REG8(0x0901), 0x1f },
	{ CCI_REG8(0x0134), 0x54 },
	{ CCI_REG8(0x0f62), 0x1b },
	{ CCI_REG8(0x031c), 0xe0 },
	{ CCI_REG8(0x0f88), 0x33 },
	{ CCI_REG8(0x0f87), 0x8c },
	{ CCI_REG8(0x0f8c), 0x01 },
	{ CCI_REG8(0x0f8e), 0x04 },
	{ CCI_REG8(0x0fbd), 0x04 },
	{ CCI_REG8(0x0218), 0x00 },
	{ CCI_REG8(0x0580), 0x00 },
	{ CCI_REG8(0x008b), 0x08 },
	{ CCI_REG8(0x008c), 0x00 },
	{ CCI_REG8(0x008e), 0x30 },
	{ CCI_REG8(0x008f), 0x00 },
	{ CCI_REG8(0x0083), 0x02 },
	{ CCI_REG8(0x0084), 0x21 },
	{ CCI_REG8(0x0087), 0x50 },
	{ CCI_REG8(0x0af4), 0x40 },
	{ CCI_REG8(0x0510), 0x01 },
	{ CCI_REG8(0x00bd), 0x01 },
	{ CCI_REG8(0x0359), 0x00 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0f0a), 0x00 },
	{ CCI_REG8(0x0f0b), 0x04 },
	{ CCI_REG8(0x0f0c), 0x04 },
	{ CCI_REG8(0x0f0d), 0x24 },
	{ CCI_REG8(0x0faa), 0x00 },
	{ CCI_REG8(0x0fab), 0x04 },
	{ CCI_REG8(0x0fac), 0x04 },
	{ CCI_REG8(0x0fad), 0x24 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x30 },
	{ CCI_REG8(0x0348), 0x10 },
	{ CCI_REG8(0x0349), 0x80 },
	{ CCI_REG8(0x034a), 0x0c },
	{ CCI_REG8(0x034b), 0x40 },
	{ CCI_REG8(0x0f25), 0x14 },
	{ CCI_REG8(0x0f45), 0x14 },
	{ CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0x64 },
	{ CCI_REG8(0x0342), 0x08 },
	{ CCI_REG8(0x0343), 0x40 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0xb0 },
	{ CCI_REG8(0x0226), 0x0c },
	{ CCI_REG8(0x0227), 0x60 },
	{ CCI_REG8(0x0225), 0x04 },
	{ CCI_REG8(0x0254), 0x40 },
	{ CCI_REG8(0x0219), 0x44 },
	{ CCI_REG8(0x021a), 0x17 },
	{ CCI_REG8(0x021d), 0x02 },
	{ CCI_REG8(0x0220), 0x04 },
	{ CCI_REG8(0x0221), 0x02 },
	{ CCI_REG8(0x0e5e), 0x01 },
	{ CCI_REG8(0x0e5f), 0x00 },
	{ CCI_REG8(0x0e5c), 0x1e },
	{ CCI_REG8(0x0e0c), 0x03 },
	{ CCI_REG8(0x0e0f), 0x00 },
	{ CCI_REG8(0x0ed9), 0x03 },
	{ CCI_REG8(0x0eda), 0x00 },
	{ CCI_REG8(0x0f27), 0x00 },
	{ CCI_REG8(0x0f28), 0x40 },
	{ CCI_REG8(0x0f47), 0x00 },
	{ CCI_REG8(0x0f48), 0x40 },
	{ CCI_REG8(0x0e5b), 0x36 },
	{ CCI_REG8(0x0e5d), 0x36 },
	{ CCI_REG8(0x0edb), 0x36 },
	{ CCI_REG8(0x0edc), 0x36 },
	{ CCI_REG8(0x0f10), 0x10 },
	{ CCI_REG8(0x0f8c), 0x2f },
	{ CCI_REG8(0x0f81), 0x4c },
	{ CCI_REG8(0x0f82), 0x11 },
	{ CCI_REG8(0x0f12), 0x45 },
	{ CCI_REG8(0x0f15), 0x0e },
	{ CCI_REG8(0x0f1a), 0x17 },
	{ CCI_REG8(0x0f17), 0x66 },
	{ CCI_REG8(0x0f18), 0x45 },
	{ CCI_REG8(0x0f19), 0x0d },
	{ CCI_REG8(0x0f1c), 0x1c },
	{ CCI_REG8(0x0f80), 0xb5 },
	{ CCI_REG8(0x0f83), 0x4a },
	{ CCI_REG8(0x0f86), 0x3f },
	{ CCI_REG8(0x0e90), 0x21 },
	{ CCI_REG8(0x0e9e), 0x80 },
	{ CCI_REG8(0x0ea6), 0x00 },
	{ CCI_REG8(0x0ea1), 0x30 },
	{ CCI_REG8(0x0e99), 0x44 },
	{ CCI_REG8(0x0e94), 0x04 },
	{ CCI_REG8(0x0e95), 0x30 },
	{ CCI_REG8(0x0e96), 0x0f },
	{ CCI_REG8(0x0e97), 0x40 },
	{ CCI_REG8(0x0e9a), 0x1c },
	{ CCI_REG8(0x0e9b), 0x4f },
	{ CCI_REG8(0x0e9c), 0x03 },
	{ CCI_REG8(0x0ea2), 0x24 },
	{ CCI_REG8(0x0ea3), 0x24 },
	{ CCI_REG8(0x0ea7), 0x03 },
	{ CCI_REG8(0x0ed6), 0x0c },
	{ CCI_REG8(0x0edd), 0x01 },
	{ CCI_REG8(0x0ede), 0x22 },
	{ CCI_REG8(0x0247), 0x04 },
	{ CCI_REG8(0x0e1f), 0x01 },
	{ CCI_REG8(0x0e22), 0x01 },
	{ CCI_REG8(0x0e69), 0x01 },
	{ CCI_REG8(0x0e6c), 0x01 },
	{ CCI_REG8(0x0e58), 0x01 },
	{ CCI_REG8(0x0e73), 0x01 },
	{ CCI_REG8(0x0e64), 0x00 },
	{ CCI_REG8(0x0e65), 0x00 },
	{ CCI_REG8(0x0e75), 0x00 },
	{ CCI_REG8(0x0ed1), 0x04 },
	{ CCI_REG8(0x0e6f), 0x66 },
	{ CCI_REG8(0x0e13), 0x01 },
	{ CCI_REG8(0x0e14), 0x01 },
	{ CCI_REG8(0x0e16), 0x05 },
	{ CCI_REG8(0x0e1b), 0x05 },
	{ CCI_REG8(0x0e29), 0x05 },
	{ CCI_REG8(0x0e4d), 0x60 },
	{ CCI_REG8(0x0e50), 0x48 },
	{ CCI_REG8(0x0ec0), 0x1f },
	{ CCI_REG8(0x0ec1), 0x01 },
	{ CCI_REG8(0x0ec3), 0x1e },
	{ CCI_REG8(0x0ec5), 0x14 },
	{ CCI_REG8(0x0ec6), 0x14 },
	{ CCI_REG8(0x0ecb), 0x14 },
	{ CCI_REG8(0x0ecc), 0x14 },
	{ CCI_REG8(0x0ecd), 0x14 },
	{ CCI_REG8(0x0ece), 0x14 },
	{ CCI_REG8(0x0edf), 0x21 },
	{ CCI_REG8(0x0ee0), 0x35 },
	{ CCI_REG8(0x0a8c), 0x01 },
	{ CCI_REG8(0x0a8c), 0x00 },
	{ CCI_REG8(0x0a70), 0x80 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a66), 0x00 },
	{ CCI_REG8(0x0a56), 0x0e },
	{ CCI_REG8(0x0a74), 0x05 },
	{ CCI_REG8(0x0a68), 0x04 },
	{ CCI_REG8(0x0a6f), 0x04 },
	{ CCI_REG8(0x0a79), 0x0c },
	{ CCI_REG8(0x0a50), 0x00 },
	{ CCI_REG8(0x00ce), 0x09 },
	{ CCI_REG8(0x00a1), 0x06 },
	{ CCI_REG8(0x00a4), 0x00 },
	{ CCI_REG8(0x00a5), 0x01 },
	{ CCI_REG8(0x0a90), 0x13 },
	{ CCI_REG8(0x0a91), 0x12 },
	{ CCI_REG8(0x0a92), 0x02 },
	{ CCI_REG8(0x0a93), 0x7f },
	{ CCI_REG8(0x0a95), 0xf4 },
	{ CCI_REG8(0x00aa), 0x00 },
	{ CCI_REG8(0x00ab), 0x00 },
	{ CCI_REG8(0x00ac), 0x00 },
	{ CCI_REG8(0x00ad), 0x00 },
	{ CCI_REG8(0x00a6), 0x10 },
	{ CCI_REG8(0x00a7), 0x80 },
	{ CCI_REG8(0x00a8), 0x0c },
	{ CCI_REG8(0x00a9), 0x40 },
	{ CCI_REG8(0x0aa6), 0x03 },
	{ CCI_REG8(0x0aa7), 0x1a },
	{ CCI_REG8(0x0aa8), 0xb8 },
	{ CCI_REG8(0x0aab), 0x1b },
	{ CCI_REG8(0x0aac), 0x60 },
	{ CCI_REG8(0x0aad), 0x40 },
	{ CCI_REG8(0x0aae), 0x00 },
	{ CCI_REG8(0x0aaf), 0xe0 },
	{ CCI_REG8(0x0a94), 0x80 },
	{ CCI_REG8(0x0511), 0x01 },
	{ CCI_REG8(0x0082), 0x3f },
	{ CCI_REG8(0x0250), 0xd8 },
	{ CCI_REG8(0x0251), 0x00 },
	{ CCI_REG8(0x0350), 0x01 },
	{ CCI_REG8(0x0ea4), 0x23 },
	{ CCI_REG8(0x0f8d), 0x02 },
	{ CCI_REG8(0x0f8f), 0x23 },
	{ CCI_REG8(0x0f90), 0x01 },
	{ CCI_REG8(0x0af4), 0x68 },
	{ CCI_REG8(0x0af6), 0x20 },
	{ CCI_REG8(0x0b00), 0x04 },
	{ CCI_REG8(0x0b01), 0xbd },
	{ CCI_REG8(0x0b02), 0x1f },
	{ CCI_REG8(0x0b03), 0x00 },
	{ CCI_REG8(0x0b04), 0x01 },
	{ CCI_REG8(0x0b05), 0x14 },
	{ CCI_REG8(0x0b06), 0x13 },
	{ CCI_REG8(0x0b07), 0x00 },
	{ CCI_REG8(0x0b08), 0x1b },
	{ CCI_REG8(0x0b09), 0x62 },
	{ CCI_REG8(0x0b0a), 0x1f },
	{ CCI_REG8(0x0b0b), 0x00 },
	{ CCI_REG8(0x0b0c), 0x1f },
	{ CCI_REG8(0x0b0d), 0x01 },
	{ CCI_REG8(0x0b0e), 0x19 },
	{ CCI_REG8(0x0b0f), 0x00 },
	{ CCI_REG8(0x0b10), 0x54 },
	{ CCI_REG8(0x0b11), 0x34 },
	{ CCI_REG8(0x0b12), 0x11 },
	{ CCI_REG8(0x0b13), 0x00 },
	{ CCI_REG8(0x0b14), 0x80 },
	{ CCI_REG8(0x0b15), 0x1c },
	{ CCI_REG8(0x0b16), 0x13 },
	{ CCI_REG8(0x0b17), 0x00 },
	{ CCI_REG8(0x0b18), 0x30 },
	{ CCI_REG8(0x0b19), 0xfe },
	{ CCI_REG8(0x0b1a), 0x13 },
	{ CCI_REG8(0x0b1b), 0x00 },
	{ CCI_REG8(0x0b1c), 0x00 },
	{ CCI_REG8(0x0b1d), 0xfe },
	{ CCI_REG8(0x0b1e), 0x13 },
	{ CCI_REG8(0x0b1f), 0x00 },
	{ CCI_REG8(0x0b20), 0x9f },
	{ CCI_REG8(0x0b21), 0x1c },
	{ CCI_REG8(0x0b22), 0x13 },
	{ CCI_REG8(0x0b23), 0x00 },
	{ CCI_REG8(0x0b24), 0x00 },
	{ CCI_REG8(0x0b25), 0xfe },
	{ CCI_REG8(0x0b26), 0x13 },
	{ CCI_REG8(0x0b27), 0x00 },
	{ CCI_REG8(0x0b28), 0x00 },
	{ CCI_REG8(0x0b29), 0xfe },
	{ CCI_REG8(0x0b2a), 0x13 },
	{ CCI_REG8(0x0b2b), 0x00 },
	{ CCI_REG8(0x0b2c), 0x80 },
	{ CCI_REG8(0x0b2d), 0x1c },
	{ CCI_REG8(0x0b2e), 0x13 },
	{ CCI_REG8(0x0b2f), 0x00 },
	{ CCI_REG8(0x0b30), 0x30 },
	{ CCI_REG8(0x0b31), 0xfe },
	{ CCI_REG8(0x0b32), 0x13 },
	{ CCI_REG8(0x0b33), 0x00 },
	{ CCI_REG8(0x0b34), 0x00 },
	{ CCI_REG8(0x0b35), 0xfe },
	{ CCI_REG8(0x0b36), 0x13 },
	{ CCI_REG8(0x0b37), 0x00 },
	{ CCI_REG8(0x0b38), 0x9f },
	{ CCI_REG8(0x0b39), 0x1c },
	{ CCI_REG8(0x0b3a), 0x13 },
	{ CCI_REG8(0x0b3b), 0x00 },
	{ CCI_REG8(0x0b3c), 0x01 },
	{ CCI_REG8(0x0b3d), 0x14 },
	{ CCI_REG8(0x0b3e), 0x19 },
	{ CCI_REG8(0x0b3f), 0x00 },
	{ CCI_REG8(0x0b40), 0x01 },
	{ CCI_REG8(0x0b41), 0x34 },
	{ CCI_REG8(0x0b42), 0x19 },
	{ CCI_REG8(0x0b43), 0x00 },
	{ CCI_REG8(0x0b44), 0x01 },
	{ CCI_REG8(0x0b45), 0x54 },
	{ CCI_REG8(0x0b46), 0x19 },
	{ CCI_REG8(0x0b47), 0x00 },
	{ CCI_REG8(0x0b48), 0x01 },
	{ CCI_REG8(0x0b49), 0x74 },
	{ CCI_REG8(0x0b4a), 0x19 },
	{ CCI_REG8(0x0b4b), 0x00 },
	{ CCI_REG8(0x0b4c), 0x01 },
	{ CCI_REG8(0x0b4d), 0x94 },
	{ CCI_REG8(0x0b4e), 0x19 },
	{ CCI_REG8(0x0b4f), 0x00 },
	{ CCI_REG8(0x0b50), 0x0a },
	{ CCI_REG8(0x0b51), 0x02 },
	{ CCI_REG8(0x0b52), 0x19 },
	{ CCI_REG8(0x0b53), 0x00 },
	{ CCI_REG8(0x0b54), 0x10 },
	{ CCI_REG8(0x0b55), 0x84 },
	{ CCI_REG8(0x0b56), 0x11 },
	{ CCI_REG8(0x0b57), 0x00 },
	{ CCI_REG8(0x0b58), 0x1f },
	{ CCI_REG8(0x0b59), 0x81 },
	{ CCI_REG8(0x0b5a), 0x11 },
	{ CCI_REG8(0x0b5b), 0x00 },
	{ CCI_REG8(0x0b5c), 0x99 },
	{ CCI_REG8(0x0b5d), 0x02 },
	{ CCI_REG8(0x0b5e), 0x11 },
	{ CCI_REG8(0x0b5f), 0x00 },
	{ CCI_REG8(0x0b60), 0x00 },
	{ CCI_REG8(0x0b61), 0xfe },
	{ CCI_REG8(0x0b62), 0x73 },
	{ CCI_REG8(0x0b63), 0x00 },
	{ CCI_REG8(0x0b64), 0x00 },
	{ CCI_REG8(0x0b65), 0xfe },
	{ CCI_REG8(0x0b66), 0x73 },
	{ CCI_REG8(0x0b67), 0x00 },
	{ CCI_REG8(0x0b68), 0x00 },
	{ CCI_REG8(0x0b69), 0xfe },
	{ CCI_REG8(0x0b6a), 0x73 },
	{ CCI_REG8(0x0b6b), 0x00 },
	{ CCI_REG8(0x0b6c), 0xd9 },
	{ CCI_REG8(0x0b6d), 0x02 },
	{ CCI_REG8(0x0b6e), 0x71 },
	{ CCI_REG8(0x0b6f), 0x00 },
	{ CCI_REG8(0x0b70), 0x00 },
	{ CCI_REG8(0x0b71), 0xfe },
	{ CCI_REG8(0x0b72), 0x73 },
	{ CCI_REG8(0x0b73), 0x00 },
	{ CCI_REG8(0x0b74), 0x07 },
	{ CCI_REG8(0x0b75), 0x14 },
	{ CCI_REG8(0x0b76), 0x13 },
	{ CCI_REG8(0x0b77), 0x00 },
	{ CCI_REG8(0x0b78), 0x00 },
	{ CCI_REG8(0x0b79), 0x84 },
	{ CCI_REG8(0x0b7a), 0x11 },
	{ CCI_REG8(0x0b7b), 0x00 },
	{ CCI_REG8(0x0b7c), 0x00 },
	{ CCI_REG8(0x0b7d), 0x81 },
	{ CCI_REG8(0x0b7e), 0x71 },
	{ CCI_REG8(0x0b7f), 0x00 },
	{ CCI_REG8(0x0b80), 0xe0 },
	{ CCI_REG8(0x0b81), 0x1c },
	{ CCI_REG8(0x0b82), 0x13 },
	{ CCI_REG8(0x0b83), 0x00 },
	{ CCI_REG8(0x0b84), 0x00 },
	{ CCI_REG8(0x0b85), 0x14 },
	{ CCI_REG8(0x0b86), 0x19 },
	{ CCI_REG8(0x0b87), 0x00 },
	{ CCI_REG8(0x0b88), 0x00 },
	{ CCI_REG8(0x0b89), 0x34 },
	{ CCI_REG8(0x0b8a), 0x19 },
	{ CCI_REG8(0x0b8b), 0x00 },
	{ CCI_REG8(0x0b8c), 0x00 },
	{ CCI_REG8(0x0b8d), 0x54 },
	{ CCI_REG8(0x0b8e), 0x19 },
	{ CCI_REG8(0x0b8f), 0x00 },
	{ CCI_REG8(0x0b90), 0x00 },
	{ CCI_REG8(0x0b91), 0x74 },
	{ CCI_REG8(0x0b92), 0x19 },
	{ CCI_REG8(0x0b93), 0x00 },
	{ CCI_REG8(0x0b94), 0x00 },
	{ CCI_REG8(0x0b95), 0x94 },
	{ CCI_REG8(0x0b96), 0x19 },
	{ CCI_REG8(0x0b97), 0x00 },
	{ CCI_REG8(0x0b98), 0x00 },
	{ CCI_REG8(0x0b99), 0x01 },
	{ CCI_REG8(0x0b9a), 0x19 },
	{ CCI_REG8(0x0b9b), 0x00 },
	{ CCI_REG8(0x0b9c), 0x08 },
	{ CCI_REG8(0x0b9d), 0x02 },
	{ CCI_REG8(0x0b9e), 0x19 },
	{ CCI_REG8(0x0b9f), 0x00 },
	{ CCI_REG8(0x0ba0), 0x1a },
	{ CCI_REG8(0x0ba1), 0x62 },
	{ CCI_REG8(0x0ba2), 0x1f },
	{ CCI_REG8(0x0ba3), 0x00 },
	{ CCI_REG8(0x0ba4), 0x14 },
	{ CCI_REG8(0x0ba5), 0x34 },
	{ CCI_REG8(0x0ba6), 0x11 },
	{ CCI_REG8(0x0ba7), 0x00 },
	{ CCI_REG8(0x0ba8), 0x00 },
	{ CCI_REG8(0x0ba9), 0xbd },
	{ CCI_REG8(0x0baa), 0x1f },
	{ CCI_REG8(0x0bab), 0x00 },
	{ CCI_REG8(0x0aea), 0x2b },
	{ CCI_REG8(0x0ae9), 0x18 },
	{ CCI_REG8(0x0266), 0x03 },
	{ CCI_REG8(0x0ae8), 0x14 },
	{ CCI_REG8(0x05a0), 0xc1 },
	{ CCI_REG8(0x05ac), 0x00 },
	{ CCI_REG8(0x05ad), 0x01 },
	{ CCI_REG8(0x05ae), 0x00 },
	{ CCI_REG8(0x0800), 0x05 },
	{ CCI_REG8(0x0801), 0x06 },
	{ CCI_REG8(0x0802), 0x09 },
	{ CCI_REG8(0x0803), 0x0c },
	{ CCI_REG8(0x0804), 0x11 },
	{ CCI_REG8(0x0805), 0x17 },
	{ CCI_REG8(0x0806), 0x0f },
	{ CCI_REG8(0x0807), 0x8f },
	{ CCI_REG8(0x0808), 0x00 },
	{ CCI_REG8(0x0809), 0x9a },
	{ CCI_REG8(0x080a), 0x00 },
	{ CCI_REG8(0x080b), 0x9b },
	{ CCI_REG8(0x080c), 0x0e },
	{ CCI_REG8(0x080d), 0xd9 },
	{ CCI_REG8(0x080e), 0x0e },
	{ CCI_REG8(0x080f), 0xda },
	{ CCI_REG8(0x0810), 0x0e },
	{ CCI_REG8(0x0811), 0x0c },
	{ CCI_REG8(0x0812), 0x0e },
	{ CCI_REG8(0x0813), 0x0f },
	{ CCI_REG8(0x0814), 0x0e },
	{ CCI_REG8(0x0815), 0xa1 },
	{ CCI_REG8(0x0816), 0x0e },
	{ CCI_REG8(0x0817), 0x58 },
	{ CCI_REG8(0x0818), 0x0e },
	{ CCI_REG8(0x0819), 0x73 },
	{ CCI_REG8(0x081a), 0x27 },
	{ CCI_REG8(0x081b), 0x01 },
	{ CCI_REG8(0x081c), 0x00 },
	{ CCI_REG8(0x081d), 0x02 },
	{ CCI_REG8(0x081e), 0x10 },
	{ CCI_REG8(0x081f), 0x02 },
	{ CCI_REG8(0x0820), 0x10 },
	{ CCI_REG8(0x0821), 0x30 },
	{ CCI_REG8(0x0822), 0x10 },
	{ CCI_REG8(0x0823), 0x10 },
	{ CCI_REG8(0x0824), 0x37 },
	{ CCI_REG8(0x0825), 0x01 },
	{ CCI_REG8(0x0826), 0x00 },
	{ CCI_REG8(0x0827), 0x01 },
	{ CCI_REG8(0x0828), 0x28 },
	{ CCI_REG8(0x0829), 0x01 },
	{ CCI_REG8(0x082a), 0x28 },
	{ CCI_REG8(0x082b), 0x30 },
	{ CCI_REG8(0x082c), 0x10 },
	{ CCI_REG8(0x082d), 0x10 },
	{ CCI_REG8(0x082e), 0x47 },
	{ CCI_REG8(0x082f), 0x01 },
	{ CCI_REG8(0x0830), 0x00 },
	{ CCI_REG8(0x0831), 0x01 },
	{ CCI_REG8(0x0832), 0x2e },
	{ CCI_REG8(0x0833), 0x01 },
	{ CCI_REG8(0x0834), 0x2e },
	{ CCI_REG8(0x0835), 0x10 },
	{ CCI_REG8(0x0836), 0x10 },
	{ CCI_REG8(0x0837), 0x10 },
	{ CCI_REG8(0x0838), 0x56 },
	{ CCI_REG8(0x0839), 0x01 },
	{ CCI_REG8(0x083a), 0x00 },
	{ CCI_REG8(0x083b), 0x01 },
	{ CCI_REG8(0x083c), 0x26 },
	{ CCI_REG8(0x083d), 0x01 },
	{ CCI_REG8(0x083e), 0x26 },
	{ CCI_REG8(0x083f), 0x10 },
	{ CCI_REG8(0x0840), 0x10 },
	{ CCI_REG8(0x0841), 0x10 },
	{ CCI_REG8(0x0842), 0x66 },
	{ CCI_REG8(0x0843), 0x01 },
	{ CCI_REG8(0x0844), 0x00 },
	{ CCI_REG8(0x0845), 0x01 },
	{ CCI_REG8(0x0846), 0x1e },
	{ CCI_REG8(0x0847), 0x01 },
	{ CCI_REG8(0x0848), 0x1e },
	{ CCI_REG8(0x0849), 0x10 },
	{ CCI_REG8(0x084a), 0x0e },
	{ CCI_REG8(0x084b), 0x0e },
	{ CCI_REG8(0x084c), 0x65 },
	{ CCI_REG8(0x084d), 0x01 },
	{ CCI_REG8(0x084e), 0x00 },
	{ CCI_REG8(0x084f), 0x01 },
	{ CCI_REG8(0x0850), 0x14 },
	{ CCI_REG8(0x0851), 0x01 },
	{ CCI_REG8(0x0852), 0x14 },
	{ CCI_REG8(0x0853), 0x10 },
	{ CCI_REG8(0x0854), 0x0e },
	{ CCI_REG8(0x0855), 0x0e },
	{ CCI_REG8(0x0856), 0x65 },
	{ CCI_REG8(0x0857), 0x01 },
	{ CCI_REG8(0x0858), 0x00 },
	{ CCI_REG8(0x0859), 0x01 },
	{ CCI_REG8(0x085a), 0x0a },
	{ CCI_REG8(0x085b), 0x01 },
	{ CCI_REG8(0x085c), 0x0a },
	{ CCI_REG8(0x085d), 0x10 },
	{ CCI_REG8(0x085e), 0x12 },
	{ CCI_REG8(0x085f), 0x12 },
	{ CCI_REG8(0x0860), 0x00 },
	{ CCI_REG8(0x0861), 0x00 },
	{ CCI_REG8(0x0862), 0x00 },
	{ CCI_REG8(0x0863), 0x00 },
	{ CCI_REG8(0x0864), 0x00 },
	{ CCI_REG8(0x0865), 0x00 },
	{ CCI_REG8(0x0866), 0x00 },
	{ CCI_REG8(0x0867), 0x01 },
	{ CCI_REG8(0x0868), 0x00 },
	{ CCI_REG8(0x0869), 0x01 },
	{ CCI_REG8(0x086a), 0x03 },
	{ CCI_REG8(0x086b), 0x01 },
	{ CCI_REG8(0x086c), 0x54 },
	{ CCI_REG8(0x086d), 0x00 },
	{ CCI_REG8(0x086e), 0x04 },
	{ CCI_REG8(0x086f), 0x01 },
	{ CCI_REG8(0x0870), 0xdd },
	{ CCI_REG8(0x0871), 0x00 },
	{ CCI_REG8(0x0872), 0x05 },
	{ CCI_REG8(0x0873), 0x02 },
	{ CCI_REG8(0x0874), 0xa9 },
	{ CCI_REG8(0x0875), 0x00 },
	{ CCI_REG8(0x0876), 0x06 },
	{ CCI_REG8(0x0877), 0x03 },
	{ CCI_REG8(0x0878), 0xbc },
	{ CCI_REG8(0x0879), 0x00 },
	{ CCI_REG8(0x087a), 0x07 },
	{ CCI_REG8(0x087b), 0x05 },
	{ CCI_REG8(0x087c), 0x46 },
	{ CCI_REG8(0x087d), 0x04 },
	{ CCI_REG8(0x087e), 0x97 },
	{ CCI_REG8(0x087f), 0x07 },
	{ CCI_REG8(0x0880), 0x8a },
	{ CCI_REG8(0x0881), 0x08 },
	{ CCI_REG8(0x0882), 0x07 },
	{ CCI_REG8(0x05ae), 0x00 },
	{ CCI_REG8(0x05ac), 0x01 },
	{ CCI_REG8(0x05a5), 0x00 },
	{ CCI_REG8(0x05a6), 0x00 },
	{ CCI_REG8(0x05a3), 0x07 },
	{ CCI_REG8(0x05a4), 0x0a },
	{ CCI_REG8(0x0590), 0x00 },
	{ CCI_REG8(0x0591), 0x60 },
	{ CCI_REG8(0x05ab), 0x07 },
	{ CCI_REG8(0x020a), 0x04 },
	{ CCI_REG8(0x05a0), 0xc1 },
	{ CCI_REG8(0x0d80), 0x30 },
	{ CCI_REG8(0x0d81), 0x2e },
	{ CCI_REG8(0x0d82), 0x28 },
	{ CCI_REG8(0x0d83), 0x20 },
	{ CCI_REG8(0x0d84), 0x1c },
	{ CCI_REG8(0x0d85), 0x18 },
	{ CCI_REG8(0x0d86), 0x60 },
	{ CCI_REG8(0x0d87), 0xe0 },
	{ CCI_REG8(0x0d88), 0x08 },
	{ CCI_REG8(0x0d89), 0x06 },
	{ CCI_REG8(0x0d8a), 0x20 },
	{ CCI_REG8(0x0d8b), 0x30 },
	{ CCI_REG8(0x0d8c), 0x0a },
	{ CCI_REG8(0x0d8d), 0x10 },
	{ CCI_REG8(0x0d8e), 0x16 },
	{ CCI_REG8(0x0d8f), 0x60 },
	{ CCI_REG8(0x0d90), 0x33 },
	{ CCI_REG8(0x0d91), 0x33 },
	{ CCI_REG8(0x0d92), 0x33 },
	{ CCI_REG8(0x0d93), 0x43 },
	{ CCI_REG8(0x0d94), 0x33 },
	{ CCI_REG8(0x0d95), 0x33 },
	{ CCI_REG8(0x0d96), 0x22 },
	{ CCI_REG8(0x0d97), 0x22 },
	{ CCI_REG8(0x0d98), 0x00 },
	{ CCI_REG8(0x00cc), 0x03 },
	{ CCI_REG8(0x00ce), 0x09 },
	{ CCI_REG8(0x00c0), 0x18 },
	{ CCI_REG8(0x00c1), 0x00 },
	{ CCI_REG8(0x00c2), 0x35 },
	{ CCI_REG8(0x00c3), 0x10 },
	{ CCI_REG8(0x00c9), 0x18 },
	{ CCI_REG8(0x00ca), 0x00 },
	{ CCI_REG8(0x00cb), 0x08 },
	{ CCI_REG8(0x00c4), 0x10 },
	{ CCI_REG8(0x00f4), 0x08 },
	{ CCI_REG8(0x0040), 0x22 },
	{ CCI_REG8(0x0030), 0x0f },
	{ CCI_REG8(0x0031), 0xf0 },
	{ CCI_REG8(0x0032), 0x00 },
	{ CCI_REG8(0x0033), 0x0f },
	{ CCI_REG8(0x0041), 0x20 },
	{ CCI_REG8(0x0043), 0x00 },
	{ CCI_REG8(0x0044), 0x46 },
	{ CCI_REG8(0x0096), 0x20 },
	{ CCI_REG8(0x0098), 0x40 },
	{ CCI_REG8(0x0097), 0x03 },
	{ CCI_REG8(0x0070), 0x01 },
	{ CCI_REG8(0x0071), 0x81 },
	{ CCI_REG8(0x0072), 0x87 },
	{ CCI_REG8(0x0089), 0x04 },
	{ CCI_REG8(0x0080), 0xd0 },
	{ CCI_REG8(0x0073), 0x01 },
	{ CCI_REG8(0x0074), 0x00 },
	{ CCI_REG8(0x0075), 0x10 },
	{ CCI_REG8(0x00d3), 0x23 },
	{ CCI_REG8(0x00ec), 0x00 },
	{ CCI_REG8(0x00ed), 0x20 },
	{ CCI_REG8(0x00ee), 0x00 },
	{ CCI_REG8(0x00ef), 0x20 },
	{ CCI_REG8(0x00f0), 0x0c },
	{ CCI_REG8(0x00f1), 0x20 },
	{ CCI_REG8(0x00f2), 0x08 },
	{ CCI_REG8(0x00f3), 0x20 },
	{ CCI_REG8(0x00dc), 0x00 },
	{ CCI_REG8(0x00dd), 0x20 },
	{ CCI_REG8(0x00de), 0x00 },
	{ CCI_REG8(0x00df), 0x20 },
	{ CCI_REG8(0x00e0), 0x0c },
	{ CCI_REG8(0x00e1), 0x20 },
	{ CCI_REG8(0x00e2), 0x08 },
	{ CCI_REG8(0x00e3), 0x20 },
	{ CCI_REG8(0x0145), 0x80 },
	{ CCI_REG8(0x0147), 0xa0 },
	{ CCI_REG8(0x0142), 0x00 },
	{ CCI_REG8(0x0140), 0x80 },
	{ CCI_REG8(0x0107), 0x00 },
	{ CCI_REG8(0x0109), 0x0c },
	{ CCI_REG8(0x0123), 0x23 },
	{ CCI_REG8(0x0124), 0x01 },
	{ CCI_REG8(0x0125), 0x02 },
	{ CCI_REG8(0x00a0), 0x03 },
	{ CCI_REG8(0x00d2), 0x00 },
	{ CCI_REG8(0x009a), 0x01 },
	{ CCI_REG8(0x009b), 0x00 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0206), 0x00 },
	{ CCI_REG8(0x05cf), 0x03 },
	{ CCI_REG8(0x05d0), 0x83 },
	{ CCI_REG8(0x05d3), 0x3f },
	{ CCI_REG8(0x05d4), 0x3d },
	{ CCI_REG8(0x05cc), 0x1a },
	{ CCI_REG8(0x05d1), 0x1c },
	{ CCI_REG8(0x0f33), 0x00 },
	{ CCI_REG8(0x0f30), 0x00 },
	{ CCI_REG8(0x0f31), 0x08 },
	{ CCI_REG8(0x0f32), 0xa4 },
	{ CCI_REG8(0x0f34), 0x3f },
	{ CCI_REG8(0x0f4b), 0x00 },
	{ CCI_REG8(0x0f4c), 0x3f },
	{ CCI_REG8(0x0f37), 0x23 },
	{ CCI_REG8(0x0f50), 0x23 },
	{ CCI_REG8(0x0255), 0xe4 },
	{ CCI_REG8(0x0d50), 0xd6 },
	{ CCI_REG8(0x0d51), 0xd6 },
	{ CCI_REG8(0x0d52), 0xd5 },
	{ CCI_REG8(0x0d53), 0xcd },
	{ CCI_REG8(0x0d54), 0xc3 },
	{ CCI_REG8(0x0d55), 0xba },
	{ CCI_REG8(0x0d56), 0xb4 },
	{ CCI_REG8(0x0d57), 0xaa },
	{ CCI_REG8(0x0d58), 0xa1 },
	{ CCI_REG8(0x0d59), 0x97 },
	{ CCI_REG8(0x0d5a), 0x8e },
	{ CCI_REG8(0x0d5b), 0x87 },
	{ CCI_REG8(0x0d5c), 0x80 },
	{ CCI_REG8(0x0d5d), 0x7a },
	{ CCI_REG8(0x0d5e), 0x74 },
	{ CCI_REG8(0x0d5f), 0x70 },
	{ CCI_REG8(0x0d60), 0x6b },
	{ CCI_REG8(0x0d61), 0x67 },
	{ CCI_REG8(0x0d62), 0x64 },
	{ CCI_REG8(0x0d63), 0x60 },
	{ CCI_REG8(0x0d64), 0x5d },
	{ CCI_REG8(0x0d65), 0x5a },
	{ CCI_REG8(0x0d66), 0x5a },
	{ CCI_REG8(0x0d67), 0x5a },
	{ CCI_REG8(0x0d68), 0x5a },
	{ CCI_REG8(0x0d69), 0x5a },
	{ CCI_REG8(0x0d6a), 0x5a },
	{ CCI_REG8(0x0d6b), 0x5a },
	{ CCI_REG8(0x0d6c), 0x5a },
	{ CCI_REG8(0x0d6d), 0x5a },
	{ CCI_REG8(0x0d6e), 0x5a },
	{ CCI_REG8(0x0d6f), 0x5a },
	{ CCI_REG8(0x0d70), 0x5a },
	{ CCI_REG8(0x0d71), 0x07 },
	{ CCI_REG8(0x0d73), 0x01 },
	{ CCI_REG8(0x0d74), 0x00 },
	{ CCI_REG8(0x0d75), 0x00 },
	{ CCI_REG8(0x0d76), 0x40 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x08 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x70 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x30 },
	{ CCI_REG8(0x0113), 0x02 },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0119), 0x04 },
	{ CCI_REG8(0x0128), 0x2b },
	{ CCI_REG8(0x0182), 0x20 },
	{ CCI_REG8(0x0181), 0x00 },
	{ CCI_REG8(0x0184), 0x10 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x0903), 0x06 },
	{ CCI_REG8(0x0914), 0x01 },
	{ CCI_REG8(0x0934), 0x01 },
	{ CCI_REG8(0x0954), 0x01 },
	{ CCI_REG8(0x0974), 0x01 },
	{ CCI_REG8(0x0994), 0x01 },
	{ CCI_REG8(0x096b), 0x9f },
	{ CCI_REG8(0x0190), 0x00 },
	{ CCI_REG8(0x01a5), 0x0a },
	{ CCI_REG8(0x01a4), 0x02 },
	{ CCI_REG8(0x01a2), 0x0b },
	{ CCI_REG8(0x01a3), 0x30 },
	{ CCI_REG8(0x01a6), 0x0d },
	{ CCI_REG8(0x01a1), 0x0e },
	{ CCI_REG8(0x01a9), 0x0b },
	{ CCI_REG8(0x01aa), 0x12 },
	{ CCI_REG8(0x01ab), 0x0c },
	{ CCI_REG8(0x01a7), 0x17 },
	{ CCI_REG8(0x00a4), 0x80 },
	{ CCI_REG8(0x0a90), 0x00 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
};

static const struct cci_reg_sequence gc13a2_mode_4208x3120_regs[] = {
	{ CCI_REG8(0x031c), 0x20 },
	{ CCI_REG8(0x0fbd), 0x04 },
	{ CCI_REG8(0x0900), 0x10 },
	{ CCI_REG8(0x0136), 0x02 },
	{ CCI_REG8(0x013c), 0x00 },
	{ CCI_REG8(0x013d), 0x7c },
	{ CCI_REG8(0x013e), 0x10 },
	{ CCI_REG8(0x0135), 0x02 },
	{ CCI_REG8(0x0137), 0x77 },
	{ CCI_REG8(0x0f61), 0x02 },
	{ CCI_REG8(0x0f63), 0x00 },
	{ CCI_REG8(0x0f64), 0xac },
	{ CCI_REG8(0x0f66), 0x77 },
	{ CCI_REG8(0x0f65), 0x50 },
	{ CCI_REG8(0x0fbe), 0xf7 },
	{ CCI_REG8(0x0314), 0x01 },
	{ CCI_REG8(0x0315), 0xd8 },
	{ CCI_REG8(0x031a), 0x06 },
	{ CCI_REG8(0x013f), 0x00 },
	{ CCI_REG8(0x0901), 0x1f },
	{ CCI_REG8(0x0134), 0x54 },
	{ CCI_REG8(0x0f62), 0x1b },
	{ CCI_REG8(0x031c), 0xe0 },
	{ CCI_REG8(0x0f88), 0x33 },
	{ CCI_REG8(0x0f87), 0x8c },
	{ CCI_REG8(0x0f8c), 0x2f },
	{ CCI_REG8(0x0f8e), 0x04 },
	{ CCI_REG8(0x0fbd), 0x04 },
	{ CCI_REG8(0x0218), 0x00 },
	{ CCI_REG8(0x0580), 0x00 },
	{ CCI_REG8(0x008b), 0x08 },
	{ CCI_REG8(0x008c), 0x00 },
	{ CCI_REG8(0x008e), 0x30 },
	{ CCI_REG8(0x008f), 0x00 },
	{ CCI_REG8(0x0087), 0x50 },
	{ CCI_REG8(0x0af4), 0x68 },
	{ CCI_REG8(0x0510), 0x01 },
	{ CCI_REG8(0x0f0a), 0x00 },
	{ CCI_REG8(0x0f0b), 0x04 },
	{ CCI_REG8(0x0f0c), 0x04 },
	{ CCI_REG8(0x0f0d), 0x24 },
	{ CCI_REG8(0x0faa), 0x00 },
	{ CCI_REG8(0x0fab), 0x04 },
	{ CCI_REG8(0x0fac), 0x04 },
	{ CCI_REG8(0x0fad), 0x24 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x30 },
	{ CCI_REG8(0x0348), 0x10 },
	{ CCI_REG8(0x0349), 0x80 },
	{ CCI_REG8(0x034a), 0x0c },
	{ CCI_REG8(0x034b), 0x40 },
	{ CCI_REG8(0x0f25), 0x14 },
	{ CCI_REG8(0x0f45), 0x14 },
	{ CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0x64 },
	{ CCI_REG8(0x0342), 0x08 },
	{ CCI_REG8(0x0343), 0x40 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0xb0 },
	{ CCI_REG8(0x0226), 0x0c },
	{ CCI_REG8(0x0227), 0x60 },
	{ CCI_REG8(0x0225), 0x04 },
	{ CCI_REG8(0x0254), 0x40 },
	{ CCI_REG8(0x0219), 0x44 },
	{ CCI_REG8(0x021a), 0x17 },
	{ CCI_REG8(0x021d), 0x02 },
	{ CCI_REG8(0x0220), 0x04 },
	{ CCI_REG8(0x0221), 0x02 },
	{ CCI_REG8(0x00aa), 0x00 },
	{ CCI_REG8(0x00ab), 0x00 },
	{ CCI_REG8(0x00d3), 0x23 },
	{ CCI_REG8(0x00ec), 0x00 },
	{ CCI_REG8(0x00ed), 0x20 },
	{ CCI_REG8(0x00ee), 0x00 },
	{ CCI_REG8(0x00ef), 0x20 },
	{ CCI_REG8(0x00f0), 0x0c },
	{ CCI_REG8(0x00f1), 0x20 },
	{ CCI_REG8(0x00f2), 0x08 },
	{ CCI_REG8(0x00f3), 0x20 },
	{ CCI_REG8(0x00dc), 0x00 },
	{ CCI_REG8(0x00dd), 0x20 },
	{ CCI_REG8(0x00de), 0x00 },
	{ CCI_REG8(0x00df), 0x20 },
	{ CCI_REG8(0x00e0), 0x0c },
	{ CCI_REG8(0x00e1), 0x20 },
	{ CCI_REG8(0x00e2), 0x08 },
	{ CCI_REG8(0x00e3), 0x20 },
	{ CCI_REG8(0x0145), 0x80 },
	{ CCI_REG8(0x0147), 0xa0 },
	{ CCI_REG8(0x0142), 0x00 },
	{ CCI_REG8(0x0140), 0x80 },
	{ CCI_REG8(0x0107), 0x00 },
	{ CCI_REG8(0x0109), 0x0c },
	{ CCI_REG8(0x0123), 0x23 },
	{ CCI_REG8(0x0124), 0x01 },
	{ CCI_REG8(0x0125), 0x02 },
	{ CCI_REG8(0x00a0), 0x03 },
	{ CCI_REG8(0x00d2), 0x01 },
	{ CCI_REG8(0x009a), 0x01 },
	{ CCI_REG8(0x009b), 0x00 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0206), 0x00 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x08 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x70 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x30 },
	{ CCI_REG8(0x0113), 0x02 },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0119), 0x04 },
	{ CCI_REG8(0x0128), 0x2b },
	{ CCI_REG8(0x0182), 0x20 },
	{ CCI_REG8(0x0181), 0x00 },
	{ CCI_REG8(0x0184), 0x10 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x0903), 0x0c },
	{ CCI_REG8(0x0914), 0x01 },
	{ CCI_REG8(0x0934), 0x01 },
	{ CCI_REG8(0x0954), 0x01 },
	{ CCI_REG8(0x0974), 0x01 },
	{ CCI_REG8(0x0994), 0x01 },
	{ CCI_REG8(0x096b), 0x9f },
	{ CCI_REG8(0x0190), 0x00 },
	{ CCI_REG8(0x01a5), 0x0a },
	{ CCI_REG8(0x01a4), 0x02 },
	{ CCI_REG8(0x01a2), 0x0b },
	{ CCI_REG8(0x01a3), 0x30 },
	{ CCI_REG8(0x01a6), 0x0d },
	{ CCI_REG8(0x01a1), 0x0e },
	{ CCI_REG8(0x01a9), 0x0b },
	{ CCI_REG8(0x01aa), 0x12 },
	{ CCI_REG8(0x01ab), 0x0c },
	{ CCI_REG8(0x01a7), 0x17 },
	{ CCI_REG8(0x0a70), 0x80 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a90), 0x41 },
	{ CCI_REG8(0x0a94), 0x80 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0af6), 0x20 },
	{ CCI_REG8(0x0b00), 0x04 },
	{ CCI_REG8(0x00a4), 0x80 },
	{ CCI_REG8(0x0a90), 0x00 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x30 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x30 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0083), 0x00 },
};

static const struct cci_reg_sequence gc13a2_mode_2104x1560_regs[] = {
	{ CCI_REG8(0x031c), 0x20 },
	{ CCI_REG8(0x0fbd), 0x04 },
	{ CCI_REG8(0x0900), 0x10 },
	{ CCI_REG8(0x0136), 0x02 },
	{ CCI_REG8(0x013c), 0x00 },
	{ CCI_REG8(0x013d), 0x7c },
	{ CCI_REG8(0x013e), 0x10 },
	{ CCI_REG8(0x0135), 0x06 },
	{ CCI_REG8(0x0137), 0x77 },
	{ CCI_REG8(0x0f61), 0x02 },
	{ CCI_REG8(0x0f63), 0x00 },
	{ CCI_REG8(0x0f64), 0xac },
	{ CCI_REG8(0x0f66), 0x77 },
	{ CCI_REG8(0x0f65), 0x50 },
	{ CCI_REG8(0x0fbe), 0xf7 },
	{ CCI_REG8(0x0314), 0x01 },
	{ CCI_REG8(0x0315), 0xd8 },
	{ CCI_REG8(0x031a), 0x06 },
	{ CCI_REG8(0x013f), 0x00 },
	{ CCI_REG8(0x0901), 0x1f },
	{ CCI_REG8(0x0134), 0x54 },
	{ CCI_REG8(0x0f62), 0x1b },
	{ CCI_REG8(0x031c), 0xe0 },
	{ CCI_REG8(0x0f88), 0x33 },
	{ CCI_REG8(0x0f87), 0x8c },
	{ CCI_REG8(0x0f8c), 0x2f },
	{ CCI_REG8(0x0f8e), 0x04 },
	{ CCI_REG8(0x0fbd), 0x24 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0580), 0x01 },
	{ CCI_REG8(0x008b), 0x09 },
	{ CCI_REG8(0x008c), 0x01 },
	{ CCI_REG8(0x008e), 0x30 },
	{ CCI_REG8(0x008f), 0x00 },
	{ CCI_REG8(0x0087), 0x50 },
	{ CCI_REG8(0x0af4), 0x68 },
	{ CCI_REG8(0x0510), 0x01 },
	{ CCI_REG8(0x0f0a), 0x00 },
	{ CCI_REG8(0x0f0b), 0x04 },
	{ CCI_REG8(0x0f0c), 0x04 },
	{ CCI_REG8(0x0f0d), 0x24 },
	{ CCI_REG8(0x0faa), 0x00 },
	{ CCI_REG8(0x0fab), 0x04 },
	{ CCI_REG8(0x0fac), 0x04 },
	{ CCI_REG8(0x0fad), 0x24 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x30 },
	{ CCI_REG8(0x0348), 0x10 },
	{ CCI_REG8(0x0349), 0x80 },
	{ CCI_REG8(0x034a), 0x0c },
	{ CCI_REG8(0x034b), 0x40 },
	{ CCI_REG8(0x0f25), 0x14 },
	{ CCI_REG8(0x0f45), 0x14 },
	{ CCI_REG8(0x0202), 0x05 },
	{ CCI_REG8(0x0203), 0x64 },
	{ CCI_REG8(0x0342), 0x08 },
	{ CCI_REG8(0x0343), 0x40 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0xa8 },
	{ CCI_REG8(0x0226), 0x0c },
	{ CCI_REG8(0x0227), 0x58 },
	{ CCI_REG8(0x0225), 0x04 },
	{ CCI_REG8(0x0254), 0x40 },
	{ CCI_REG8(0x0219), 0x44 },
	{ CCI_REG8(0x021a), 0x03 },
	{ CCI_REG8(0x021d), 0x01 },
	{ CCI_REG8(0x0220), 0x02 },
	{ CCI_REG8(0x0221), 0x01 },
	{ CCI_REG8(0x00aa), 0x00 },
	{ CCI_REG8(0x00ab), 0x00 },
	{ CCI_REG8(0x00d3), 0x23 },
	{ CCI_REG8(0x00ec), 0x00 },
	{ CCI_REG8(0x00ed), 0x20 },
	{ CCI_REG8(0x00ee), 0x00 },
	{ CCI_REG8(0x00ef), 0x20 },
	{ CCI_REG8(0x00f0), 0x0c },
	{ CCI_REG8(0x00f1), 0x20 },
	{ CCI_REG8(0x00f2), 0x08 },
	{ CCI_REG8(0x00f3), 0x20 },
	{ CCI_REG8(0x00dc), 0x00 },
	{ CCI_REG8(0x00dd), 0x20 },
	{ CCI_REG8(0x00de), 0x00 },
	{ CCI_REG8(0x00df), 0x20 },
	{ CCI_REG8(0x00e0), 0x0c },
	{ CCI_REG8(0x00e1), 0x20 },
	{ CCI_REG8(0x00e2), 0x08 },
	{ CCI_REG8(0x00e3), 0x20 },
	{ CCI_REG8(0x0145), 0x80 },
	{ CCI_REG8(0x0147), 0xa0 },
	{ CCI_REG8(0x0142), 0x00 },
	{ CCI_REG8(0x0140), 0x80 },
	{ CCI_REG8(0x0107), 0x00 },
	{ CCI_REG8(0x0109), 0x0c },
	{ CCI_REG8(0x0123), 0x00 },
	{ CCI_REG8(0x0124), 0x01 },
	{ CCI_REG8(0x0125), 0x02 },
	{ CCI_REG8(0x00a0), 0x03 },
	{ CCI_REG8(0x00d2), 0x01 },
	{ CCI_REG8(0x009a), 0x01 },
	{ CCI_REG8(0x009b), 0x00 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0206), 0x00 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x04 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x04 },
	{ CCI_REG8(0x034c), 0x08 },
	{ CCI_REG8(0x034d), 0x38 },
	{ CCI_REG8(0x034e), 0x06 },
	{ CCI_REG8(0x034f), 0x18 },
	{ CCI_REG8(0x0113), 0x02 },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0119), 0x08 },
	{ CCI_REG8(0x0128), 0x2b },
	{ CCI_REG8(0x0182), 0x20 },
	{ CCI_REG8(0x0181), 0x00 },
	{ CCI_REG8(0x0184), 0x10 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x0903), 0x06 },
	{ CCI_REG8(0x0914), 0x01 },
	{ CCI_REG8(0x0934), 0x01 },
	{ CCI_REG8(0x0954), 0x01 },
	{ CCI_REG8(0x0974), 0x01 },
	{ CCI_REG8(0x0994), 0x01 },
	{ CCI_REG8(0x096b), 0x9f },
	{ CCI_REG8(0x0190), 0x00 },
	{ CCI_REG8(0x01a5), 0x0f },
	{ CCI_REG8(0x01a4), 0x02 },
	{ CCI_REG8(0x01a2), 0x05 },
	{ CCI_REG8(0x01a3), 0x13 },
	{ CCI_REG8(0x01a6), 0x06 },
	{ CCI_REG8(0x01a1), 0x06 },
	{ CCI_REG8(0x01a9), 0x05 },
	{ CCI_REG8(0x01aa), 0x08 },
	{ CCI_REG8(0x01ab), 0x06 },
	{ CCI_REG8(0x01a7), 0x10 },
	{ CCI_REG8(0x0a70), 0x80 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a90), 0x41 },
	{ CCI_REG8(0x0a94), 0x80 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0af6), 0x20 },
	{ CCI_REG8(0x0b00), 0x24 },
	{ CCI_REG8(0x00a4), 0x80 },
	{ CCI_REG8(0x0a90), 0x00 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x30 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x30 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0083), 0x00 },
};

static const struct gc13a2_mode gc13a2_modes[] = {
	{
		.width = 4208,
		.height = 3120,
		.hts = 4224,
		.vts = 3248,
		.pixel_rate = 412800000,
		.link_freq = 0,
		.regs = gc13a2_mode_4208x3120_regs,
		.num_regs = ARRAY_SIZE(gc13a2_mode_4208x3120_regs),
	},
	{
		.width = 2104,
		.height = 1560,
		.hts = 4224,
		.vts = 3240,
		.pixel_rate = 412800000,
		.link_freq = 1,
		.regs = gc13a2_mode_2104x1560_regs,
		.num_regs = ARRAY_SIZE(gc13a2_mode_2104x1560_regs),
	},
};

static inline struct gc13a2 *to_gc13a2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc13a2, sd);
}

static bool gc13a2_mode_supported(const void *entry, size_t index,
				  const void *context)
{
	const struct gc13a2_mode *mode = entry;
	const struct gc13a2 *sensor = context;

	return sensor->link_freq_bitmap & BIT(mode->link_freq);
}

static const struct gc13a2_mode *gc13a2_find_mode(struct gc13a2 *sensor,
						  u32 width, u32 height)
{
	return v4l2_find_nearest_size_conditional(gc13a2_modes,
						  ARRAY_SIZE(gc13a2_modes),
						  width, height, width, height,
						  gc13a2_mode_supported,
						  sensor);
}

static int gc13a2_power_on(struct device *dev)
{
	struct gc13a2 *sensor = to_gc13a2(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies),
				    sensor->supplies);
	if (ret) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	fsleep(5 * USEC_PER_MSEC);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		dev_err(dev, "failed to enable clock: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies),
				       sensor->supplies);
		return ret;
	}

	fsleep(1 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	fsleep(5 * USEC_PER_MSEC);

	return 0;
}

static int gc13a2_power_off(struct device *dev)
{
	struct gc13a2 *sensor = to_gc13a2(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	fsleep(1 * USEC_PER_MSEC);
	clk_disable_unprepare(sensor->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);

	return 0;
}

/* The exposure has to end before the frame does */
static int gc13a2_update_exposure_range(struct gc13a2 *sensor, u32 height,
					u32 vblank)
{
	s64 max = height + vblank - GC13A2_EXPOSURE_MARGIN;

	return __v4l2_ctrl_modify_range(sensor->exposure, GC13A2_EXPOSURE_MIN,
					max, 1,
					min(max, GC13A2_EXPOSURE_DEFAULT));
}

static int gc13a2_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc13a2 *sensor = container_of(ctrl->handler, struct gc13a2,
					     ctrls);
	const struct v4l2_mbus_framefmt *format;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&sensor->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = gc13a2_update_exposure_range(sensor, format->height,
						   ctrl->val);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC13A2_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, GC13A2_REG_FRAME_LENGTH,
			  format->height + ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		/* The three lowest bits of the register are not used */
		cci_write(sensor->regmap, GC13A2_REG_GAIN, ctrl->val << 3,
			  &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc13a2_ctrl_ops = {
	.s_ctrl = gc13a2_set_ctrl,
};

static int gc13a2_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc13a2 *sensor = to_gc13a2(sd);
	const struct v4l2_mbus_framefmt *format;
	const struct gc13a2_mode *mode;
	int ret;

	format = v4l2_subdev_state_get_format(state, 0);
	mode = gc13a2_find_mode(sensor, format->width, format->height);

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	cci_multi_reg_write(sensor->regmap, gc13a2_init_regs,
			    ARRAY_SIZE(gc13a2_init_regs), &ret);
	cci_multi_reg_write(sensor->regmap, mode->regs, mode->num_regs, &ret);
	if (ret) {
		dev_err(sensor->dev, "failed to write mode registers: %d\n",
			ret);
		goto err_rpm_put;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_rpm_put;

	cci_write(sensor->regmap, GC13A2_REG_MODE, GC13A2_MODE_STREAMING, &ret);
	if (ret) {
		dev_err(sensor->dev, "failed to start streaming: %d\n", ret);
		goto err_rpm_put;
	}

	return 0;

err_rpm_put:
	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static int gc13a2_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc13a2 *sensor = to_gc13a2(sd);
	int ret = 0;

	cci_write(sensor->regmap, GC13A2_REG_MODE, GC13A2_MODE_STANDBY, &ret);
	if (ret)
		dev_err(sensor->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static int gc13a2_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC13A2_MBUS_CODE;

	return 0;
}

static int gc13a2_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct gc13a2 *sensor = to_gc13a2(sd);
	unsigned int index = fse->index;
	unsigned int i;

	if (fse->code != GC13A2_MBUS_CODE)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(gc13a2_modes); i++) {
		const struct gc13a2_mode *mode = &gc13a2_modes[i];

		if (!gc13a2_mode_supported(mode, i, sensor))
			continue;

		if (index--)
			continue;

		fse->min_width = mode->width;
		fse->max_width = mode->width;
		fse->min_height = mode->height;
		fse->max_height = mode->height;

		return 0;
	}

	return -EINVAL;
}

static int gc13a2_set_timing(struct gc13a2 *sensor,
			     const struct gc13a2_mode *mode)
{
	u32 hblank = mode->hts - mode->width;
	u32 vblank = mode->vts - mode->height;
	u32 vblank_max = GC13A2_VTS_MAX - mode->height;
	int ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->vblank, vblank, vblank_max, 1,
				       vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	if (ret)
		return ret;

	/* The height can change even if the blanking does not */
	return gc13a2_update_exposure_range(sensor, mode->height, vblank);
}

static int gc13a2_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct gc13a2 *sensor = to_gc13a2(sd);
	const struct gc13a2_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = gc13a2_find_mode(sensor, fmt->format.width, fmt->format.height);

	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = GC13A2_MBUS_CODE;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	return gc13a2_set_timing(sensor, mode);
}

static int gc13a2_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		/* The smaller mode bins pixels of the whole array */
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = GC13A2_WIDTH;
		sel->r.height = GC13A2_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gc13a2_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = GC13A2_WIDTH,
			.height = GC13A2_HEIGHT,
		},
	};

	return gc13a2_set_fmt(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops gc13a2_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc13a2_pad_ops = {
	.enum_mbus_code = gc13a2_enum_mbus_code,
	.enum_frame_size = gc13a2_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc13a2_set_fmt,
	.get_selection = gc13a2_get_selection,
	.enable_streams = gc13a2_enable_streams,
	.disable_streams = gc13a2_disable_streams,
};

static const struct v4l2_subdev_ops gc13a2_subdev_ops = {
	.video = &gc13a2_video_ops,
	.pad = &gc13a2_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc13a2_internal_ops = {
	.init_state = gc13a2_init_state,
};

static int gc13a2_init_controls(struct gc13a2 *sensor)
{
	const struct gc13a2_mode *mode = gc13a2_find_mode(sensor, GC13A2_WIDTH,
							  GC13A2_HEIGHT);
	const struct v4l2_ctrl_ops *ops = &gc13a2_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 exposure_max, hblank, vblank;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);

	sensor->link_freq =
		v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(gc13a2_link_freqs) - 1,
				       mode->link_freq, gc13a2_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate,
					       mode->pixel_rate, 1,
					       mode->pixel_rate);

	hblank = mode->hts - mode->width;
	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	sensor->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK, vblank,
					   GC13A2_VTS_MAX - mode->height, 1,
					   vblank);

	exposure_max = mode->vts - GC13A2_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					     GC13A2_EXPOSURE_MIN, exposure_max,
					     1, GC13A2_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN, GC13A2_GAIN_MIN,
			  GC13A2_GAIN_MAX, 1, GC13A2_GAIN_MIN);

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

static int gc13a2_identify(struct gc13a2 *sensor)
{
	u64 id;
	int ret = 0;

	cci_read(sensor->regmap, GC13A2_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "failed to read chip id\n");

	if (id != GC13A2_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int gc13a2_parse_endpoint(struct gc13a2 *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!ep)
		return dev_err_probe(sensor->dev, -ENXIO,
				     "no endpoint found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != GC13A2_DATA_LANES) {
		ret = dev_err_probe(sensor->dev, -EINVAL,
				    "%u data lanes are not supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gc13a2_link_freqs,
				       ARRAY_SIZE(gc13a2_link_freqs),
				       &sensor->link_freq_bitmap);

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int gc13a2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc13a2 *sensor;
	unsigned long rate;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc_obj(dev, *sensor);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;

	ret = gc13a2_parse_endpoint(sensor);
	if (ret)
		return ret;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to initialize CCI\n");

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get clock\n");

	rate = clk_get_rate(sensor->xclk);
	if (rate != GC13A2_XCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "clock rate %lu is not supported\n", rate);

	for (i = 0; i < ARRAY_SIZE(gc13a2_supply_names); i++)
		sensor->supplies[i].supply = gc13a2_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset GPIO\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc13a2_subdev_ops);
	sensor->sd.internal_ops = &gc13a2_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = gc13a2_power_on(dev);
	if (ret)
		return ret;

	ret = gc13a2_identify(sensor);
	if (ret)
		goto err_power_off;

	ret = gc13a2_init_controls(sensor);
	if (ret) {
		dev_err_probe(dev, ret, "failed to initialize controls\n");
		goto err_power_off;
	}

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to initialize pads\n");
		goto err_ctrls_free;
	}

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to initialize subdev\n");
		goto err_entity_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_rpm_disable;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm_disable:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity_cleanup:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls_free:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_power_off:
	gc13a2_power_off(dev);

	return ret;
}

static void gc13a2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc13a2 *sensor = to_gc13a2(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev)) {
		gc13a2_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc13a2_pm_ops, gc13a2_power_off,
				 gc13a2_power_on, NULL);

static const struct of_device_id gc13a2_of_match[] = {
	{ .compatible = "galaxycore,gc13a2" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc13a2_of_match);

static struct i2c_driver gc13a2_i2c_driver = {
	.driver = {
		.name = "gc13a2",
		.of_match_table = gc13a2_of_match,
		.pm = pm_ptr(&gc13a2_pm_ops),
	},
	.probe = gc13a2_probe,
	.remove = gc13a2_remove,
};
module_i2c_driver(gc13a2_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC13A2 image sensor driver");
MODULE_AUTHOR("Jun Bo Bi <jambonmcyeah@gmail.com>");
MODULE_LICENSE("GPL");
