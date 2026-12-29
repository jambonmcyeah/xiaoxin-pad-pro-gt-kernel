// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Driver for the touch and pen part of the Novatek NT36532 display controller
 *
 * The controller has no flash, the firmware has to be loaded every time the
 * panel has been reset.
 *
 * Based on the Novatek NT36xxx driver:
 * Copyright (C) 2010 - 2022 Novatek, Inc.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

/* The lower 7 address bits are part of each transfer, the others are the page */
#define NVT_CMD_SET_PAGE		0xff
#define NVT_CMD_WRITE			BIT(7)
#define NVT_OFFSET_MASK			GENMASK(6, 0)
#define NVT_MAX_WRITE			SZ_32K

#define NVT_REG_CHIP_ID			0x1fb104
#define NVT_REG_RESET			0x1fb43e
#define NVT_RESET_BOOTLOADER		0x69
#define NVT_REG_ILM_CRC			0x1fb500
#define NVT_REG_DLM_CRC			0x1fb504
#define NVT_REG_BOOT_READY		0x1fb50d
#define NVT_REG_ILM_LENGTH		0x1fb518
#define NVT_REG_ILM_DEST		0x1fb528
#define NVT_REG_DLM_DEST		0x1fb52c
#define NVT_REG_DLM_LENGTH		0x1fb530
#define NVT_REG_AUTO_COPY		0x1fc925
#define NVT_AUTO_COPY_ENABLE		0x56
#define NVT_REG_ENGINE_RESET		0x7fff80
#define NVT_ENGINE_RESET		0x5a

/* Mailbox shared with the firmware */
#define NVT_EVENT_BUF			0x125800
#define NVT_EVENT_HOST_CMD		(NVT_EVENT_BUF + 0x50)
#define NVT_HOST_CMD_ENABLE_CRC		0xae
#define NVT_EVENT_RESET_STATE		(NVT_EVENT_BUF + 0x60)
#define NVT_RESET_STATE_INIT		0xa0
#define NVT_RESET_STATE_MAX		0xaf
#define NVT_EVENT_FW_INFO		(NVT_EVENT_BUF + 0x78)

#define NVT_FW_INFO_SIZE		8
#define NVT_FW_INFO_VERSION		0
#define NVT_FW_INFO_VERSION_INV		1
/* Size of the panel in tenths of a pixel, the unit of all positions */
#define NVT_FW_INFO_MAX_X		4
#define NVT_FW_INFO_MAX_Y		6

/* Report, at the start of the mailbox */
#define NVT_MAX_TOUCHES			10
#define NVT_TOUCH_SIZE			6
#define NVT_TOUCH_ID_MASK		GENMASK(7, 3)
#define NVT_TOUCH_STATE_MASK		GENMASK(2, 0)
#define NVT_TOUCH_STATE_DOWN		1
#define NVT_TOUCH_STATE_MOVE		2
#define NVT_PEN_OFFSET			65
#define NVT_PEN_SIZE			14
#define NVT_PEN_FORMAT_DATA		0x01
#define NVT_PEN_FORMAT_NONE		0xff
#define NVT_REPORT_SIZE			(NVT_PEN_OFFSET + NVT_PEN_SIZE)

/* The report is filled with one of these while the firmware is not running */
#define NVT_REPORT_HANDSHAKE		0x77
#define NVT_REPORT_WATCHDOG		0xfd
#define NVT_REPORT_WATCHDOG_IDLE	0xfe
#define NVT_MAX_WATCHDOG_REPORTS	10

#define NVT_PEN_MAX_PRESSURE		4095
#define NVT_PEN_MAX_TILT		60

struct nvt_fw_code {
	__le32 offset;
	__le32 dest;
	__le32 last;		/* size - 1 */
} __packed;

struct nvt_fw_section {
	__le32 dest;
	__le32 last;		/* size - 1, or 0 if there is no data */
	__le32 offset;
	__le32 crc;
} __packed;

struct nvt_fw_header {
	struct nvt_fw_code ilm;
	struct nvt_fw_code dlm;
	__le32 ilm_crc;
	__le32 dlm_crc;
	u8 flags;
	u8 reserved1[7];
	u8 overlays;
	u8 reserved2[7];
	struct nvt_fw_section sections[];
} __packed;

#define NVT_FW_FLAG_CASCADE		BIT(1)
#define NVT_FW_HAS_OVERLAYS		BIT(4)

struct nvt_ts {
	struct spi_device *spi;
	struct gpio_desc *reset_gpio;
	const char *fw_name;
	const struct firmware *fw;
	struct input_dev *input;
	struct input_dev *pen;
	struct touchscreen_properties prop;
	struct drm_panel_follower follower;
	struct work_struct start_work;
	bool running;
	unsigned int watchdog_reports;
	u8 report[NVT_REPORT_SIZE];
	u8 *buf;
};

static int nvt_set_page(struct nvt_ts *ts, u32 addr)
{
	u8 cmd[] = { NVT_CMD_SET_PAGE, addr >> 15, addr >> 7 };

	return spi_write_then_read(ts->spi, cmd, sizeof(cmd), NULL, 0);
}

static int nvt_read(struct nvt_ts *ts, u32 addr, void *data, size_t len)
{
	u8 cmd[] = { addr & NVT_OFFSET_MASK, 0 };
	int error;

	error = nvt_set_page(ts, addr);
	if (error)
		return error;

	return spi_write_then_read(ts->spi, cmd, sizeof(cmd), data, len);
}

static int nvt_write(struct nvt_ts *ts, u32 addr, const u8 *data, size_t len)
{
	size_t chunk;
	int error;

	for (; len; addr += chunk, data += chunk, len -= chunk) {
		chunk = min_t(size_t, len, NVT_MAX_WRITE);

		error = nvt_set_page(ts, addr);
		if (error)
			return error;

		ts->buf[0] = NVT_CMD_WRITE | (addr & NVT_OFFSET_MASK);
		memcpy(ts->buf + 1, data, chunk);
		error = spi_write(ts->spi, ts->buf, chunk + 1);
		if (error)
			return error;
	}

	return 0;
}

static int nvt_write_byte(struct nvt_ts *ts, u32 addr, u8 value)
{
	return nvt_write(ts, addr, &value, 1);
}

static int nvt_write_fw(struct nvt_ts *ts, u32 dest, u32 offset, u32 last)
{
	if (offset >= ts->fw->size || last >= ts->fw->size - offset) {
		dev_err(&ts->spi->dev, "firmware section is outside of the file\n");
		return -EINVAL;
	}

	return nvt_write(ts, dest, ts->fw->data + offset, last + 1);
}

static int nvt_write_fw_section(struct nvt_ts *ts,
				const struct nvt_fw_section *section)
{
	if (!section->last)
		return 0;

	return nvt_write_fw(ts, le32_to_cpu(section->dest),
			    le32_to_cpu(section->offset),
			    le32_to_cpu(section->last));
}

static int nvt_write_fw_code(struct nvt_ts *ts, const struct nvt_fw_code *code)
{
	return nvt_write_fw(ts, le32_to_cpu(code->dest),
			    le32_to_cpu(code->offset),
			    le32_to_cpu(code->last));
}

/* Tell the boot loader where the code is, so that it can check it */
static int nvt_write_code_info(struct nvt_ts *ts, const struct nvt_fw_code *code,
			       const __le32 *crc, u32 dest_reg, u32 length_reg,
			       u32 crc_reg)
{
	int error;

	error = nvt_write(ts, dest_reg, (const u8 *)&code->dest, 3);
	if (error)
		return error;

	error = nvt_write(ts, length_reg, (const u8 *)&code->last, 3);
	if (error)
		return error;

	return nvt_write(ts, crc_reg, (const u8 *)crc, sizeof(*crc));
}

static int nvt_check_chip_id(struct nvt_ts *ts)
{
	u8 id[6];
	int error;

	error = nvt_read(ts, NVT_REG_CHIP_ID, id, sizeof(id));
	if (error)
		return error;

	if (id[3] != 0x32 || id[4] != 0x65 || id[5] != 0x03) {
		dev_err(&ts->spi->dev, "unknown chip id: %*ph\n",
			(int)sizeof(id), id);
		return -ENODEV;
	}

	return 0;
}

static int nvt_load_firmware(struct nvt_ts *ts)
{
	const struct nvt_fw_header *hdr = (const void *)ts->fw->data;
	const struct nvt_fw_section *section = hdr->sections;
	const void *end = ts->fw->data + ts->fw->size;
	static const u8 no_state[6];
	size_t hdr_size;
	bool cascade;
	int error, ret;
	u8 state = 0;

	if (ts->fw->size < sizeof(*hdr) || (hdr->overlays & NVT_FW_HAS_OVERLAYS)) {
		dev_err(&ts->spi->dev, "unsupported firmware file\n");
		return -EINVAL;
	}

	cascade = hdr->flags & NVT_FW_FLAG_CASCADE;

	error = nvt_write_byte(ts, NVT_REG_RESET, NVT_RESET_BOOTLOADER);
	if (error)
		return error;
	fsleep(5000);

	error = nvt_check_chip_id(ts);
	if (error)
		return error;

	error = nvt_write_code_info(ts, &hdr->ilm, &hdr->ilm_crc, NVT_REG_ILM_DEST,
				    NVT_REG_ILM_LENGTH, NVT_REG_ILM_CRC);
	if (error)
		return error;

	error = nvt_write_code_info(ts, &hdr->dlm, &hdr->dlm_crc, NVT_REG_DLM_DEST,
				    NVT_REG_DLM_LENGTH, NVT_REG_DLM_CRC);
	if (error)
		return error;

	if (cascade) {
		/* Forward everything to the second chip, too */
		error = nvt_write_byte(ts, NVT_REG_AUTO_COPY, NVT_AUTO_COPY_ENABLE);
		if (error)
			return error;
	}

	error = nvt_write_fw_code(ts, &hdr->ilm);
	if (error)
		return error;

	error = nvt_write_fw_code(ts, &hdr->dlm);
	if (error)
		return error;

	/* The last section is the header itself */
	do {
		if ((const void *)(section + 1) > end)
			return -EINVAL;

		error = nvt_write_fw_section(ts, section);
		if (error)
			return error;
	} while (!(section->last && !section->offset) && section++);

	if (cascade) {
		/* The header of the second chip follows and has the same size */
		hdr_size = (const u8 *)(section + 1) - ts->fw->data;
		section = (const void *)(ts->fw->data + 2 * hdr_size - sizeof(*section));
		if ((const void *)(section + 1) > end)
			return -EINVAL;

		error = nvt_write_fw_section(ts, section);
		if (error)
			return error;

		ret = read_poll_timeout(nvt_read, error, error || !state, 1000,
					200 * USEC_PER_MSEC, false, ts,
					NVT_REG_AUTO_COPY, &state, 1);
		if (error || ret) {
			dev_err(&ts->spi->dev, "copy to the second chip failed\n");
			return error ?: ret;
		}
	}

	error = nvt_write(ts, NVT_EVENT_RESET_STATE, no_state, sizeof(no_state));
	if (error)
		return error;

	error = nvt_write(ts, NVT_EVENT_HOST_CMD,
			  (const u8[]){ NVT_HOST_CMD_ENABLE_CRC, 0 }, 2);
	if (error)
		return error;

	error = nvt_write_byte(ts, NVT_REG_BOOT_READY, 1);
	if (error)
		return error;
	fsleep(5000);

	ret = read_poll_timeout(nvt_read, error,
				error || (state >= NVT_RESET_STATE_INIT &&
					  state <= NVT_RESET_STATE_MAX),
				10 * USEC_PER_MSEC, 200 * USEC_PER_MSEC, false,
				ts, NVT_EVENT_RESET_STATE, &state, 1);
	if (error || ret) {
		dev_err(&ts->spi->dev, "firmware does not start, state 0x%02x\n",
			state);
		return error ?: ret;
	}

	return 0;
}

static int nvt_read_fw_info(struct nvt_ts *ts, u8 *info)
{
	int error, ret;

	ret = read_poll_timeout(nvt_read, error,
				error || (info[NVT_FW_INFO_VERSION] ^
					  info[NVT_FW_INFO_VERSION_INV]) == 0xff,
				10 * USEC_PER_MSEC, 200 * USEC_PER_MSEC, false,
				ts, NVT_EVENT_FW_INFO, info, NVT_FW_INFO_SIZE);

	return error ?: ret;
}

static void nvt_report_touches(struct nvt_ts *ts)
{
	struct input_dev *input = ts->input;
	const u8 *touch = ts->report;
	unsigned int i, id, state;

	for (i = 0; i < NVT_MAX_TOUCHES; i++, touch += NVT_TOUCH_SIZE) {
		id = FIELD_GET(NVT_TOUCH_ID_MASK, touch[0]);
		state = FIELD_GET(NVT_TOUCH_STATE_MASK, touch[0]);

		if (id < 1 || id > NVT_MAX_TOUCHES ||
		    (state != NVT_TOUCH_STATE_DOWN && state != NVT_TOUCH_STATE_MOVE))
			continue;

		input_mt_slot(input, id - 1);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(input, &ts->prop,
				       get_unaligned_be16(touch + 1),
				       get_unaligned_be16(touch + 3), true);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, touch[5]);
	}

	input_mt_sync_frame(input);
	input_sync(input);
}

static void nvt_release_pen(struct nvt_ts *ts)
{
	input_report_abs(ts->pen, ABS_PRESSURE, 0);
	input_report_key(ts->pen, BTN_TOUCH, 0);
	input_report_key(ts->pen, BTN_STYLUS, 0);
	input_report_key(ts->pen, BTN_STYLUS2, 0);
	input_report_key(ts->pen, BTN_TOOL_PEN, 0);
	input_sync(ts->pen);
}

static void nvt_report_pen(struct nvt_ts *ts)
{
	const u8 *data = ts->report + NVT_PEN_OFFSET;
	struct input_dev *pen = ts->pen;
	u16 pressure, distance;

	switch (data[0]) {
	case NVT_PEN_FORMAT_DATA:
		pressure = get_unaligned_be16(data + 5);
		distance = get_unaligned_be16(data + 9);

		touchscreen_report_pos(pen, &ts->prop,
				       get_unaligned_be16(data + 1),
				       get_unaligned_be16(data + 3), false);
		input_report_abs(pen, ABS_PRESSURE, pressure);
		input_report_abs(pen, ABS_TILT_X, (s8)data[7]);
		input_report_abs(pen, ABS_TILT_Y, (s8)data[8]);
		input_report_abs(pen, ABS_DISTANCE, distance);
		input_report_key(pen, BTN_TOUCH, pressure);
		input_report_key(pen, BTN_TOOL_PEN, pressure || distance);
		input_report_key(pen, BTN_STYLUS, data[11] & BIT(0));
		input_report_key(pen, BTN_STYLUS2, data[11] & BIT(1));
		input_sync(pen);
		break;
	case NVT_PEN_FORMAT_NONE:
		nvt_release_pen(ts);
		break;
	}
}

static void nvt_release_all(struct nvt_ts *ts)
{
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	nvt_release_pen(ts);
}

/* Returns true if the report is not a report, but a sign of the firmware state */
static bool nvt_check_fw_state(struct nvt_ts *ts)
{
	const u8 *data = ts->report;
	unsigned int i;

	if (!memchr_inv(data, NVT_REPORT_HANDSHAKE, NVT_TOUCH_SIZE))
		return true;

	for (i = 0; i < NVT_TOUCH_SIZE; i++) {
		if (data[i] != NVT_REPORT_WATCHDOG &&
		    data[i] != NVT_REPORT_WATCHDOG_IDLE) {
			ts->watchdog_reports = 0;
			return false;
		}
	}

	if (++ts->watchdog_reports > NVT_MAX_WATCHDOG_REPORTS) {
		dev_warn(&ts->spi->dev, "firmware has stopped, reloading it\n");
		ts->watchdog_reports = 0;
		nvt_release_all(ts);
		nvt_load_firmware(ts);
	}

	return true;
}

static irqreturn_t nvt_irq(int irq, void *dev_id)
{
	struct nvt_ts *ts = dev_id;
	int error;

	error = nvt_read(ts, NVT_EVENT_BUF, ts->report, sizeof(ts->report));
	if (error) {
		dev_err_ratelimited(&ts->spi->dev, "failed to read report: %d\n",
				    error);
		return IRQ_HANDLED;
	}

	if (nvt_check_fw_state(ts))
		return IRQ_HANDLED;

	nvt_report_touches(ts);
	nvt_report_pen(ts);

	return IRQ_HANDLED;
}

static void nvt_set_abs_position(struct nvt_ts *ts, struct input_dev *input,
				 unsigned int axis, const char *mm_prop, u16 size)
{
	u32 mm;

	input_set_abs_params(input, axis, 0, size - 1, 0, 0);
	if (!device_property_read_u32(&ts->spi->dev, mm_prop, &mm) && mm)
		input_abs_set_res(input, axis, size / mm);
}

static int nvt_register_inputs(struct nvt_ts *ts, u16 size_x, u16 size_y)
{
	struct device *dev = &ts->spi->dev;
	struct input_dev *input, *pen;
	int error;

	input = devm_input_allocate_device(dev);
	pen = devm_input_allocate_device(dev);
	if (!input || !pen)
		return -ENOMEM;

	input->name = "Novatek NT36532 Touchscreen";
	input->id.bustype = BUS_SPI;
	nvt_set_abs_position(ts, input, ABS_MT_POSITION_X, "touchscreen-x-mm", size_x);
	nvt_set_abs_position(ts, input, ABS_MT_POSITION_Y, "touchscreen-y-mm", size_y);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	error = input_mt_init_slots(input, NVT_MAX_TOUCHES,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	pen->name = "Novatek NT36532 Pen";
	pen->id.bustype = BUS_SPI;
	__set_bit(INPUT_PROP_DIRECT, pen->propbit);
	nvt_set_abs_position(ts, pen, ABS_X, "touchscreen-x-mm", size_x);
	nvt_set_abs_position(ts, pen, ABS_Y, "touchscreen-y-mm", size_y);
	input_set_abs_params(pen, ABS_PRESSURE, 0, NVT_PEN_MAX_PRESSURE, 0, 0);
	input_set_abs_params(pen, ABS_DISTANCE, 0, 1, 0, 0);
	input_set_abs_params(pen, ABS_TILT_X, -NVT_PEN_MAX_TILT, NVT_PEN_MAX_TILT, 0, 0);
	input_set_abs_params(pen, ABS_TILT_Y, -NVT_PEN_MAX_TILT, NVT_PEN_MAX_TILT, 0, 0);
	input_set_capability(pen, EV_KEY, BTN_TOUCH);
	input_set_capability(pen, EV_KEY, BTN_TOOL_PEN);
	input_set_capability(pen, EV_KEY, BTN_STYLUS);
	input_set_capability(pen, EV_KEY, BTN_STYLUS2);

	error = input_register_device(input);
	if (error)
		return error;

	error = input_register_device(pen);
	if (error)
		return error;

	ts->input = input;
	ts->pen = pen;

	return 0;
}

static int nvt_start(struct nvt_ts *ts)
{
	struct device *dev = &ts->spi->dev;
	u8 info[NVT_FW_INFO_SIZE] = { };
	u16 max_x, max_y;
	int error;

	if (!ts->fw) {
		error = request_firmware(&ts->fw, ts->fw_name, dev);
		if (error)
			return error;
	}

	error = nvt_write_byte(ts, NVT_REG_ENGINE_RESET, NVT_ENGINE_RESET);
	if (error)
		return error;
	fsleep(1000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	fsleep(10000);

	error = nvt_load_firmware(ts);
	if (error)
		return error;

	error = nvt_read_fw_info(ts, info);
	if (error)
		return error;

	if (!ts->input) {
		dev_dbg(dev, "firmware version 0x%02x, info %*ph\n",
			info[NVT_FW_INFO_VERSION], NVT_FW_INFO_SIZE, info);

		max_x = get_unaligned_be16(&info[NVT_FW_INFO_MAX_X]);
		max_y = get_unaligned_be16(&info[NVT_FW_INFO_MAX_Y]);
		error = nvt_register_inputs(ts, max_x, max_y);
		if (error)
			return error;
	}

	return 0;
}

static void nvt_start_work(struct work_struct *work)
{
	struct nvt_ts *ts = container_of(work, struct nvt_ts, start_work);
	int error;

	error = nvt_start(ts);
	if (error) {
		dev_err(&ts->spi->dev, "failed to start: %d\n", error);
		return;
	}

	ts->watchdog_reports = 0;
	ts->running = true;
	enable_irq(ts->spi->irq);
}

static int nvt_panel_prepared(struct drm_panel_follower *follower)
{
	struct nvt_ts *ts = container_of(follower, struct nvt_ts, follower);

	/* Loading the firmware takes a while, do not hold up the display */
	schedule_work(&ts->start_work);

	return 0;
}

static int nvt_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct nvt_ts *ts = container_of(follower, struct nvt_ts, follower);

	cancel_work_sync(&ts->start_work);

	if (ts->running) {
		disable_irq(ts->spi->irq);
		ts->running = false;
		nvt_release_all(ts);
	}

	gpiod_set_value_cansleep(ts->reset_gpio, 1);

	return 0;
}

static const struct drm_panel_follower_funcs nvt_panel_follower_funcs = {
	.panel_prepared = nvt_panel_prepared,
	.panel_unpreparing = nvt_panel_unpreparing,
};

static void nvt_release_firmware(void *data)
{
	struct nvt_ts *ts = data;

	release_firmware(ts->fw);
}

static int nvt_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct nvt_ts *ts;
	int error;

	ts = devm_kzalloc_obj(dev, *ts);
	if (!ts)
		return -ENOMEM;

	ts->buf = devm_kmalloc(dev, NVT_MAX_WRITE + 1, GFP_KERNEL);
	if (!ts->buf)
		return -ENOMEM;

	ts->spi = spi;
	INIT_WORK(&ts->start_work, nvt_start_work);

	error = device_property_read_string(dev, "firmware-name", &ts->fw_name);
	if (error)
		return dev_err_probe(dev, error, "no firmware name\n");

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset GPIO\n");

	error = devm_add_action_or_reset(dev, nvt_release_firmware, ts);
	if (error)
		return error;

	error = devm_request_threaded_irq(dev, spi->irq, NULL, nvt_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN,
					  dev_name(dev), ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request IRQ\n");

	/* The rest happens once the panel is on */
	ts->follower.funcs = &nvt_panel_follower_funcs;
	error = devm_drm_panel_add_follower(dev, &ts->follower);
	if (error)
		return dev_err_probe(dev, error, "failed to follow the panel\n");

	return 0;
}

static const struct of_device_id nvt_of_match[] = {
	{ .compatible = "novatek,nt36532-ts" },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_of_match);

static const struct spi_device_id nvt_spi_id[] = {
	{ .name = "nt36532-ts" },
	{ }
};
MODULE_DEVICE_TABLE(spi, nvt_spi_id);

static struct spi_driver nvt_driver = {
	.driver = {
		.name = "novatek-nt36532-ts",
		.of_match_table = nvt_of_match,
	},
	.probe = nvt_probe,
	.id_table = nvt_spi_id,
};
module_spi_driver(nvt_driver);

MODULE_DESCRIPTION("Novatek NT36532 touchscreen and pen driver");
MODULE_LICENSE("GPL");
