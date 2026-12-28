// SPDX-License-Identifier: GPL-2.0-only
/*
 * GNSS receiver inside the MediaTek MT6771 connectivity subsystem (CONSYS).
 *
 * The receiver shares one link (STP) with Bluetooth, and the vendor WMT core
 * owns that link. Opening the device switches the GPS function on and starts
 * the receiver's DSP with its software, gnss_dsp_6771.bin. After that the
 * driver only carries bytes. Closing switches the function off.
 *
 * The file is a 106-byte start header, then the image. Without the file the
 * device opens too, and userspace must start the DSP.
 *
 * Received bytes can hold a position, so only their number is ever logged.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "stp_exp.h"
#include "wmt_exp.h"

#define RX_CHUNK	1024
#define TX_TRIES	100	/* of 10 ms: the link has 7 packets in flight at most */
#define TX_CHUNK	1024

#define DSP_FIRMWARE	"gnss_dsp_6771.bin"
#define DSP_HEADER	106
#define DSP_WORDS	14	/* in the header: size of the image in 16-bit words */
#define DSP_PARTS	22	/* and the number of parts it is sent in */
#define DSP_PART	1400
#define DSP_TRIES	5

/* Frames: AA F0, length + 4, ID, payload, sum, AA 0F, with AA and DE escaped */
#define FRAME_EXTRA	6
#define FRAME_LEN	0xfff
#define FRAME_MARK	0xaa
#define FRAME_BEGIN	0xf0
#define FRAME_END	0x0f
#define FRAME_ESCAPE	0xde
#define FRAME_ESC_MARK	0xdf
#define FRAME_ESC_ESC	0xe0
#define ID_START	0xfe08
#define ID_PART		0xfe0c
#define ID_START_ACK	0xfe31
#define ID_PART_ACK	0xfe32

struct mt6771_gnss {
	struct device *dev;
	struct gnss_device *gdev;
	struct gpio_desc *lna;
	struct work_struct rx_work;
	bool resetting;
	unsigned int received, dropped, sent;
	u8 rx[RX_CHUNK];

	/* starting the DSP */
	bool starting;
	struct completion acked;
	u16 want_id, want_number;
	u8 frame[64], last;	/* a confirmation, without its marks */
	unsigned int frame_len;
};

/* The WMT callbacks carry no context, and the chip has one receiver. */
static struct mt6771_gnss *the_gnss;

static u16 mt6771_gnss_sum(const u8 *data, unsigned int len)
{
	u16 sum = 0;

	while (len--)
		sum += *data++;
	return sum;
}

/* While the DSP starts, look for the confirmation that is waited for. */
static void mt6771_gnss_rx_start(struct mt6771_gnss *gnss, const u8 *data, int len)
{
	const u8 *f = gnss->frame;
	unsigned int len_sum;

	for (; len; len--, data++) {
		u8 last = gnss->last, byte = *data;

		gnss->last = byte;
		if (last == FRAME_MARK && byte == FRAME_BEGIN) {
			gnss->frame_len = 0;
			continue;
		}
		if (last == FRAME_MARK && byte == FRAME_END) {
			/* two bytes of payload for a part, ten for the header */
			len_sum = gnss->frame_len - 2;
			if (gnss->frame_len >= FRAME_EXTRA + 2 &&
			    gnss->frame_len < sizeof(gnss->frame) &&
			    (get_unaligned_le16(f) & FRAME_LEN) == len_sum &&
			    get_unaligned_le16(f + len_sum) == mt6771_gnss_sum(f, len_sum) &&
			    get_unaligned_le16(f + 2) == READ_ONCE(gnss->want_id) &&
			    get_unaligned_le16(f + 4) == READ_ONCE(gnss->want_number))
				complete(&gnss->acked);
			gnss->frame_len = sizeof(gnss->frame);
			continue;
		}
		if (byte == FRAME_MARK || byte == FRAME_ESCAPE)
			continue;
		if (last == FRAME_ESCAPE)
			byte = byte == FRAME_ESC_MARK ? FRAME_MARK : FRAME_ESCAPE;
		if (gnss->frame_len < sizeof(gnss->frame))
			gnss->frame[gnss->frame_len++] = byte;
	}
}

static void mt6771_gnss_rx_work(struct work_struct *work)
{
	struct mt6771_gnss *gnss = container_of(work, struct mt6771_gnss, rx_work);
	int n;

	while ((n = mtk_wcn_stp_receive_data(gnss->rx, RX_CHUNK, GPS_TASK_INDX)) > 0) {
		gnss->received += n;
		if (READ_ONCE(gnss->starting)) {
			mt6771_gnss_rx_start(gnss, gnss->rx, n);
			continue;
		}
		gnss->dropped += n - gnss_insert_raw(gnss->gdev, gnss->rx, n);
	}
}

/* Runs in the link's receive thread. */
static void mt6771_gnss_rx_event(void)
{
	schedule_work(&the_gnss->rx_work);
}

static void mt6771_gnss_wmt_event(ENUM_WMTDRV_TYPE_T src, ENUM_WMTDRV_TYPE_T dst,
				  ENUM_WMTMSG_TYPE_T type, void *buf, unsigned int size)
{
	unsigned int msg = WMTRSTMSG_RESET_INVALID;

	if (src != WMTDRV_TYPE_WMT || type != WMTMSG_TYPE_RESET || size > sizeof(msg))
		return;
	msg = 0;
	memcpy(&msg, buf, size);
	if (msg == WMTRSTMSG_RESET_START) {
		dev_warn(the_gnss->dev, "the connectivity chip is resetting\n");
		WRITE_ONCE(the_gnss->resetting, true);
	}
}

static int mt6771_gnss_write_raw(struct gnss_device *gdev, const unsigned char *buf,
				 size_t count)
{
	struct mt6771_gnss *gnss = gnss_get_drvdata(gdev);
	int tries, n;

	/* The link takes all of it or nothing, and nothing while its window is full. */
	for (tries = 0; tries < TX_TRIES; tries++) {
		if (READ_ONCE(gnss->resetting))
			return -EIO;
		n = mtk_wcn_stp_send_data((unsigned char *)buf, count, GPS_TASK_INDX);
		if (n < 0)
			return -EIO;
		if (n > 0) {
			gnss->sent += n;
			return n;
		}
		msleep(10);
	}
	return -ETIMEDOUT;
}

static u8 *mt6771_gnss_put(u8 *out, u8 byte)
{
	if (byte == FRAME_MARK || byte == FRAME_ESCAPE) {
		*out++ = FRAME_ESCAPE;
		byte = byte == FRAME_MARK ? FRAME_ESC_MARK : FRAME_ESC_ESC;
	}
	*out++ = byte;
	return out;
}

/* Send one frame made of a head and data, until the DSP confirms it. */
static int mt6771_gnss_send(struct mt6771_gnss *gnss, u8 *buf, u16 id, const u8 *number,
			    const u8 *data, unsigned int len, u16 ack_id, u16 ack_number)
{
	unsigned int head_len = number ? 6 : 4, i, sent;
	u8 head[6], tail[2], *out = buf;
	int tries, n;
	long left;

	put_unaligned_le16(len + head_len, head);
	put_unaligned_le16(id, head + 2);
	if (number)
		memcpy(head + 4, number, 2);
	put_unaligned_le16(mt6771_gnss_sum(head, head_len) + mt6771_gnss_sum(data, len), tail);
	*out++ = FRAME_MARK;
	*out++ = FRAME_BEGIN;
	for (i = 0; i < head_len; i++)
		out = mt6771_gnss_put(out, head[i]);
	for (i = 0; i < len; i++)
		out = mt6771_gnss_put(out, data[i]);
	for (i = 0; i < sizeof(tail); i++)
		out = mt6771_gnss_put(out, tail[i]);
	*out++ = FRAME_MARK;
	*out++ = FRAME_END;

	WRITE_ONCE(gnss->want_id, ack_id);
	WRITE_ONCE(gnss->want_number, ack_number);
	reinit_completion(&gnss->acked);
	for (tries = 0; tries < DSP_TRIES; tries++) {
		for (sent = 0; sent < out - buf; sent += n) {
			n = mt6771_gnss_write_raw(gnss->gdev, buf + sent,
						  min_t(size_t, out - buf - sent, TX_CHUNK));
			if (n < 0)
				return n;
		}
		left = wait_for_completion_interruptible_timeout(&gnss->acked,
								 msecs_to_jiffies(500 << tries));
		if (left)
			return left < 0 ? left : 0;
	}
	return -ETIMEDOUT;
}

static int mt6771_gnss_start_dsp(struct mt6771_gnss *gnss, const struct firmware *fw)
{
	const u8 *image = fw->data + DSP_HEADER;
	unsigned int size, parts, i;
	u8 number[2], *buf;
	int ret;

	if (fw->size <= DSP_HEADER)
		return -EINVAL;
	size = fw->size - DSP_HEADER;
	parts = DIV_ROUND_UP(size, DSP_PART);
	if (size != 2 * get_unaligned_le16(fw->data + DSP_WORDS) ||
	    parts != get_unaligned_le16(fw->data + DSP_PARTS))
		return -EINVAL;
	buf = kmalloc(2 * (DSP_PART + FRAME_EXTRA + 2) + 4, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	ret = mt6771_gnss_send(gnss, buf, ID_START, NULL, fw->data, DSP_HEADER, ID_START_ACK, 0);
	for (i = 0; !ret && i < parts; i++) {
		put_unaligned_le16(i + 1, number);
		ret = mt6771_gnss_send(gnss, buf, ID_PART, number, image + i * DSP_PART,
				       min(size - i * DSP_PART, DSP_PART), ID_PART_ACK, i + 1);
	}
	kfree(buf);
	return ret;
}

static int mt6771_gnss_open(struct gnss_device *gdev)
{
	struct mt6771_gnss *gnss = gnss_get_drvdata(gdev);
	const struct firmware *fw = NULL;
	int ret;

	ret = firmware_request_nowarn(&fw, DSP_FIRMWARE, gnss->dev);
	if (ret && ret != -ENOENT)
		return ret;
	gnss->starting = fw;
	gnss->last = 0;
	gnss->frame_len = sizeof(gnss->frame);
	gnss->received = 0;
	gnss->dropped = 0;
	gnss->sent = 0;
	WRITE_ONCE(gnss->resetting, false);

	ret = -EIO;
	gpiod_set_value_cansleep(gnss->lna, 1);
	if (mtk_wcn_wmt_func_on(WMTDRV_TYPE_GPS) == MTK_WCN_BOOL_FALSE) {
		dev_err(gnss->dev, "could not switch the GPS function on\n");
		goto err_lna;
	}
	mtk_wcn_wmt_msgcb_reg(WMTDRV_TYPE_GPS, mt6771_gnss_wmt_event);
	if (mtk_wcn_stp_is_ready() == MTK_WCN_BOOL_FALSE) {
		dev_err(gnss->dev, "the link is not ready\n");
		goto err_function;
	}
	mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, mt6771_gnss_rx_event);
	/* Take what arrived before the callback was there. */
	schedule_work(&gnss->rx_work);
	if (!fw) {
		dev_info(gnss->dev, "no %s: userspace has to start the receiver\n", DSP_FIRMWARE);
		return 0;
	}
	ret = mt6771_gnss_start_dsp(gnss, fw);
	WRITE_ONCE(gnss->starting, false);
	if (ret) {
		dev_err(gnss->dev, "the receiver did not start (%d)\n", ret);
		goto err_link;
	}
	release_firmware(fw);
	return 0;

err_link:
	mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, NULL);
	cancel_work_sync(&gnss->rx_work);
err_function:
	mtk_wcn_wmt_msgcb_unreg(WMTDRV_TYPE_GPS);
	mtk_wcn_wmt_func_off(WMTDRV_TYPE_GPS);
err_lna:
	gpiod_set_value_cansleep(gnss->lna, 0);
	release_firmware(fw);
	return ret;
}

static void mt6771_gnss_close(struct gnss_device *gdev)
{
	struct mt6771_gnss *gnss = gnss_get_drvdata(gdev);

	if (mtk_wcn_wmt_func_off(WMTDRV_TYPE_GPS) == MTK_WCN_BOOL_FALSE)
		dev_err(gnss->dev, "could not switch the GPS function off\n");
	mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, NULL);
	mtk_wcn_wmt_msgcb_unreg(WMTDRV_TYPE_GPS);
	cancel_work_sync(&gnss->rx_work);
	gpiod_set_value_cansleep(gnss->lna, 0);
	dev_info(gnss->dev, "sent %u bytes, received %u, dropped %u\n",
		 gnss->sent, gnss->received, gnss->dropped);
}

static const struct gnss_operations mt6771_gnss_ops = {
	.open		= mt6771_gnss_open,
	.close		= mt6771_gnss_close,
	.write_raw	= mt6771_gnss_write_raw,
};

static int mt6771_gnss_probe(struct platform_device *pdev)
{
	struct mt6771_gnss *gnss;
	int ret;

	if (the_gnss)
		return -EBUSY;
	gnss = devm_kzalloc(&pdev->dev, sizeof(*gnss), GFP_KERNEL);
	if (!gnss)
		return -ENOMEM;
	gnss->dev = &pdev->dev;
	INIT_WORK(&gnss->rx_work, mt6771_gnss_rx_work);
	init_completion(&gnss->acked);
	gnss->lna = devm_gpiod_get_optional(&pdev->dev, "lna", GPIOD_OUT_LOW);
	if (IS_ERR(gnss->lna))
		return dev_err_probe(&pdev->dev, PTR_ERR(gnss->lna), "no amplifier control\n");

	gnss->gdev = gnss_allocate_device(&pdev->dev);
	if (!gnss->gdev)
		return -ENOMEM;
	gnss->gdev->type = GNSS_TYPE_MTK;
	gnss->gdev->ops = &mt6771_gnss_ops;
	gnss_set_drvdata(gnss->gdev, gnss);
	platform_set_drvdata(pdev, gnss);
	the_gnss = gnss;

	ret = gnss_register_device(gnss->gdev);
	if (ret) {
		the_gnss = NULL;
		gnss_put_device(gnss->gdev);
	}
	return ret;
}

static void mt6771_gnss_remove(struct platform_device *pdev)
{
	struct mt6771_gnss *gnss = platform_get_drvdata(pdev);

	/* Closes the device first if it is open. */
	gnss_deregister_device(gnss->gdev);
	the_gnss = NULL;
	gnss_put_device(gnss->gdev);
}

static const struct of_device_id mt6771_gnss_of_match[] = {
	{ .compatible = "mediatek,mt6771-gnss" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6771_gnss_of_match);

static struct platform_driver mt6771_gnss_driver = {
	.probe	= mt6771_gnss_probe,
	.remove	= mt6771_gnss_remove,
	.driver	= {
		.name		= "gnss-mt6771",
		.of_match_table	= mt6771_gnss_of_match,
	},
};
module_platform_driver(mt6771_gnss_driver);

MODULE_DESCRIPTION("MediaTek MT6771 CONSYS GNSS receiver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(DSP_FIRMWARE);
