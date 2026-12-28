// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sound of calls: tells the MT6771's built-in modem when to exchange it.
 *
 * The sound itself never comes here. The sound block and the modem exchange it
 * over a link called PCM 2, which the sound card's "Hostless_Speech" stream
 * switches on. That stream has to run at SPEECH_RATE before the modem is told
 * to start.
 *
 * Planet's kernel only passes the messages on. Their numbers and layouts, and
 * the layout of the shared memory, were read from the behaviour of the sound
 * library in Planet's Android for the Cosmo. This is code of our own.
 *
 * The library also hands the modem tables from Android's audio_param files,
 * which tune echo cancelling and noise reduction. We say that there are none.
 * The library does the same when it can't read them, and the modem then uses
 * its built-in ones.
 */
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/sizes.h>
#include <linux/string.h>

#include "md1-speech.h"

#define MAILBOX_MAGIC		0xffffffff	/* a message of 16 bytes */
#define PAYLOAD_SYNC		0xa2a2
#define PAYLOAD_INFO		25
#define CONFIRM_MS		500

/* to the modem; its confirmation has the top bit set */
#define SPEECH_DOWN_GAIN	0x2f00
#define SPEECH_UP_GAIN		0x2f01
#define SPEECH_ON		0x2f20
#define SPEECH_OFF		0x2f21
#define SPEECH_CONFIRM		0x8000
/* from the modem, answered with the same number without the top bit */
#define SPEECH_POWER_OFF	0xaf78
#define SPEECH_CODEC		0xaf90
#define SPEECH_ALIVE		0xafa0

/* places in the shared memory */
#define SHM_GUARD_BYTE		0x0a
#define SHM_GUARD_SIZE		32
#define SHM_AP_FLAG		32
#define   SHM_AP_READY		BIT(0)
#define SHM_REGIONS		40	/* place, size, read and write position */
#define SHM_CHECK		124	/* its own place */
#define SHM_DATA		128
#define SHM_GUARD_END		(SHM_SIZE - SHM_GUARD_SIZE)
#define SHM_SIZE		(52 * SZ_1K)

#define RATE_32000		2

struct speech_header {
	__le32 data[2];
	__le16 channel;
	__le16 seq;
	__le32 reserved;
};

struct speech_info {
	u8 use;			/* 0 call, 2 test loop inside the modem */
	u8 bluetooth;
	u8 rate;
	u8 external_dsp;
	u8 param_path;
	u8 param_valid;
	__le16 param_size;
	__le16 param_index;
	__le16 output;		/* 0 earpiece or speaker, 6 headphones */
	u8 loop_flag;
	u8 loop_delay;		/* in frames */
	__le16 echo_delay_ms;
	u8 mic_delay_ms;
	u8 unused;
	__le16 enhancement;
	__le32 more_param_size;
	__le32 more_param_index;
	__le16 common[12];
	__le16 debug[38];
} __packed;
static_assert(sizeof(struct speech_info) == 128);

struct speech_on {
	struct speech_header hdr;
	__le16 sync;
	__le16 type;
	__le16 size;
	struct speech_info info;
} __packed;
static_assert(sizeof(struct speech_on) == 150);

static int md1_speech_mail(struct md1_speech *sp, u16 id, u16 param)
{
	struct speech_header msg = {
		.data[0] = cpu_to_le32(MAILBOX_MAGIC),
		.data[1] = cpu_to_le32(id << 16 | param),
		.channel = cpu_to_le16(CCCI_SPEECH_TX),
	};

	return sp->send(sp->priv, &msg, sizeof(msg));
}

static void md1_speech_format(struct md1_speech *sp)
{
	static const u32 sizes[] = {
		12 * SZ_1K,			/* tables for the modem */
		8 * SZ_1K,			/* sound from us */
		SHM_GUARD_END - SHM_DATA - 20 * SZ_1K,	/* and to us */
	};
	u32 place = SHM_DATA;
	int i;

	memset_io(sp->mem, 0, SHM_SIZE);
	memset_io(sp->mem, SHM_GUARD_BYTE, SHM_GUARD_SIZE);
	memset_io(sp->mem + SHM_GUARD_END, SHM_GUARD_BYTE, SHM_GUARD_SIZE);
	for (i = 0; i < ARRAY_SIZE(sizes); i++) {
		writel(place, sp->mem + SHM_REGIONS + 16 * i);
		writel(sizes[i], sp->mem + SHM_REGIONS + 16 * i + 4);
		place += sizes[i];
	}
	writel(SHM_CHECK, sp->mem + SHM_CHECK);
	mb();	/* all of it before the flag */
	writel(SHM_AP_READY, sp->mem + SHM_AP_FLAG);
}

void md1_speech_init(struct md1_speech *sp)
{
	mutex_init(&sp->lock);
	init_completion(&sp->confirmed);
}

/* The modem is up. Called by the listener, as is md1_speech_receive(). */
void md1_speech_start(struct md1_speech *sp)
{
	guard(mutex)(&sp->lock);
	md1_speech_format(sp);
	sp->mode = 0;
	sp->ready = true;
}

/* The modem goes away. */
void md1_speech_stop(struct md1_speech *sp)
{
	guard(mutex)(&sp->lock);
	sp->ready = false;
	sp->mode = 0;
}

void md1_speech_receive(struct md1_speech *sp, const void *msg, u32 len)
{
	const struct speech_header *hdr = msg;
	u16 id;

	if (len < sizeof(*hdr))
		return;
	if (le32_to_cpu(hdr->data[0]) == MAILBOX_MAGIC)
		id = le32_to_cpu(hdr->data[1]) >> 16;
	else
		id = le32_to_cpu(hdr->reserved) >> 16;
	dev_dbg(sp->dev, "call sound message %#x\n", id);

	switch (id) {
	case SPEECH_POWER_OFF:
	case SPEECH_CODEC:
	case SPEECH_ALIVE:
		if (md1_speech_mail(sp, id & ~SPEECH_CONFIRM, 0))
			dev_warn(sp->dev, "call sound: no answer sent\n");
		break;
	default:
		if (id & SPEECH_CONFIRM &&
		    id == (READ_ONCE(sp->awaited) | SPEECH_CONFIRM))
			complete(&sp->confirmed);
	}
}

static int md1_speech_confirmed(struct md1_speech *sp, u16 id, void *msg,
				u32 len)
{
	int ret;

	reinit_completion(&sp->confirmed);
	WRITE_ONCE(sp->awaited, id);
	if (msg)
		ret = sp->send(sp->priv, msg, len);
	else
		ret = md1_speech_mail(sp, id, 0);
	if (!ret && !wait_for_completion_timeout(&sp->confirmed,
						 msecs_to_jiffies(CONFIRM_MS)))
		ret = -ETIMEDOUT;
	WRITE_ONCE(sp->awaited, 0);
	return ret;
}

/*
 * Switches the sound to a use, or off with 0. The gains are for the sound to us
 * and to the modem. 0 changes nothing and lower is quieter. Android's library
 * gives them in steps that look like quarters of a decibel, to us never above 0.
 */
int md1_speech_set(struct md1_speech *sp, unsigned int mode, int down, int up)
{
	struct speech_on on = {
		.hdr.channel = cpu_to_le16(CCCI_SPEECH_TX),
		.hdr.data[1] = cpu_to_le32(sizeof(on)),
		.sync = cpu_to_le16(PAYLOAD_SYNC),
		.type = cpu_to_le16(PAYLOAD_INFO),
		.size = cpu_to_le16(sizeof(on.info)),
		.info.rate = RATE_32000,
	};
	int ret;

	if (mode > 2 || down > 0 || down < -400 || up > 120 || up < -400)
		return -EINVAL;
	on.hdr.reserved = cpu_to_le32(SPEECH_ON << 16 |
				      (sizeof(on) - sizeof(on.hdr)));
	if (mode == 2) {
		on.info.use = 2;
		on.info.loop_flag = 2;
		on.info.loop_delay = 12;
	}

	guard(mutex)(&sp->lock);
	if (!sp->ready)
		return -ENOTCONN;
	if (sp->mode && mode != sp->mode) {
		ret = md1_speech_confirmed(sp, SPEECH_OFF, NULL, 0);
		if (ret)
			return ret;
		sp->mode = 0;
	}
	if (mode && !sp->mode) {
		ret = md1_speech_confirmed(sp, SPEECH_ON, &on, sizeof(on));
		if (ret) {
			/* it may have missed only the confirmation */
			md1_speech_mail(sp, SPEECH_OFF, 0);
			return ret;
		}
		sp->mode = mode;
	}
	if (!mode)
		return 0;
	ret = md1_speech_mail(sp, SPEECH_DOWN_GAIN, (u16)down);
	return ret ?: md1_speech_mail(sp, SPEECH_UP_GAIN, (u16)up);
}
