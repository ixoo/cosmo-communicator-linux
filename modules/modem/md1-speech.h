/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MD1_SPEECH_H
#define MD1_SPEECH_H

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/types.h>

struct device;

/* the message channel for call sound */
#define CCCI_SPEECH_RX		4
#define CCCI_SPEECH_TX		5
#define SPEECH_QUEUE		0

struct md1_speech {
	struct device *dev;
	void __iomem *mem;
	/* sends one message with its header; 0 or an error */
	int (*send)(void *priv, void *msg, u32 len);
	void *priv;
	struct mutex lock;	/* what is switched on */
	bool ready;		/* the modem is up */
	u8 mode;
	u16 awaited;		/* message that the modem has to confirm */
	struct completion confirmed;
};

void md1_speech_init(struct md1_speech *sp);
void md1_speech_start(struct md1_speech *sp);
void md1_speech_stop(struct md1_speech *sp);
void md1_speech_receive(struct md1_speech *sp, const void *msg, u32 len);
int md1_speech_set(struct md1_speech *sp, unsigned int mode, int down, int up);

#endif
