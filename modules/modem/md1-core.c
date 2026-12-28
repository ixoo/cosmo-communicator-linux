// SPDX-License-Identifier: GPL-2.0-only
/*
 * First contact with the MT6771's built-in modem (MD1).
 *
 * The bootloader has already checked the modem's image and put it in reserved
 * RAM. This driver powers the modem, starts it and waits for its first
 * message, "handshake 1": the list of features it wants from us.
 *
 * Nothing happens at probe. Write to the device's "start" file to run it:
 *
 * 1: never answer, so the modem gets no further: it asks for no file, and does
 *    not touch the SIM or the radio.
 * 2: answer with the memory layout, then only listen for LISTEN_MS and log what
 *    the modem asks for. No request is served, so it gets none of its settings.
 * 3 [SECONDS]: answer, then serve it for SECONDS (60 if not given). Service
 *    requests about the board are answered here, as Planet's kernel answers
 *    them on the Cosmo. File requests go to whoever has /dev/md1-files open
 *    (the modem service); with nobody there they stay unanswered. Writing to
 *    "stop", or closing /dev/md1-files, ends it early. /dev/md1-at is the
 *    command channel: this driver itself never sends a command. Mobile data is
 *    in md1-data.c.
 *
 * 4: as 3 without a time limit, for daily use. Commands then go
 *    through a port of the kernel's WWAN framework, /dev/wwan0at0, where
 *    ModemManager finds them, and not through /dev/md1-at.
 *
 * While 3 or 4 runs, "speech" switches the sound of calls: "1" for a call, "2"
 * for a loop from the microphone to the earpiece inside the modem, "0" for off.
 * See md1-speech.c.
 *
 * The system can sleep while 3 or 4 runs, once the modem is up, no call is on
 * and it waits for nothing. A message from the modem wakes the system.
 *
 * In every case it is powered off again at the end. Killing the process that
 * wrote to "start" ends it too.
 *
 * Register sequences and message layouts follow the eccci driver and
 * clk-mt6771-pg.c in Planet's kernel (github.com/gemian/cosmo-linux-kernel-4.4),
 * Copyright (C) 2015-2017 MediaTek Inc., GPL version 2. Unlike there, every
 * wait has a limit.
 */
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/list.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/random.h>
#include <linux/regmap.h>
#include <linux/sched/signal.h>
#include <linux/skbuff.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/wwan.h>

#include "md1-data.h"
#include "md1-speech.h"

/* scpsys */
#define PWR_STATUS		0x180
#define PWR_STATUS_2ND		0x184
#define   PWR_STA_MD1		BIT(0)
#define MD1_PWR_CON		0x320
#define   PWR_RST_B		BIT(0)
#define   PWR_ISO		BIT(1)
#define   PWR_ON		BIT(2)
#define   PWR_ON_2ND		BIT(3)
#define   PWR_CLK_DIS		BIT(4)
#define   PWR_SRAM_PDN		BIT(8)
#define MD_SRAM_ISO_CON		0x394
#define MD_EXTRA_PWR_CON	0x398

/* infracfg */
#define INFRA_RST2_SET		0x150
#define INFRA_RST2_CLR		0x154
#define   RST2_AP_MD_CCIF	BIT(8)
#define INFRA_PROT_STA1		0x228
#define INFRA_PROT_1_STA1	0x258
#define INFRA_PROT_SET		0x2a0
#define INFRA_PROT_CLR		0x2a4
#define   PROT_AP2MD		BIT(7)
#define   PROT_STEP2		(BIT(3) | BIT(4))
#define INFRA_PROT_1_SET	0x2a8
#define INFRA_PROT_1_CLR	0x2ac
#define   PROT_1_MD2AP		BIT(6)
#define INFRA_AP2MD_DUMMY	0x370
#define INFRA_MD_SRCCLKENA	0xf0c

/* topckgen */
#define TOPCK_CLK_MODE		0x0
#define   MD1_CLK_OFF		(BIT(8) | BIT(9))

/* modem registers as seen from here, only reachable while it is powered */
#define MD_BOOT_VECTOR_EN	0x20000024
#define MD_RGU			0x200f0100
#define   MD_WDT_OFF		0x55000030
#define MD_PLLMIXED		0x20140000
#define MD_CLKSW		0x20150000
#define MD_BOOT_STATS		0x1020e300

/* CCIF, the mailbox between the two sides */
#define CCIF_CON		0x00
#define CCIF_BUSY		0x04
#define CCIF_TCHNUM		0x0c
#define CCIF_RCHNUM		0x10
#define CCIF_ACK		0x14
#define CCIF_SRAM		0x100
#define CCIF_SRAM_SIZE		512
#define   CH_SRAM_NR		15
#define   CH_SRAM		BIT(CH_SRAM_NR)	/* handshake message is in the SRAM */
#define   CH_EXCEPTION		BIT(16)	/* the modem crashed */
#define   CH_CLEARED		BIT(18)	/* and emptied its queues */
#define   BELL_CRASH_SEEN	16
#define   BELL_QUEUES_CLEARED	17

#define CCCI_CONTROL_RX		0
#define CCCI_CONTROL_TX		1
#define CCCI_SYSTEM_RX		2
#define CCCI_FS_RX		14
#define CCCI_FS_TX		15
#define CCCI_RPC_RX		32
#define CCCI_RPC_TX		33
#define CCCI_AT_RX		10
#define CCCI_AT_TX		12
#define CCCI_SEQ_ASSERT		BIT(15)	/* the modem checks the sequence */
#define MD_INIT_START_BOOT	0
#define MD_INIT_CHK_ID		0x5555ffff
#define MD_FEATURE_PATTERN	0x49434343
#define AP_FEATURE_PATTERN	0x43434349
#define FEATURE_COUNT		64
#define MULTI_MD_MPU_SUPPORT	2
#define SRAM_MAGIC		0x7274626e

/* places in the memory shared with the modem ("bank 4") */
#define SMEM_MIN_SIZE		SZ_1M
#define SMEM_SEQ_ERROR		0x34	/* the modem missed a message */
#define SMEM_MDSS_DBG		(2 * SZ_1K)
#define SMEM_MDSS_DBG_SIZE	(10 * SZ_1K)
#define SMEM_RUNTIME		(58 * SZ_1K)
#define SMEM_RUNTIME_AP_SIZE	SZ_2K
#define SMEM_RUNTIME_MD_SIZE	SZ_2K
#define SMEM_DBM		(64 * SZ_1K - SMEM_DBM_SIZE)
#define SMEM_DBM_SIZE		176	/* with 8 guard bytes at each end */
#define SMEM_DBM_GUARD		0x44444444
#define SMEM_CCISM_SCP		(64 * SZ_1K)
#define SMEM_CCISM_SCP_SIZE	(32 * SZ_1K)
#define SMEM_CCB_CTRL		(96 * SZ_1K)
#define SMEM_CCB_CTRL_SIZE	(4 * SZ_1K)
#define SMEM_NETD		(100 * SZ_1K)
#define SMEM_USB		(104 * SZ_1K)
#define SMEM_AUDIO		(108 * SZ_1K)
#define SMEM_AUDIO_SIZE		(52 * SZ_1K)
#define SMEM_RINGS		(160 * SZ_1K)
#define SMEM_RINGS_SIZE		(705 * SZ_1K)
#define SMEM_RINGS_EXP		(865 * SZ_1K)
#define SMEM_RINGS_EXP_SIZE	(121 * SZ_1K)
#define MD_VIEW_SMEM		0x40000000
#define MD_SMEM_ALIGN		SZ_32M

/* and in the larger one, for the modem's log, which nothing here reads */
#define MD_VIEW_CCB		(MD_VIEW_SMEM + 224 * SZ_1M)
#define MD_CCB_ALIGN		SZ_1M
#define CCB_SIZE		(22 * SZ_1M)
#define CCB_DATA_SIZE		SZ_2M

#define RING_HEADER		0xee0000ee
#define RING_FOOTER		0xff0000ff
#define RING_CTL_LEN		40
#define RING_RX_READ		8
#define RING_RX_WRITE		12
#define RING_TX_READ		20
#define RING_TX_WRITE		24
#define RING_BUFFER		32
#define PKT_HEADER		0xaabbaabb
#define PKT_FOOTER		0xccddeeff
#define PKT_EXTRA		16	/* header and footer */
#define RINGS			8

#define HS1_TIMEOUT_MS		30000
#define LISTEN_MS		20000
#define SERVE_S			60
#define SERVE_MAX_S		600
#define MSG_MAX			SZ_4K
#define FILES_MAX_WAITING	64
#define FILES_ANSWER_MS		5000	/* then it is not coming any more */
#define AWAKE_MS		500	/* after a message */
#define MAX_LOGGED		200
#define AT_WAITING		SZ_16K	/* a power of 2 */
#define AT_MAX			1024
#define AT_QUEUE		5

/* feature list: what the modem asks for */
enum {
	FT_BOOT_INFO = 0,
	FT_EXCEPTION_SMEM,
	FT_CCIF_SMEM,
	FT_DMA_REMAP = 5,
	FT_32K_LESS,
	FT_RANDOM_SEED,
	FT_GPS_COCLOCK,
	FT_SBP_ID,
	FT_CCCI,
	FT_TIME,
	FT_C2K,
	FT_CCB_SMEM = 15,
	FT_DHL_SMEM,
	FT_NETD_SMEM,
	FT_USB_SMEM,
	FT_EE_AFTER_EPOF,
	FT_CCMNI_MTU,
	FT_LWA_SMEM = 25,
	FT_AUDIO_SMEM,
	FT_MULTI_MPU,
	FT_CCIF_EXP_SMEM,
	FT_CONSYS_SMEM = 30,
};

/* service requests, and the error numbers of their answers */
#define RPC_ANSWER		0xffff0000
#define RPC_MAX			2048
#define RPC_ARGS		6
#define RPC_EINT_NUMBER		0x4001
#define RPC_GPIO_NUMBER		0x4002
#define RPC_ADC_NUMBER		0x4003
#define RPC_DRAM_TYPE		0x4004
#define RPC_SIM_EINT		0x4005
#define RPC_ADC_VALUE		0x4007
#define RPC_GPIO_ADC		0x4009
#define RPC_QUEUE_MAP		0x400d
#define RPC_BOARD_VALUE		0x400e
#define RPC_PROPERTY		0x400f
#define RPC_RANDOM		0x4012
#define RPC_WANTS_ADC_NUMBER	BIT(4)
#define RPC_WANTS_ADC_VALUE	BIT(5)
#define ADC_NAME_LEN		33
#define ADC_MAX_READINGS	256
#define RPC_ERR_UNKNOWN		-1
#define RPC_ERR_PARAM		-2
#define RPC_ERR_FAILED		-5
#define RPC_ERR_NO_SIM_EINT	-11

/* its "support" values */
#define SUP_NO			1
#define SUP_MUST		2
#define SUP_OPTIONAL		3
#define SUP_COMPATIBLE		4

#define C2K_SRLTE		BIT(2)
#define ALL_RADIO_TYPES		0x3f

struct ccci_header {
	__le32 data[2];
	__le16 channel;
	__le16 seq;
	__le32 reserved;
};

struct md_hs1 {
	struct ccci_header hdr;
	__le32 head;
	u8 feature[FEATURE_COUNT];	/* support in bits 0-3, version in 4-7 */
	__le32 tail;
};

/* our answer: this in the SRAM, the features one by one in shared memory */
struct ap_hs {
	struct ccci_header hdr;
	__le32 head;
	u8 feature[FEATURE_COUNT];
	__le32 smem_support;
	__le32 ap_runtime_addr, ap_runtime_size;
	__le32 md_runtime_addr, md_runtime_size;
	__le32 noncached_addr, noncached_size;
	__le32 cached_addr, cached_size;
	__le32 reserved[12];
	__le32 tail;
};

#define AP_HS_SRAM		240	/* after the modem's message */

static_assert(sizeof(struct ap_hs) == 172);
static_assert(AP_HS_SRAM + sizeof(struct ap_hs) <= CCIF_SRAM_SIZE - 12);

struct runtime_feature {
	u8 id;
	u8 support;
	u8 reserved[2];
	__le32 len;
};

/* what the bootloader says about the modem it loaded, in /chosen */
struct lk_info_v2 {
	__le64 base;
	__le32 size;
	__le32 err;
	__le32 version;
	__le32 tags;
	__le32 load_flag;
	__le32 md_err[4];
};

struct lk_tag_v2 {
	char name[64];
	__le32 offset;
	__le32 size;
	__le32 next;
};

struct lk_smem {
	__le64 base;
	__le32 md1_offset;
	__le32 md1_size;
	__le32 rest[5];
};

/* one message to or from /dev/md1-files, after its length */
struct md1_msg {
	struct list_head list;
	u32 pos, len;		/* the length word included */
	u8 data[];
};

struct md1 {
	struct device *dev;
	struct regmap *scpsys, *infra, *topckgen, *apmixed;
	struct md1_data *data;	/* NULL: no mobile data */
	void __iomem *ap_ccif, *md_ccif, *boot_stats;
	void __iomem *pll, *clksw, *rgu, *boot_en;
	void __iomem *smem;
	phys_addr_t smem_phys;
	size_t smem_size;
	bool from_tags;		/* the bootloader's word, no guess */
	phys_addr_t ccb_phys;	/* 0: not found */
	void __iomem *ccb;
	void __iomem *ring[RINGS];
	unsigned int logged;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq[3];		/* two for the mailbox, then the watchdog */
	struct mutex lock;	/* start and stop */
	spinlock_t irq_lock;	/* channels */
	u32 channels;
	u32 irqs;
	bool wdt;
	bool powered;
	char result[96];
	struct md_hs1 hs1;

	/* serving */
	wait_queue_head_t wq;	/* mailbox, stop, a file message to read */
	bool kick, stop;
	bool serving, hs2;
	struct mutex tx_lock;	/* sending ends of the rings, serving */
	u16 seq[4];		/* services, files, commands, call sound */
	int files_q;		/* ring that file requests come on */

	struct miscdevice misc;
	spinlock_t files_lock;	/* files_in */
	struct list_head files_in;
	unsigned int files_waiting;
	struct mutex write_lock;	/* files_out */
	struct md1_msg *files_out;
	unsigned long files_open;
	bool files_ready;
	bool files_due;			/* a request without its answer */
	unsigned long files_asked;
	unsigned long at_asked;
	char at_name[16];		/* the last command, without its values */
	bool at_due;

	struct miscdevice at_misc;	/* commands and their answers */
	struct kfifo at_in;		/* filled by the listener only */
	struct mutex at_lock;		/* reading */
	unsigned long at_open;
	bool use_port;			/* a WWAN port instead of md1-at */
	struct wwan_port *port;		/* created, removed and fed by the
					 * listener only
					 */
	bool port_open;
	struct notifier_block pm;
	bool asleep;			/* from suspend to resume */
	bool wakes;
	struct md1_speech speech;
};

static const u16 ring_rx_kb[RINGS] = { 80, 80, 40, 80, 20, 20, 64, 0 };
static const u16 ring_tx_kb[RINGS] = { 128, 40, 8, 40, 20, 20, 64, 0 };
static const u16 ring_exp_kb[RINGS] = { 12, 32, 8, 0, 0, 0, 8, 0 };

/* --- what the bootloader left --- */

static const void *lk_tag(const void *mem, size_t size, unsigned int tags,
			  const char *name, size_t want)
{
	size_t pos = 0;

	while (tags--) {
		const struct lk_tag_v2 *t = mem + pos;
		u32 offset, len;

		if (pos > size - sizeof(*t))
			return NULL;
		if (!strncmp(t->name, name, sizeof(t->name))) {
			offset = le32_to_cpu(t->offset);
			len = le32_to_cpu(t->size);
			if (len < want || offset > size || len > size - offset)
				return NULL;
			return mem + offset;
		}
		pos = le32_to_cpu(t->next);
	}
	return NULL;
}

static int md1_smem_from_tags(struct md1 *md)
{
	const struct lk_smem *layout;
	struct lk_info_v2 info;
	const void *prop;
	size_t size;
	void *mem;
	int len, ret = -ENODATA;

	prop = of_get_property(of_chosen, "ccci,modem_info_v2", &len);
	if (!prop || len < sizeof(info))
		return -ENOENT;
	memcpy(&info, prop, sizeof(info));
	size = le32_to_cpu(info.size);
	dev_info(md->dev, "bootloader: tags at %#llx, %zu bytes, %u of them, version %u, error %d, modem error %d\n",
		 le64_to_cpu(info.base), size, le32_to_cpu(info.tags),
		 le32_to_cpu(info.version), (int)le32_to_cpu(info.err),
		 (int)le32_to_cpu(info.md_err[0]));
	if (info.err || info.md_err[0])
		return -ENODEV;
	if (!info.base || size < sizeof(struct lk_tag_v2) || size > SZ_64K ||
	    le32_to_cpu(info.version) != 2)
		return -EINVAL;

	mem = memremap(le64_to_cpu(info.base), size, MEMREMAP_WB);
	if (!mem)
		return -ENOMEM;
	layout = lk_tag(mem, size, le32_to_cpu(info.tags), "smem_layout",
			sizeof(*layout));
	if (layout) {
		md->smem_phys = le64_to_cpu(layout->base) +
				le32_to_cpu(layout->md1_offset);
		md->smem_size = le32_to_cpu(layout->md1_size);
		ret = 0;
	}
	memunmap(mem);
	return ret;
}

/*
 * The tags do not survive an earlier kernel. The reservations do: the smallest
 * of the bootloader's "ccci" ones is the memory shared with the modem.
 * That is a guess, and says nothing about whether the bootloader found the
 * modem's image good, so it is only for looking: start refuses.
 */
static int md1_smem_from_reservations(struct md1 *md)
{
	struct device_node *rmem = of_find_node_by_path("/reserved-memory");
	struct device_node *np;
	struct resource res;

	md->smem_size = 0;
	for_each_child_of_node(rmem, np) {
		if (!strstr(np->full_name, "ccci") ||
		    of_address_to_resource(np, 0, &res))
			continue;
		dev_info(md->dev, "reservation %pOFn: %pR\n", np, &res);
		if (md->smem_size && resource_size(&res) >= md->smem_size)
			continue;
		md->smem_phys = res.start;
		md->smem_size = resource_size(&res);
	}
	of_node_put(rmem);
	return md->smem_size ? 0 : -ENOENT;
}

/* The modem's log memory: named to the modem, and emptied before a start. */
static void md1_find_ccb(struct md1 *md)
{
	struct device_node *rmem = of_find_node_by_path("/reserved-memory");
	struct device_node *np;
	struct resource res;

	for_each_child_of_node(rmem, np)
		if (strstr(np->full_name, "ccci") &&
		    of_property_read_bool(np, "no-map") &&
		    !of_address_to_resource(np, 0, &res) &&
		    resource_size(&res) == CCB_SIZE)
			md->ccb_phys = res.start;
	of_node_put(rmem);
}

/* Never write to memory that is not inside a "ccci" reservation. */
static bool md1_smem_is_reserved(struct md1 *md)
{
	struct device_node *rmem = of_find_node_by_path("/reserved-memory");
	struct device_node *np;
	struct resource res;
	bool ok = false;

	for_each_child_of_node(rmem, np)
		if (strstr(np->full_name, "ccci") &&
		    of_property_read_bool(np, "no-map") &&
		    !of_address_to_resource(np, 0, &res) &&
		    md->smem_phys >= res.start &&
		    md->smem_phys + SMEM_MIN_SIZE - 1 <= res.end)
			ok = true;
	of_node_put(rmem);
	return ok;
}

/* --- power --- */

static int md1_power_on(struct md1 *md)
{
	struct regmap *spm = md->scpsys;
	u32 val;
	int ret;

	regmap_clear_bits(md->topckgen, TOPCK_CLK_MODE, MD1_CLK_OFF);

	regmap_clear_bits(spm, MD1_PWR_CON, PWR_RST_B);
	regmap_set_bits(spm, MD1_PWR_CON, PWR_ON);
	regmap_set_bits(spm, MD1_PWR_CON, PWR_ON_2ND);
	md->powered = true;
	ret = regmap_read_poll_timeout(spm, PWR_STATUS, val, val & PWR_STA_MD1,
				       10, 100000);
	if (!ret)
		ret = regmap_read_poll_timeout(spm, PWR_STATUS_2ND, val,
					       val & PWR_STA_MD1, 10, 100000);
	if (ret)
		return ret;
	regmap_clear_bits(spm, MD1_PWR_CON, PWR_SRAM_PDN);
	regmap_set_bits(spm, MD_SRAM_ISO_CON, BIT(0));
	regmap_clear_bits(spm, MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(spm, MD1_PWR_CON, PWR_CLK_DIS);
	regmap_set_bits(spm, MD1_PWR_CON, PWR_RST_B);
	regmap_clear_bits(spm, MD_EXTRA_PWR_CON, BIT(0));
	regmap_write(md->infra, INFRA_PROT_CLR, PROT_STEP2);
	regmap_write(md->infra, INFRA_PROT_1_CLR, PROT_1_MD2AP);
	regmap_write(md->infra, INFRA_PROT_CLR, PROT_AP2MD);
	return 0;
}

static void md1_protect(struct md1 *md, u32 set, u32 sta, u32 mask)
{
	u32 val;

	regmap_write(md->infra, set, mask);
	if (regmap_read_poll_timeout(md->infra, sta, val, (val & mask) == mask,
				     10, 100000))
		dev_warn(md->dev, "bus protection %#x did not settle: %#x\n",
			 mask, val);
}

static void md1_power_off(struct md1 *md)
{
	struct regmap *spm = md->scpsys;
	u32 val;

	if (!md->powered)
		return;
	md1_protect(md, INFRA_PROT_SET, INFRA_PROT_STA1, PROT_AP2MD);
	md1_protect(md, INFRA_PROT_SET, INFRA_PROT_STA1, PROT_STEP2);
	md1_protect(md, INFRA_PROT_1_SET, INFRA_PROT_1_STA1, PROT_1_MD2AP);
	regmap_set_bits(spm, MD_EXTRA_PWR_CON, BIT(0));
	regmap_set_bits(spm, MD1_PWR_CON, PWR_CLK_DIS);
	regmap_set_bits(spm, MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(spm, MD_SRAM_ISO_CON, BIT(0));
	regmap_set_bits(spm, MD1_PWR_CON, PWR_SRAM_PDN);
	regmap_clear_bits(spm, MD1_PWR_CON, PWR_ON);
	regmap_clear_bits(spm, MD1_PWR_CON, PWR_ON_2ND);
	if (regmap_read_poll_timeout(spm, PWR_STATUS, val,
				     !(val & PWR_STA_MD1), 10, 100000))
		dev_warn(md->dev, "still powered: %#x\n", val);
	regmap_update_bits(md->infra, INFRA_MD_SRCCLKENA, 0xff, 0);
	regmap_set_bits(md->topckgen, TOPCK_CLK_MODE, MD1_CLK_OFF);
	md->powered = false;
}

static int md1_pll_init(struct md1 *md)
{
	void __iomem *pll = md->pll, *sw = md->clksw;
	int ret, tries;
	u32 val;

	ret = readl_poll_timeout(pll, val, val, 20000, 1000000);
	if (ret)
		return dev_err_probe(md->dev, ret, "no PLL block\n");
	dev_info(md->dev, "PLL block version %#x\n", val);

	regmap_set_bits(md->apmixed, 0, BIT(1));	/* 26 MHz filter */
	udelay(100);

	writel(0x02020e93, pll + 0x4);
	writel(0x801713b1, pll + 0x60);
	writel(0x80171400, pll + 0x58);
	writel(0x80229e00, pll + 0x50);
	writel(0x80204e00, pll + 0x48);
	writel(0x80213c00, pll + 0x40);
	ret = readl_poll_timeout(pll + 0xc00, val, !(val & BIT(14)), 100,
				 1000000);
	if (ret)
		return dev_err_probe(md->dev, ret, "PLL busy: %#x\n", val);

	writel(readl(pll + 0x64) & ~BIT(7), pll + 0x64);
	writel(0x04c43100, pll + 0x104);
	for (tries = 0; tries < 10; tries++) {
		writel(0x00100010, pll + 0x10);
		ret = readl_poll_timeout(pll + 0x10, val, val == 0x00100010,
					 20000, 100000);
		if (!ret)
			break;
	}
	if (ret)
		return dev_err_probe(md->dev, ret, "PLL not on: %#x\n", val);

	ret = readl_poll_timeout(sw + 0x84, val, val & BIT(15), 20000,
				 1000000);
	if (ret)
		return dev_err_probe(md->dev, ret, "clock not ready: %#x\n",
				     val);
	writel(readl(sw + 0x24) | 0x3, sw + 0x24);
	writel(readl(sw + 0x24) | 0x058103fc, sw + 0x24);
	writel(readl(sw + 0x28) | 0x10, sw + 0x28);
	writel(0x1, sw + 0x20);
	writel(0xffff, pll + 0x314);
	writel(0xffff, pll + 0x318);
	writel(0x62930000, pll + 0xf00);
	return 0;
}

/* --- shared memory --- */

static void __iomem *md1_ring(void __iomem *p, u32 rx, u32 tx)
{
	u32 len = RING_CTL_LEN + rx + tx;

	memset_io(p, 0, len);
	writel(RING_HEADER, p);
	writel(RING_HEADER, p + 4);
	writel(rx, p + 16);
	writel(tx, p + 28);
	writel(RING_FOOTER, p + len - 8);
	writel(RING_FOOTER, p + len - 4);
	return p + len;
}

static u32 md1_used_words(const void __iomem *p, u32 size)
{
	u32 i, used = 0;

	for (i = 0; i < size; i += 8)
		used += !!readq_relaxed(p + i);
	return used;
}

/*
 * The modem keeps buffers in its log memory and trusts what it finds there.
 * The memory holds what an earlier system left or, after a time without
 * power, anything. So empty it as Planet's kernel does. The page with the
 * buffers' positions follows in md1_ccb_positions(). The counts tell whether
 * anything was there.
 */
static void md1_ccb_init(struct md1 *md)
{
	u32 i;

	if (!md->ccb)
		return;
	dev_info(md->dev, "log memory: %u of %u words in use, positions %u of %u; emptied\n",
		 md1_used_words(md->ccb, CCB_DATA_SIZE), CCB_DATA_SIZE / 8,
		 md1_used_words(md->smem + SMEM_CCB_CTRL, SMEM_CCB_CTRL_SIZE),
		 SMEM_CCB_CTRL_SIZE / 8);
	for (i = 0; i < CCB_SIZE; i += SZ_1M) {
		memset_io(md->ccb + i, 0, SZ_1M);
		cond_resched();
	}
}

/*
 * The buffers in the log memory, as Planet's kernel lays them out
 * (ccb_configs). Each has a slot of 64 bytes on the page with the positions,
 * half for each direction, from the modem first:
 *   0 the modem's mark, 4 to 0x10 positions, 0x14 page size, 0x18 buffer
 *   size, 0x1c our mark
 */
#define CCB_SLOT		64
#define CCB_HALF		32
#define CCB_PAGE_SIZE		0x14
#define CCB_BUF_SIZE		0x18
#define CCB_AP_MARK		0x1c
#define CCB_MD_READY		0xddbbccaa
#define CCB_AP_READY		0xeeff0011	/* set up, but nobody reads */

struct md1_ccb {
	u32 page[2], pages[2];	/* from the modem, to the modem */
};

#define CCB_UNUSED		{ { 128, 128 }, { 1, 1 } }

static const struct md1_ccb md1_ccbs[] = {
	{ { 1024, 1024 }, { 32, 32 } },
	{ { 20 * 1024, 128 }, { 6, 1 } },
	{ { 512, 1024 }, { 72, 32 } },
	{ { 512, 128 }, { 64, 1 } },
	{ { 512, 128 }, { 64, 1 } },
	{ { 512, 128 }, { 256, 1 } },
	CCB_UNUSED, CCB_UNUSED, CCB_UNUSED, CCB_UNUSED, CCB_UNUSED, CCB_UNUSED,
	CCB_UNUSED, CCB_UNUSED, CCB_UNUSED, CCB_UNUSED, CCB_UNUSED,
	{ { 128, 128 }, { 5, 1 } },
	{ { 512, 1024 }, { 32, 16 } },
	{ { 65 * 1024, 65 * 1024 }, { 8, 8 } },
};

/*
 * On Android and Gemian Planet's program ccci_mdinit fills this page right
 * after the kernel's answer to the modem (ccci_ccb_init_users). The modem
 * learns the place of the page from that answer, so fill it just before.
 */
static void md1_ccb_positions(struct md1 *md)
{
	void __iomem *p = md->smem + SMEM_CCB_CTRL;
	int i, d;

	memset_io(p, 0, SMEM_CCB_CTRL_SIZE);
	for (i = 0; i < ARRAY_SIZE(md1_ccbs); i++)
		for (d = 0; d < 2; d++, p += CCB_HALF) {
			writel(md1_ccbs[i].page[d], p + CCB_PAGE_SIZE);
			writel(md1_ccbs[i].page[d] * md1_ccbs[i].pages[d],
			       p + CCB_BUF_SIZE);
			writel(CCB_AP_READY, p + CCB_AP_MARK);
		}
}

/* How many buffers the modem has taken into use. */
static unsigned int md1_ccb_taken(struct md1 *md)
{
	void __iomem *p = md->smem + SMEM_CCB_CTRL;
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(md1_ccbs); i++, p += CCB_SLOT)
		n += readl(p) == CCB_MD_READY &&
		     readl(p + CCB_HALF) == CCB_MD_READY;
	return n;
}

static void md1_smem_init(struct md1 *md)
{
	void __iomem *p;
	int i;

	memset_io(md->smem, 0, SMEM_CCB_CTRL);
	p = md->smem + SMEM_CCB_CTRL + SMEM_CCB_CTRL_SIZE;
	memset_io(p, 0, md->smem + SMEM_AUDIO - p);
	p = md->smem + SMEM_AUDIO + SMEM_AUDIO_SIZE;
	memset_io(p, 0, md->smem + SMEM_MIN_SIZE - p);

	p = md->smem + SMEM_RINGS;
	for (i = 0; i < RINGS; i++) {
		md->ring[i] = p;
		p = md1_ring(p, ring_rx_kb[i] * SZ_1K, ring_tx_kb[i] * SZ_1K);
	}
	p = md->smem + SMEM_RINGS_EXP;
	for (i = 0; i < RINGS; i++)
		p = md1_ring(p, ring_exp_kb[i] * SZ_1K, ring_exp_kb[i] * SZ_1K);
}

/* where the modem sees a place in the shared memory */
static u32 md1_view(struct md1 *md, u32 offset)
{
	return MD_VIEW_SMEM + offset +
	       (u32)(md->smem_phys & (MD_SMEM_ALIGN - 1));
}

static void md1_ccif_reset(struct md1 *md)
{
	u32 dbg = md1_view(md, SMEM_MDSS_DBG);
	void __iomem *sram = md->ap_ccif + CCIF_SRAM;

	regmap_write(md->infra, INFRA_RST2_SET, RST2_AP_MD_CCIF);
	regmap_write(md->infra, INFRA_RST2_CLR, RST2_AP_MD_CCIF);
	memset_io(sram, 0, CCIF_SRAM_SIZE);
	memset_io(md->md_ccif + CCIF_SRAM, 0, CCIF_SRAM_SIZE);
	writel(SRAM_MAGIC, sram + CCIF_SRAM_SIZE - 12);
	writel(dbg, sram + CCIF_SRAM_SIZE - 8);
	writel(SMEM_MDSS_DBG_SIZE, sram + CCIF_SRAM_SIZE - 4);
}

/* --- messages --- */

static u32 md1_collect(struct md1 *md)
{
	unsigned long flags;
	u32 ch, all;

	spin_lock_irqsave(&md->irq_lock, flags);
	ch = readl(md->ap_ccif + CCIF_RCHNUM);
	if (ch)
		writel(ch, md->ap_ccif + CCIF_ACK);
	md->channels |= ch;
	all = md->channels;
	spin_unlock_irqrestore(&md->irq_lock, flags);
	return all;
}

static irqreturn_t md1_ccif_irq(int irq, void *data)
{
	struct md1 *md = data;

	md->irqs++;
	md1_collect(md);
	WRITE_ONCE(md->kick, true);
	wake_up(&md->wq);
	pm_wakeup_dev_event(md->dev, AWAKE_MS, true);
	return IRQ_HANDLED;
}

static irqreturn_t md1_wdt_irq(int irq, void *data)
{
	struct md1 *md = data;

	md->wdt = true;
	pm_wakeup_dev_event(md->dev, AWAKE_MS, true);
	wake_up(&md->wq);
	return IRQ_HANDLED;
}

static void md1_stats(struct md1 *md, u32 stats[2])
{
	int i;

	/* the vendor driver trusts only the third read */
	for (i = 0; i < 3; i++) {
		stats[0] = readl(md->boot_stats);
		stats[1] = readl(md->boot_stats + 4);
	}
}

static int md1_wait_hs1(struct md1 *md)
{
	unsigned long end = jiffies + msecs_to_jiffies(HS1_TIMEOUT_MS);
	ktime_t t0 = ktime_get();
	u32 stats[2], last[2] = { ~0, ~0 }, ch;
	__le32 *hs = (__le32 *)&md->hs1;
	int i;

	do {
		ch = md1_collect(md);
		md1_stats(md, stats);
		if (stats[0] != last[0] || stats[1] != last[1]) {
			dev_info(md->dev, "%lld ms: boot status %#x %#x\n",
				 ktime_ms_delta(ktime_get(), t0),
				 stats[0], stats[1]);
			memcpy(last, stats, sizeof(last));
		}
		if (ch & CH_SRAM) {
			for (i = 0; i < sizeof(md->hs1) / 4; i++)
				hs[i] = cpu_to_le32(readl(md->ap_ccif +
							  CCIF_SRAM + i * 4));
			dev_info(md->dev, "message after %lld ms, %u interrupts\n",
				 ktime_ms_delta(ktime_get(), t0), md->irqs);
			return 0;
		}
		if (ch & CH_EXCEPTION)
			return -EIO;
		if (md->wdt)
			return -ESHUTDOWN;
		msleep(20);
	} while (time_before(jiffies, end));
	return -ETIMEDOUT;
}

static int md1_check_hs1(struct md1 *md)
{
	struct md_hs1 *hs = &md->hs1;
	int i;

	dev_info(md->dev, "header %08x %08x channel %u seq %#x id %08x, pattern %08x %08x\n",
		 le32_to_cpu(hs->hdr.data[0]), le32_to_cpu(hs->hdr.data[1]),
		 le16_to_cpu(hs->hdr.channel), le16_to_cpu(hs->hdr.seq),
		 le32_to_cpu(hs->hdr.reserved), le32_to_cpu(hs->head),
		 le32_to_cpu(hs->tail));
	if (le32_to_cpu(hs->hdr.data[1]) != MD_INIT_START_BOOT ||
	    le16_to_cpu(hs->hdr.channel) != CCCI_CONTROL_RX ||
	    le32_to_cpu(hs->hdr.reserved) != MD_INIT_CHK_ID ||
	    le32_to_cpu(hs->head) != MD_FEATURE_PATTERN ||
	    le32_to_cpu(hs->tail) != MD_FEATURE_PATTERN)
		return -EBADMSG;
	for (i = 0; i < FEATURE_COUNT; i++)
		if (hs->feature[i])
			dev_info(md->dev, "feature %d: support %u version %u\n",
				 i, hs->feature[i] & 0xf, hs->feature[i] >> 4);
	return 0;
}

/* --- answer --- */

/* Fills in one feature's data. Returns its length, or an error if unknown. */
static int md1_feature_data(struct md1 *md, int id, __le32 data[4])
{
	u32 ccb = MD_VIEW_CCB + (u32)(md->ccb_phys & (MD_CCB_ALIGN - 1));
	u32 v[4] = {}, len = 8;
	time64_t now;
	int i;

	switch (id) {
	case FT_BOOT_INFO:	/* control channel 0, normal start, no log */
	case FT_DMA_REMAP:
	case FT_32K_LESS:
	case FT_GPS_COCLOCK:
	case FT_EE_AFTER_EPOF:
		len = 16;
		break;
	case FT_EXCEPTION_SMEM:
		v[0] = md1_view(md, 0);
		v[1] = SZ_64K;
		break;
	case FT_CCIF_SMEM:
		v[0] = md1_view(md, SMEM_RINGS);
		v[1] = SMEM_RINGS_SIZE;
		break;
	case FT_CCIF_EXP_SMEM:
		v[0] = md1_view(md, SMEM_RINGS_EXP);
		v[1] = SMEM_RINGS_EXP_SIZE;
		break;
	case FT_RANDOM_SEED:
		len = 16;
		v[0] = get_random_u32();
		break;
	case FT_SBP_ID:		/* no operator's settings, all radio types */
		len = 16;
		v[1] = ALL_RADIO_TYPES;
		break;
	case FT_CCCI:		/* check sequence numbers, poll status */
		len = 16;
		v[0] = BIT(0) | BIT(1);
		break;
	case FT_TIME:		/* UTC */
		len = 16;
		now = ktime_get_real_seconds();
		v[0] = lower_32_bits(now);
		v[1] = upper_32_bits(now);
		break;
	case FT_C2K:
		len = 16;
		v[0] = C2K_SRLTE;
		break;
	case FT_CCB_SMEM:
		len = 16;
		v[0] = md1_view(md, SMEM_CCB_CTRL);
		v[1] = SMEM_CCB_CTRL_SIZE;
		v[2] = ccb;
		v[3] = CCB_DATA_SIZE;
		break;
	case FT_DHL_SMEM:
		v[0] = ccb + CCB_DATA_SIZE;
		v[1] = CCB_SIZE - CCB_DATA_SIZE;
		break;
	case FT_NETD_SMEM:
		v[0] = md1_view(md, SMEM_NETD);
		v[1] = SZ_4K;
		break;
	case FT_USB_SMEM:
		v[0] = md1_view(md, SMEM_USB);
		v[1] = SZ_4K;
		break;
	case FT_AUDIO_SMEM:
		v[0] = md1_view(md, SMEM_AUDIO);
		v[1] = SMEM_AUDIO_SIZE;
		break;
	case FT_LWA_SMEM:	/* empty, as in the vendor's table */
	case FT_CONSYS_SMEM:
		v[0] = md1_view(md, SZ_1M);
		break;
	case FT_CCMNI_MTU:
		len = 4;
		v[0] = MD1_DATA_MTU;
		break;
	case FT_MULTI_MPU:
		len = 0;
		break;
	default:
		return -EOPNOTSUPP;
	}
	for (i = 0; i < 4; i++)
		data[i] = cpu_to_le32(v[i]);
	return len;
}

static int md1_write_features(struct md1 *md)
{
	void __iomem *base = md->smem + SMEM_RUNTIME, *p = base;
	int i, len;

	memset_io(base, 0, SMEM_RUNTIME_AP_SIZE + SMEM_RUNTIME_MD_SIZE);
	for (i = 0; i < FEATURE_COUNT; i++) {
		u8 want = md->hs1.feature[i] & 0xf;
		u8 version = md->hs1.feature[i] >> 4;
		struct runtime_feature rt = { .id = i };
		__le32 data[4] = {};

		len = md1_feature_data(md, i, data);
		if (want == SUP_MUST && len < 0) {
			dev_warn(md->dev, "it needs feature %d, unknown here\n",
				 i);
			return len;
		}
		/* our version of every feature is 0 */
		if (want == SUP_MUST)
			rt.support = md->hs1.feature[i];
		else if (want == SUP_COMPATIBLE ||
			 (want == SUP_OPTIONAL && !version))
			rt.support = len < 0 ? SUP_NO : SUP_MUST;
		else if (want == SUP_OPTIONAL)
			rt.support = SUP_NO;
		else
			rt.support = md->hs1.feature[i];

		if ((rt.support & 0xf) != SUP_MUST)
			len = 0;
		if (p + sizeof(rt) + len > base + SMEM_RUNTIME_AP_SIZE)
			return -ENOSPC;
		rt.len = cpu_to_le32(len);
		memcpy_toio(p, &rt, sizeof(rt));
		memcpy_toio(p + sizeof(rt), data, len);
		p += sizeof(rt) + len;
	}
	return 0;
}

static int md1_answer(struct md1 *md)
{
	struct ap_hs hs = {
		.hdr.data[1] = cpu_to_le32(sizeof(hs)),
		.hdr.channel = cpu_to_le16(CCCI_CONTROL_TX),
		.hdr.reserved = cpu_to_le32(MD_INIT_CHK_ID),
		.head = cpu_to_le32(AP_FEATURE_PATTERN),
		.feature[1] = 1 << 4,
		.smem_support = cpu_to_le32(MULTI_MD_MPU_SUPPORT),
		.ap_runtime_addr = cpu_to_le32(md1_view(md, SMEM_RUNTIME)),
		.ap_runtime_size = cpu_to_le32(SMEM_RUNTIME_AP_SIZE),
		.md_runtime_addr = cpu_to_le32(md1_view(md, SMEM_RUNTIME +
							SMEM_RUNTIME_AP_SIZE)),
		.md_runtime_size = cpu_to_le32(SMEM_RUNTIME_MD_SIZE),
		.noncached_addr = cpu_to_le32(md1_view(md, 0)),
		.noncached_size = cpu_to_le32(md->smem_size),
		.cached_addr = cpu_to_le32(MD_VIEW_CCB +
				(u32)(md->ccb_phys & (MD_CCB_ALIGN - 1))),
		.cached_size = cpu_to_le32(CCB_SIZE),
		.tail = cpu_to_le32(AP_FEATURE_PATTERN),
	};
	void __iomem *dbm = md->smem + SMEM_DBM;
	const __le32 *w = (const __le32 *)&hs;
	int i, ret;

	if (!md->ccb_phys)
		return dev_err_probe(md->dev, -ENOENT, "no log memory\n");
	/* the older answer has another layout: not written, so not sent */
	if ((md->hs1.feature[FT_MULTI_MPU] & 0xf) != SUP_MUST &&
	    (md->hs1.feature[FT_MULTI_MPU] & 0xf) != SUP_OPTIONAL)
		return dev_err_probe(md->dev, -EOPNOTSUPP,
				     "it wants the older answer\n");
	ret = md1_write_features(md);
	if (ret)
		return ret;

	memset_io(dbm, 0, SMEM_DBM_SIZE);
	writel(SMEM_DBM_GUARD, dbm);
	writel(SMEM_DBM_GUARD, dbm + 4);
	writel(SMEM_DBM_GUARD, dbm + SMEM_DBM_SIZE - 8);
	writel(SMEM_DBM_GUARD, dbm + SMEM_DBM_SIZE - 4);
	md1_ccb_positions(md);

	for (i = 0; i < sizeof(hs) / 4; i++)
		writel(le32_to_cpu(w[i]),
		       md->ap_ccif + CCIF_SRAM + AP_HS_SRAM + i * 4);
	if (readl(md->ap_ccif + CCIF_BUSY) & CH_SRAM)
		return -EBUSY;
	writel(CH_SRAM, md->ap_ccif + CCIF_BUSY);
	writel(CH_SRAM_NR, md->ap_ccif + CCIF_TCHNUM);
	dev_info(md->dev, "answered\n");
	return 0;
}

/* --- listen --- */

static void md1_ring_copy(void *to, const void __iomem *buf, u32 size, u32 pos,
			  u32 len)
{
	u32 part;

	pos %= size;
	part = min(len, size - pos);
	memcpy_fromio(to, buf + pos, part);
	memcpy_fromio(to + part, buf, len - part);
}

/*
 * A file or service request holds a number, a count, then each argument as
 * length and data. Only a file's path is logged, never other content.
 */
static void md1_log_request(struct md1 *md, u16 channel, const u8 *p, u32 len)
{
	char path[64];
	u32 i, n = 0, arg;

	if (len < 8)
		return;
	dev_info(md->dev, "  request %#x, %u arguments\n",
		 get_unaligned_le32(p), get_unaligned_le32(p + 4));
	if (channel != CCCI_FS_RX || len < 16)
		return;
	arg = min(get_unaligned_le32(p + 8), len - 12);
	p += 12;
	if (arg < 6 || p[1] || p[2] != ':' || p[3])
		return;		/* not "Z:..." in UTF-16 */
	for (i = 0; i + 1 < arg && n < sizeof(path) - 1; i += 2) {
		if (!p[i] && !p[i + 1])
			break;
		path[n++] = p[i + 1] || p[i] < ' ' || p[i] > '~' ? '?' : p[i];
	}
	path[n] = 0;
	dev_info(md->dev, "  file %s\n", path);
}

/* --- serve --- */

static void md1_ring_fill(void __iomem *buf, u32 size, u32 pos,
			  const void *from, u32 len)
{
	u32 part;

	pos %= size;
	part = min(len, size - pos);
	memcpy_toio(buf + pos, from, part);
	memcpy_toio(buf, from + part, len - part);
}

/* Sends one message, header included, and sets the header's sequence. */
static int md1_send(struct md1 *md, int q, void *msg, u32 len)
{
	void __iomem *ring = md->ring[q];
	void __iomem *buf = ring + RING_BUFFER + ring_rx_kb[q] * SZ_1K;
	u32 size = ring_tx_kb[q] * SZ_1K, total = ALIGN(len, 8) + PKT_EXTRA;
	__le32 head[2] = { cpu_to_le32(PKT_HEADER), cpu_to_le32(len) };
	__le32 foot[2] = { cpu_to_le32(PKT_FOOTER), cpu_to_le32(PKT_FOOTER) };
	struct ccci_header *hdr = msg;
	u32 rd, wr, room, val;
	int tries, i;
	u16 seq;

	guard(mutex)(&md->tx_lock);
	for (tries = 0; ; tries++) {
		if (!md->serving)
			return -ENOTCONN;
		rd = readl(ring + RING_TX_READ);
		wr = readl(ring + RING_TX_WRITE);
		if (rd >= size || wr >= size)
			return -EBADMSG;
		room = (rd > wr ? rd - wr : size + rd - wr) - 1;
		if (total < room)
			break;
		if (tries == 100)
			return -ENOBUFS;
		msleep(20);
	}

	switch (le16_to_cpu(hdr->channel)) {
	case CCCI_FS_TX:
		i = 1;
		break;
	case CCCI_AT_TX:
		i = 2;
		break;
	case CCCI_SPEECH_TX:
		i = 3;
		break;
	default:
		i = 0;
	}
	seq = md->seq[i]++ & ~CCCI_SEQ_ASSERT;
	/* once it is up, its tasks interrupt each other and mix the order */
	if (!READ_ONCE(md->hs2))
		seq |= CCCI_SEQ_ASSERT;
	hdr->seq = cpu_to_le16(seq);

	md1_ring_fill(buf, size, wr, head, sizeof(head));
	md1_ring_fill(buf, size, wr + 8, msg, len);
	md1_ring_fill(buf, size, wr + total - 8, foot, sizeof(foot));
	mb();	/* the packet before its position */
	writel((wr + total) % size, ring + RING_TX_WRITE);
	mb();	/* the position before the bell */
	val = readl(md->ap_ccif + CCIF_BUSY);
	if (!(val & BIT(q))) {
		writel(BIT(q), md->ap_ccif + CCIF_BUSY);
		writel(q, md->ap_ccif + CCIF_TCHNUM);
	}
	return 0;
}

static u8 *md1_rpc_put(u8 *p, const void *data, u32 len)
{
	put_unaligned_le32(len, p);
	memset(p + 4 + round_down(len, 4), 0, 4);
	memcpy(p + 4, data, len);
	return p + 4 + ALIGN(len, 4);
}

/*
 * Answers a question about the board. Planet's kernel looks the names up in
 * its device tree. Its boot log on this Cosmo shows that it finds no SIM slot
 * switch, none of the modem's GPIOs and no other value, so the answers here
 * are the ones for "not found".
 */
/*
 * The inputs of the converter that the modem may ask for, by the names that
 * Planet's device tree gives them. The place in the list is the input.
 */
static const char * const md1_adc_names[] = {
	"ADC_RFTMP", "ADC_APTMP", "ADC_FDD_Rf_Params_Dynamic_Custom",
};

static int md1_adc_number(const char *name)
{
	int i = match_string(md1_adc_names, ARRAY_SIZE(md1_adc_names), name);

	return i < 0 ? RPC_ERR_FAILED : i;
}

/*
 * One reading as the modem expects it, 0 to 4095 for 0 to 1.5 V, or -1. The
 * converter's driver only gives whole millivolts, so take the middle of the
 * readings that round to that: at most 2 steps off.
 */
static int md1_adc_value(struct md1 *md, u32 number)
{
	struct iio_channel *chan;
	char name[8];
	int ret, mv;

	if (number >= ARRAY_SIZE(md1_adc_names))
		return -1;
	snprintf(name, sizeof(name), "adc%u", number);
	/* not in probe: the converter's module may be loaded later */
	chan = iio_channel_get(md->dev, name);
	if (IS_ERR(chan)) {
		dev_warn(md->dev, "  no converter input %u (%pe)\n", number,
			 chan);
		return -1;
	}
	ret = iio_read_channel_processed(chan, &mv);
	iio_channel_release(chan);
	if (ret < 0 || mv < 0 || mv >= 1500)
		return -1;
	return (mv * 4096 + 2048) / 1500;
}

/* The converter's part of a request for GPIOs and the converter together. */
static void md1_rpc_adc(struct md1 *md, u32 wants, const u8 *in, u8 *out)
{
	u32 count = get_unaligned_le32(in + ADC_NAME_LEN + 4), sum = 0, i;
	int number = get_unaligned_le32(in + ADC_NAME_LEN), value;
	char name[ADC_NAME_LEN + 1] = "";

	if (wants & RPC_WANTS_ADC_NUMBER) {
		memcpy(name, in, ADC_NAME_LEN);
		number = md1_adc_number(name);
		if (number < 0)
			return;
		put_unaligned_le32(number, out);
	}
	if (!(wants & RPC_WANTS_ADC_VALUE) || count > ADC_MAX_READINGS)
		return;
	for (i = 0; i < count; i++) {
		value = md1_adc_value(md, number);
		if (value < 0)
			return;
		sum += value;
	}
	put_unaligned_le32(sum, out + 4);
}

static int md1_rpc(struct md1 *md, int q, u8 *msg, u32 len)
{
	u32 hdr_len = sizeof(struct ccci_header), op, count, i, arg_len[RPC_ARGS];
	struct ccci_header *hdr = (void *)msg;
	u8 *arg[RPC_ARGS], *p, *end = msg + len, *out;
	__le32 word[3];
	char name[40] = "";
	int value, n = 2, ret;
	u32 id, from;

	if (len < hdr_len + 8 || len > RPC_MAX)
		return -EBADMSG;
	op = get_unaligned_le32(msg + hdr_len);
	count = get_unaligned_le32(msg + hdr_len + 4);
	if (count > RPC_ARGS)
		return -EBADMSG;
	p = msg + hdr_len + 8;
	for (i = 0; i < count; i++) {
		if (end - p < 4)
			return -EBADMSG;
		arg_len[i] = get_unaligned_le32(p);
		arg[i] = p + 4;
		if (arg_len[i] > end - arg[i])
			return -EBADMSG;
		p = arg[i] + min_t(u32, ALIGN(arg_len[i], 4), end - arg[i]);
	}
	/* a place on the board, never anything private */
	from = op == RPC_BOARD_VALUE ? 2 : 0;
	if (count && ((op >= RPC_EINT_NUMBER && op <= RPC_SIM_EINT) || from ||
		      op == RPC_PROPERTY))
		for (i = 0; i + from < arg_len[0] && i < sizeof(name) - 1; i++) {
			if (!arg[0][i + from])
				break;
			name[i] = isprint(arg[0][i + from]) ?
				  arg[0][i + from] : '?';
		}
	else if (op == RPC_GPIO_ADC && count && arg_len[0])
		scnprintf(name, sizeof(name), "%u bytes, wants %#x",
			  arg_len[0], arg[0][0]);

	u8 *answer __free(kfree) = kzalloc(RPC_MAX, GFP_KERNEL);
	u8 *big __free(kfree) = kzalloc(128, GFP_KERNEL);
	if (!answer || !big)
		return -ENOMEM;
	memset(big, 0x0f, 128);
	out = answer + hdr_len + 8;

	switch (op) {
	case RPC_EINT_NUMBER:
	case RPC_GPIO_NUMBER:
		value = count < 2 ? RPC_ERR_PARAM : RPC_ERR_FAILED;
		break;
	case RPC_ADC_NUMBER:
		value = count < 2 ? RPC_ERR_PARAM : md1_adc_number(name);
		break;
	case RPC_ADC_VALUE:
		if (count == 1 && arg_len[0] >= 4)
			value = md1_adc_value(md, get_unaligned_le32(arg[0]));
		else
			value = RPC_ERR_PARAM;
		break;
	case RPC_DRAM_TYPE:
		value = count ? RPC_ERR_PARAM : RPC_ERR_FAILED;
		n = 3;
		break;
	case RPC_SIM_EINT:
		value = count < 3 ? RPC_ERR_PARAM : RPC_ERR_NO_SIM_EINT;
		break;
	case RPC_GPIO_ADC:	/* two lengths of request, for 3 or 10 GPIOs */
		value = 0;
		if (count == 1 && arg_len[0] == 157) {
			n = -32;
			md1_rpc_adc(md, arg[0][0], arg[0] + 116, big + 24);
		} else if (count == 1 && arg_len[0] == 425) {
			n = -88;
			md1_rpc_adc(md, get_unaligned_le16(arg[0]),
				    arg[0] + 384, big + 80);
		} else {
			value = RPC_ERR_PARAM;
		}
		break;
	case RPC_QUEUE_MAP:	/* for mobile data, which is not there yet */
		value = count == 1 ? 0 : RPC_ERR_PARAM;
		break;
	case RPC_BOARD_VALUE:
		value = count == 1 ? 0 : RPC_ERR_PARAM;
		if (!value)
			n = -68;
		break;
	case RPC_PROPERTY:	/* an Android setting: not set, so empty */
		value = count == 1 ? 0 : RPC_ERR_PARAM;
		if (!value) {
			n = -1;
			big[0] = 0;
		}
		break;
	case RPC_RANDOM:
		value = count == 1 ? 0 : RPC_ERR_PARAM;
		break;
	default:
		value = RPC_ERR_UNKNOWN;
		n = 1;
	}
	for (i = 0; i < ARRAY_SIZE(word); i++)
		word[i] = cpu_to_le32(value);
	if (op == RPC_RANDOM && !value)
		word[1] = cpu_to_le32(get_random_u32());
	out = md1_rpc_put(out, &word[0], 4);
	if (n < 0) {
		out = md1_rpc_put(out, big, -n);
		n = 2;
	} else {
		for (i = 1; i < n; i++)
			out = md1_rpc_put(out, &word[i], 4);
	}
	id = op | RPC_ANSWER;
	put_unaligned_le32(id, answer + hdr_len);
	put_unaligned_le32(n, answer + hdr_len + 4);

	memcpy(answer, hdr, hdr_len);
	hdr = (void *)answer;
	hdr->channel = cpu_to_le16(CCCI_RPC_TX);
	hdr->data[1] = cpu_to_le32(out - answer);
	ret = md1_send(md, q, answer, out - answer);
	if (md->logged <= MAX_LOGGED || value == RPC_ERR_UNKNOWN)
		dev_info(md->dev, "  service %#x %s: answered %d%s\n", op, name,
			 value, ret ? ", not sent" : "");
	return ret;
}

/* Hands a file request to /dev/md1-files. */
static void md1_files_put(struct md1 *md, int q, const u8 *data, u32 len)
{
	struct md1_msg *msg = kmalloc(struct_size(msg, data, len + 4), GFP_KERNEL);

	if (!msg)
		return;
	msg->pos = 0;
	msg->len = len + 4;
	put_unaligned_le32(len, msg->data);
	memcpy(msg->data + 4, data, len);
	md->files_q = q;
	md->files_asked = jiffies;
	WRITE_ONCE(md->files_due, true);
	scoped_guard(spinlock, &md->files_lock) {
		if (md->files_waiting < FILES_MAX_WAITING) {
			list_add_tail(&msg->list, &md->files_in);
			md->files_waiting++;
			msg = NULL;
		}
	}
	kfree(msg);
	wake_up(&md->wq);
}

static void md1_files_clear(struct md1 *md)
{
	struct md1_msg *msg, *next;
	LIST_HEAD(old);

	guard(mutex)(&md->write_lock);	/* not under a reader */
	scoped_guard(spinlock, &md->files_lock) {
		list_splice_init(&md->files_in, &old);
		md->files_waiting = 0;
	}
	list_for_each_entry_safe(msg, next, &old, list)
		kfree(msg);
}

static int md1_files_open(struct inode *inode, struct file *file)
{
	struct md1 *md = container_of(file->private_data, struct md1, misc);

	if (test_and_set_bit(0, &md->files_open))
		return -EBUSY;
	md1_files_clear(md);
	WRITE_ONCE(md->files_due, false);
	WRITE_ONCE(md->files_ready, true);
	return stream_open(inode, file);
}

static int md1_files_release(struct inode *inode, struct file *file)
{
	struct md1 *md = container_of(file->private_data, struct md1, misc);

	WRITE_ONCE(md->files_ready, false);
	if (md->serving)
		WRITE_ONCE(md->stop, true);
	wake_up(&md->wq);
	kfree(md->files_out);
	md->files_out = NULL;
	clear_bit(0, &md->files_open);
	return 0;
}

/* A stream: the length of each message as 32 bits, then the message. */
static ssize_t md1_files_read(struct file *file, char __user *to, size_t count,
			      loff_t *pos)
{
	struct md1 *md = container_of(file->private_data, struct md1, misc);
	struct md1_msg *msg;
	size_t part;
	int ret;

	ret = wait_event_interruptible(md->wq, READ_ONCE(md->files_waiting));
	if (ret)
		return ret;
	/* one reader, and only it takes messages away while serving */
	guard(mutex)(&md->write_lock);
	scoped_guard(spinlock, &md->files_lock)
		msg = list_first_entry_or_null(&md->files_in, struct md1_msg,
					       list);
	if (!msg)
		return -EAGAIN;
	part = min_t(size_t, count, msg->len - msg->pos);
	if (copy_to_user(to, msg->data + msg->pos, part))
		return -EFAULT;
	msg->pos += part;
	if (msg->pos == msg->len) {
		scoped_guard(spinlock, &md->files_lock) {
			list_del(&msg->list);
			md->files_waiting--;
		}
		kfree(msg);
	}
	return part;
}

static ssize_t md1_files_write(struct file *file, const char __user *from,
			       size_t count, loff_t *pos)
{
	struct md1 *md = container_of(file->private_data, struct md1, misc);
	struct md1_msg *msg;
	struct ccci_header *hdr;
	u32 want, part;
	int ret;

	guard(mutex)(&md->write_lock);
	msg = md->files_out;
	if (!msg) {
		msg = kmalloc(struct_size(msg, data, MSG_MAX + 4), GFP_KERNEL);
		if (!msg)
			return -ENOMEM;
		msg->pos = 0;
		msg->len = 4;
		md->files_out = msg;
	}
	want = msg->len - msg->pos;
	part = min_t(size_t, count, want);
	if (copy_from_user(msg->data + msg->pos, from, part))
		return -EFAULT;
	msg->pos += part;
	if (msg->pos < msg->len)
		return part;
	if (msg->len == 4) {
		want = get_unaligned_le32(msg->data);
		if (want < sizeof(*hdr) || want > MSG_MAX) {
			msg->pos = 0;
			return -EMSGSIZE;
		}
		msg->len += want;
		return part;
	}
	want = msg->len - 4;
	memmove(msg->data, msg->data + 4, want);
	msg->pos = 0;
	msg->len = 4;
	hdr = (void *)msg->data;
	hdr->channel = cpu_to_le16(CCCI_FS_TX);
	/* before the modem can answer with its next request */
	WRITE_ONCE(md->files_due, false);
	ret = md1_send(md, md->files_q, msg->data, want);
	return ret ?: part;
}

static const struct file_operations md1_files_fops = {
	.owner = THIS_MODULE,
	.open = md1_files_open,
	.release = md1_files_release,
	.read = md1_files_read,
	.write = md1_files_write,
};

/* --- commands --- */

/* For the report of a crash: AT+CLCK of AT+CLCK="SC",2, as values can be private */
static void md1_at_note(struct md1 *md, const char *data, u32 len)
{
	u32 i;

	if (len < 2 || toupper(data[0]) != 'A' || toupper(data[1]) != 'T')
		return;
	for (i = 0; i < min_t(u32, len, sizeof(md->at_name) - 1); i++) {
		if (!isascii(data[i]) || !(isalpha(data[i]) || strchr("+*^%&$", data[i])))
			break;
		md->at_name[i] = data[i];
	}
	md->at_name[i] = 0;
	md->at_asked = jiffies;
	WRITE_ONCE(md->at_due, true);
}

static int md1_at_send(struct md1 *md, const void *data, u32 len)
{
	struct ccci_header *hdr;

	u8 *msg __free(kfree) = kzalloc(sizeof(*hdr) + len, GFP_KERNEL);
	if (!msg)
		return -ENOMEM;
	hdr = (void *)msg;
	hdr->data[1] = cpu_to_le32(sizeof(*hdr) + len);
	hdr->channel = cpu_to_le16(CCCI_AT_TX);
	memcpy(msg + sizeof(*hdr), data, len);
	md1_at_note(md, data, len);
	return md1_send(md, AT_QUEUE, msg, sizeof(*hdr) + len);
}

static int md1_port_start(struct wwan_port *port)
{
	struct md1 *md = wwan_port_get_drvdata(port);

	WRITE_ONCE(md->port_open, true);
	return 0;
}

static void md1_port_stop(struct wwan_port *port)
{
	struct md1 *md = wwan_port_get_drvdata(port);

	WRITE_ONCE(md->port_open, false);
}

static int md1_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct md1 *md = wwan_port_get_drvdata(port);
	u32 pos, len;
	int ret;

	/* one piece, because we ask for no limit on their size */
	for (pos = 0; pos < skb->len; pos += len) {
		len = min_t(u32, skb->len - pos, AT_MAX);
		ret = md1_at_send(md, skb->data + pos, len);
		if (ret)
			return ret;
	}
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops md1_port_ops = {
	.start = md1_port_start,
	.stop = md1_port_stop,
	.tx = md1_port_tx,
};

/*
 * /dev/md1-at carries the modem's command channel as it is, for one program
 * at a time. It is only as safe as that program: commands here can make the
 * modem transmit.
 */
static int md1_at_open(struct inode *inode, struct file *file)
{
	struct md1 *md = container_of(file->private_data, struct md1, at_misc);

	if (test_and_set_bit(0, &md->at_open))
		return -EBUSY;
	return stream_open(inode, file);
}

static int md1_at_release(struct inode *inode, struct file *file)
{
	struct md1 *md = container_of(file->private_data, struct md1, at_misc);

	clear_bit(0, &md->at_open);
	return 0;
}

static ssize_t md1_at_read(struct file *file, char __user *to, size_t count,
			   loff_t *pos)
{
	struct md1 *md = container_of(file->private_data, struct md1, at_misc);
	unsigned int copied;
	int ret;

	ret = wait_event_interruptible(md->wq, !kfifo_is_empty(&md->at_in));
	if (ret)
		return ret;
	guard(mutex)(&md->at_lock);
	ret = kfifo_to_user(&md->at_in, to, count, &copied);
	return ret ?: copied;
}

static ssize_t md1_at_write(struct file *file, const char __user *from,
			    size_t count, loff_t *pos)
{
	struct md1 *md = container_of(file->private_data, struct md1, at_misc);
	u32 len = min_t(size_t, count, AT_MAX);
	int ret;

	if (!READ_ONCE(md->hs2) || READ_ONCE(md->use_port))
		return -ENOTCONN;
	u8 *data __free(kfree) = memdup_user(from, len);
	if (IS_ERR(data))
		return PTR_ERR(no_free_ptr(data));
	ret = md1_at_send(md, data, len);
	return ret ?: len;
}

static void md1_at_put(struct md1 *md, const u8 *data, u32 len)
{
	struct sk_buff *skb;

	WRITE_ONCE(md->at_due, false);
	if (md->use_port) {
		/* unread messages would pile up without end */
		if (!md->port || !READ_ONCE(md->port_open))
			return;
		skb = alloc_skb(len, GFP_KERNEL);
		if (!skb)
			return;
		skb_put_data(skb, data, len);
		wwan_port_rx(md->port, skb);
		return;
	}
	if (kfifo_in(&md->at_in, data, len) != len)
		dev_warn(md->dev, "  answers lost: nobody reads them\n");
	wake_up(&md->wq);
}

static const struct file_operations md1_at_fops = {
	.open = md1_at_open,
	.release = md1_at_release,
	.read = md1_at_read,
	.write = md1_at_write,
};

static int md1_speech_send(void *priv, void *msg, u32 len)
{
	return md1_send(priv, SPEECH_QUEUE, msg, len);
}

/* Returns 1 for a packet, 0 when there is none. */
static int md1_ring_next(struct md1 *md, int q, bool *hs2, bool serve)
{
	void __iomem *ring = md->ring[q];
	u32 size = ring_rx_kb[q] * SZ_1K;
	u32 rd, wr, avail, len, total;
	struct ccci_header hdr;
	__le32 w[2], w_len;
	u8 body[160];
	u16 channel;

	if (!size)
		return 0;
	rd = readl(ring + RING_RX_READ);
	wr = readl(ring + RING_RX_WRITE);
	if (rd >= size || wr >= size)
		return -EBADMSG;
	rmb();	/* the packet is written before the position */
	avail = wr >= rd ? wr - rd : wr + size - rd;
	if (avail < PKT_EXTRA + sizeof(hdr))
		return 0;
	ring += RING_BUFFER;
	md1_ring_copy(w, ring, size, rd, sizeof(w));
	w_len = w[1];
	len = le32_to_cpu(w_len);
	if (le32_to_cpu(w[0]) != PKT_HEADER || len < sizeof(hdr) || len > size)
		return -EBADMSG;
	total = ALIGN(len, 8) + PKT_EXTRA;
	if (total > avail)
		return 0;
	md1_ring_copy(w, ring, size, rd + total - 8, sizeof(w));
	if (le32_to_cpu(w[0]) != PKT_FOOTER || le32_to_cpu(w[1]) != PKT_FOOTER)
		return -EBADMSG;
	md1_ring_copy(&hdr, ring, size, rd + 8, sizeof(hdr));
	channel = le16_to_cpu(hdr.channel);

	if (md->logged < MAX_LOGGED &&
	    !(channel == CCCI_FS_RX && READ_ONCE(md->files_ready))) {
		md->logged++;
		dev_info(md->dev, "queue %d channel %u: %u bytes\n", q,
			 channel, len);
		if (channel == CCCI_CONTROL_RX || channel == CCCI_SYSTEM_RX)
			dev_info(md->dev, "  control %#x\n",
				 le32_to_cpu(hdr.data[1]));
		if (channel == CCCI_FS_RX || channel == CCCI_RPC_RX) {
			len = min_t(u32, len - sizeof(hdr), sizeof(body));
			md1_ring_copy(body, ring, size, rd + 8 + sizeof(hdr),
				      len);
			md1_log_request(md, channel, body, len);
		}
	}
	len = le32_to_cpu(w_len);
	if (serve && (channel == CCCI_FS_RX || channel == CCCI_RPC_RX ||
		      channel == CCCI_AT_RX || channel == CCCI_SPEECH_RX)) {
		u8 *msg __free(kfree) = kmalloc(MSG_MAX, GFP_KERNEL);

		if (msg && len <= MSG_MAX) {
			md1_ring_copy(msg, ring, size, rd + 8, len);
			if (channel == CCCI_FS_RX)
				md1_files_put(md, q, msg, len);
			else if (channel == CCCI_AT_RX)
				md1_at_put(md, msg + sizeof(hdr),
					   len - sizeof(hdr));
			else if (channel == CCCI_SPEECH_RX)
				md1_speech_receive(&md->speech, msg, len);
			else if (md1_rpc(md, q, msg, len) == -EBADMSG)
				dev_warn(md->dev, "  odd service request\n");
		} else {
			dev_warn(md->dev, "  %u bytes not served\n", len);
		}
	}
	if (channel == CCCI_CONTROL_RX &&
	    le32_to_cpu(hdr.data[1]) == MD_INIT_START_BOOT &&
	    le32_to_cpu(hdr.reserved) != MD_INIT_CHK_ID)
		*hs2 = true;
	mb();	/* done with the packet before giving its place back */
	writel((rd + total) % size, md->ring[q] + RING_RX_READ);
	return 1;
}

static void md1_port_create(struct md1 *md)
{
	struct wwan_port *port;

	md->at_name[0] = 0;
	port = wwan_create_port(md->dev, WWAN_PORT_AT, &md1_port_ops, NULL, md);
	if (IS_ERR(port))
		dev_warn(md->dev, "no port for commands: %pe\n", port);
	else
		md->port = port;
}

/*
 * Until something happens, or for a time. The system may freeze this process
 * here and sleep. The run's lock is held meanwhile: nothing else that has to
 * freeze waits for it.
 */
static void md1_pause(struct md1 *md, unsigned long pause)
{
#define md1_awaited	(READ_ONCE(md->kick) || READ_ONCE(md->stop) || \
			 READ_ONCE(md->wdt))
	long __ret = pause;

	if (!___wait_cond_timeout(md1_awaited))
		___wait_event(md->wq, ___wait_cond_timeout(md1_awaited),
			      (TASK_KILLABLE | TASK_FREEZABLE_UNSAFE), 0, pause,
			      __ret = schedule_timeout(__ret));
#undef md1_awaited
}

/* Listens for a time, or with 0 until "stop", and with serve also answers. */
static int md1_listen(struct md1 *md, unsigned int ms, bool serve)
{
	/* the interrupt wakes us; the pause only covers a lost one */
	unsigned long pause = msecs_to_jiffies(ms ? 20 : 250);
	ktime_t t0 = ktime_get();
	/* time asleep counts */
	ktime_t end = ktime_add_ms(ktime_get_boottime(), ms);
	unsigned int packets = 0;
	bool hs2 = false;
	int q, ret;
	u32 ch;

	md->logged = 0;
	do {
		WRITE_ONCE(md->kick, false);
		ch = md1_collect(md);
		for (q = 0; q < RINGS; q++) {
			while ((ret = md1_ring_next(md, q, &hs2, serve)) > 0)
				packets++;
			if (ret < 0)
				return dev_err_probe(md->dev, ret,
						     "queue %d is damaged\n",
						     q);
		}
		if (hs2 && !md->hs2) {
			WRITE_ONCE(md->hs2, true);
			dev_info(md->dev, "handshake 2 after %lld ms and %u messages\n",
				 ktime_ms_delta(ktime_get(), t0), packets);
			dev_info(md->dev, "log buffers: %u of %zu taken by the modem\n",
				 md1_ccb_taken(md), ARRAY_SIZE(md1_ccbs));
			if (serve)
				md1_speech_start(&md->speech);
			if (md->use_port)
				md1_port_create(md);
		}
		if (ch & CH_EXCEPTION)
			return dev_err_probe(md->dev, -EIO,
					     "it stopped after %u messages, %u of %zu log buffers taken\n",
					     packets, md1_ccb_taken(md),
					     ARRAY_SIZE(md1_ccbs));
		if (md->wdt)
			return -ESHUTDOWN;
		md1_pause(md, pause);
		if (fatal_signal_pending(current))
			WRITE_ONCE(md->stop, true);
	} while ((!ms || ktime_before(ktime_get_boottime(), end)) &&
		 !READ_ONCE(md->stop));
	scnprintf(md->result, sizeof(md->result),
		  "%s, then %u messages, handshake 2 %s%s\n",
		  serve ? "served" : "answered", packets,
		  hs2 ? "received" : "not seen",
		  READ_ONCE(md->stop) ? ", stopped early" : "");
	return 0;
}

static int md1_boot(struct md1 *md, u32 step, u32 seconds)
{
	u32 val;
	int ret;

	md1_ccb_init(md);
	md1_smem_init(md);
	writel(1, md->ap_ccif + CCIF_CON);

	ret = md1_power_on(md);
	if (ret)
		return dev_err_probe(md->dev, ret, "no power\n");
	dev_info(md->dev, "powered\n");

	/* let us reach the modem's registers, and the modem not ours */
	regmap_clear_bits(md->infra, INFRA_AP2MD_DUMMY, BIT(0));
	md1_protect(md, INFRA_PROT_1_SET, INFRA_PROT_1_STA1, PROT_1_MD2AP);
	regmap_update_bits(md->infra, INFRA_MD_SRCCLKENA, 0xff, 0x21);
	ret = md1_pll_init(md);
	if (ret)
		return ret;
	writel(MD_WDT_OFF, md->rgu);
	dev_info(md->dev, "clocks running, starting\n");

	writel(1, md->boot_en);
	readl(md->boot_en);
	/* and the other way round */
	md1_protect(md, INFRA_PROT_SET, INFRA_PROT_STA1, PROT_AP2MD);
	regmap_write(md->infra, INFRA_PROT_1_CLR, PROT_1_MD2AP);
	ret = regmap_read_poll_timeout(md->infra, INFRA_PROT_1_STA1, val,
				       !(val & PROT_1_MD2AP), 10, 100000);
	if (ret)
		return dev_err_probe(md->dev, ret, "bus still closed\n");
	regmap_set_bits(md->infra, INFRA_AP2MD_DUMMY, BIT(0));

	/* the modem is of use without mobile data */
	if (step >= 3 && md1_data_start(md->data))
		dev_warn(md->dev, "no mobile data\n");

	ret = md1_wait_hs1(md);
	if (!ret)
		ret = md1_check_hs1(md);
	if (ret)
		return ret;
	strscpy(md->result, "handshake 1 received\n");
	if (step == 1)
		return 0;
	if (step >= 3) {
		guard(mutex)(&md->tx_lock);
		md->serving = true;
	}
	ret = md1_answer(md);
	if (ret)
		return ret;
	if (step == 2)
		return md1_listen(md, LISTEN_MS, false);
	return md1_listen(md, step == 4 ? 0 : seconds * 1000, true);
}

/* --- a crash --- */

struct crash_core {
	char name[11];
	u8 offender;
} __packed;

/* what the modem leaves at SMEM_MDSS_DBG; its version is 0xab00xxxx */
struct crash_record {
	__le32 version;
	__le32 num_cores;
	struct crash_core core[8];
	__le16 type;
	u8 format;
	u8 class;		/* 0: assertion, 1: fatal error */
	u8 memory_delay;
	u8 vpe;
	u8 tc;
	u8 pad;
	union {
		struct {
			char file[256];
			__le32 line;
			__le32 value[3];
			__le32 lr;
		} __packed assertion;
		struct {
			__le32 code[3];
			char unit[8];
			u8 cadefa;
			u8 has_file;
			u8 section;
			u8 pad[5];
			__le32 status;
			__le32 sp;
			__le32 pc;
			__le32 lr;
			__le32 address;
			__le32 cause;
			char file[220];
		} __packed fatal;
	};
} __packed;
static_assert(offsetof(struct crash_record, assertion) == 112);
static_assert(offsetof(struct crash_record, fatal.file) == 164);
static_assert(sizeof(struct crash_record) == 388);

static bool md1_has_record(struct md1 *md)
{
	return readl(md->smem + SMEM_MDSS_DBG) >> 16 == 0xab00;
}

static void md1_bell(struct md1 *md, u32 bell)
{
	if (readl(md->ap_ccif + CCIF_BUSY) & BIT(bell))
		return;
	writel(BIT(bell), md->ap_ccif + CCIF_BUSY);
	writel(bell, md->ap_ccif + CCIF_TCHNUM);
}

/*
 * The modem says that it crashed and is still powered: log where and why.
 * The record is places in the modem's program and numbers, no settings.
 */
static void md1_crash(struct md1 *md)
{
	struct crash_record *rec __free(kfree) = kzalloc(sizeof(*rec),
							 GFP_KERNEL);
	bool cleared = false;
	const char *core = "?";
	__le32 *word = (__le32 *)rec;
	int i;

	dev_err(md->dev, "crash: last file request %u ms ago, %s\n",
		jiffies_to_msecs(jiffies - md->files_asked),
		READ_ONCE(md->files_due) ? "NOT ANSWERED" : "answered");
	if (md->at_name[0])
		dev_err(md->dev, "crash: last command %s %u ms ago, %s\n",
			md->at_name, jiffies_to_msecs(jiffies - md->at_asked),
			READ_ONCE(md->at_due) ? "NOT ANSWERED" : "answered");
	if (readl(md->smem + SMEM_SEQ_ERROR))
		dev_err(md->dev, "crash: a message to it was lost\n");

	/* it may want to hear from us before it writes the record */
	md1_bell(md, BELL_CRASH_SEEN);
	for (i = 0; i < 250 && !md1_has_record(md); i++) {
		if (i > 50 && !cleared && (md1_collect(md) & CH_CLEARED)) {
			md1_data_stop(md->data);
			md1_bell(md, BELL_QUEUES_CLEARED);
			cleared = true;
		}
		msleep(20);
	}
	if (!rec || !md1_has_record(md)) {
		dev_err(md->dev, "crash: no record, channels %#x\n",
			md1_collect(md));
		return;
	}
	msleep(100);	/* the version comes first */
	for (i = 0; i < sizeof(*rec) / 4; i++)
		word[i] = cpu_to_le32(readl(md->smem + SMEM_MDSS_DBG + i * 4));
	for (i = 0; rec->class == 1 && i < sizeof(rec->fatal.unit); i++)
		if (!isascii(rec->fatal.unit[i]))
			rec->fatal.unit[i] = '?';	/* never filled in */

	for (i = 0; i < ARRAY_SIZE(rec->core); i++) {
		if (i < le32_to_cpu(rec->num_cores) && rec->core[i].offender) {
			core = rec->core[i].name;
			break;
		}
	}
	dev_err(md->dev, "crash: type %#x, class %u, on %*pE\n",
		le16_to_cpu(rec->type), rec->class,
		(int)strnlen(core, sizeof(rec->core[0].name)), core);
	if (rec->class == 0) {
		dev_err(md->dev, "crash: assertion in %*pE line %u, values %#x %#x %#x, from %#x\n",
			(int)strnlen(rec->assertion.file,
				     sizeof(rec->assertion.file)),
			rec->assertion.file, le32_to_cpu(rec->assertion.line),
			le32_to_cpu(rec->assertion.value[0]),
			le32_to_cpu(rec->assertion.value[1]),
			le32_to_cpu(rec->assertion.value[2]),
			le32_to_cpu(rec->assertion.lr));
	} else if (rec->class == 1) {
		dev_err(md->dev, "crash: codes %#x %#x %#x, unit %*pE\n",
			le32_to_cpu(rec->fatal.code[0]),
			le32_to_cpu(rec->fatal.code[1]),
			le32_to_cpu(rec->fatal.code[2]),
			(int)strnlen(rec->fatal.unit, sizeof(rec->fatal.unit)),
			rec->fatal.unit);
		dev_err(md->dev, "crash: pc %#x lr %#x address %#x cause %#x\n",
			le32_to_cpu(rec->fatal.pc), le32_to_cpu(rec->fatal.lr),
			le32_to_cpu(rec->fatal.address),
			le32_to_cpu(rec->fatal.cause));
		if (rec->fatal.has_file == 1)
			dev_err(md->dev, "crash: in %*pE\n",
				(int)strnlen(rec->fatal.file,
					     sizeof(rec->fatal.file)),
				rec->fatal.file);
	}
}

static ssize_t start_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct md1 *md = dev_get_drvdata(dev);
	u32 step, val, seconds = SERVE_S;
	int i, ret;

	if (sscanf(buf, "%u %u", &step, &seconds) < 1 || step < 1 || step > 4 ||
	    !seconds || seconds > SERVE_MAX_S)
		return -EINVAL;
	if (!md->from_tags) {
		dev_err(dev, "no start without the bootloader's memory layout\n");
		return -ENODATA;
	}
	/* not waiting for it: that would keep the system from sleeping */
	ACQUIRE(mutex_try, lock)(&md->lock);
	if (ACQUIRE_ERR(mutex_try, &lock))
		return -EBUSY;

	ret = clk_bulk_prepare_enable(md->num_clks, md->clks);
	if (ret)
		return ret;
	md->channels = 0;
	md->irqs = 0;
	md->wdt = false;
	md->stop = false;
	md->hs2 = false;
	md->use_port = step == 4;
	memset(md->seq, 0, sizeof(md->seq));
	md1_files_clear(md);
	scoped_guard(mutex, &md->at_lock)
		kfifo_reset_out(&md->at_in);

	/* left on by the bootloader or an earlier kernel: start from off */
	regmap_read(md->scpsys, PWR_STATUS, &val);
	if (val & PWR_STA_MD1) {
		dev_info(dev, "was already powered\n");
		md->powered = true;
		md1_power_off(md);
	}
	md1_ccif_reset(md);
	md1_data_reset(md->data);
	for (i = 0; i < ARRAY_SIZE(md->irq); i++)
		enable_irq(md->irq[i]);
	ret = md1_boot(md, step, seconds);
	/* nobody writes to the rings once this is false */
	scoped_guard(mutex, &md->tx_lock)
		md->serving = false;
	md1_speech_stop(&md->speech);
	if (md->port) {
		wwan_remove_port(md->port);
		md->port = NULL;
	}
	if (ret)
		scnprintf(md->result, sizeof(md->result),
			  "failed (%d), channels %#x, watchdog %d\n", ret,
			  md->channels, md->wdt);
	if (ret && (md->channels & CH_EXCEPTION))
		md1_crash(md);
	md1_data_stop(md->data);
	md1_power_off(md);
	md1_data_clear(md->data);
	for (i = 0; i < ARRAY_SIZE(md->irq); i++)
		disable_irq(md->irq[i]);
	md1_ccif_reset(md);
	clk_bulk_disable_unprepare(md->num_clks, md->clks);
	dev_info(dev, "powered off: %s", md->result);
	return ret ?: count;
}
static DEVICE_ATTR_WO(start);

static ssize_t stop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct md1 *md = dev_get_drvdata(dev);

	WRITE_ONCE(md->stop, true);
	wake_up(&md->wq);
	return count;
}
static DEVICE_ATTR_WO(stop);

static ssize_t result_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct md1 *md = dev_get_drvdata(dev);
	ssize_t ret;

	/* a run holds the lock, and can take all day */
	if (!mutex_trylock(&md->lock))
		return sysfs_emit(buf, "running\n");
	ret = sysfs_emit(buf, "%s", md->result);
	mutex_unlock(&md->lock);
	return ret;
}
static DEVICE_ATTR_RO(result);

static ssize_t speech_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct md1 *md = dev_get_drvdata(dev);
	int down = -24, up = 0, ret;
	unsigned int mode;

	if (sscanf(buf, "%u %d %d", &mode, &down, &up) < 1)
		return -EINVAL;
	ret = md1_speech_set(&md->speech, mode, down, up);
	return ret ?: count;
}

static ssize_t speech_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct md1 *md = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(md->speech.mode));
}
static DEVICE_ATTR_RW(speech);

/* --- sleep --- */

/*
 * The modem goes on by itself while the system sleeps, and wakes it with a
 * message. It must not wait for us then: not while it starts, during a call or
 * for a file. Only call this while something runs.
 */
static const char *md1_busy(struct md1 *md)
{
	if (!READ_ONCE(md->serving) || !READ_ONCE(md->hs2))
		return "it is starting or stopping";
	if (READ_ONCE(md->speech.mode))
		return "the sound of a call is on";
	if (READ_ONCE(md->files_due) &&
	    time_before(jiffies, md->files_asked +
				 msecs_to_jiffies(FILES_ANSWER_MS)))
		return "it waits for a file";
	return NULL;
}

/* Early, so that nothing is frozen for a sleep that can't be. */
static int md1_pm(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct md1 *md = container_of(nb, struct md1, pm);
	const char *busy;

	if (event != PM_SUSPEND_PREPARE && event != PM_HIBERNATION_PREPARE)
		return NOTIFY_DONE;
	if (!mutex_is_locked(&md->lock))
		return NOTIFY_DONE;
	busy = event == PM_HIBERNATION_PREPARE ? "it runs" : md1_busy(md);
	if (!busy)
		return NOTIFY_DONE;
	dev_info(md->dev, "no sleep: %s\n", busy);
	return notifier_from_errno(-EBUSY);
}

/* All processes are frozen, the listener too, or they never started a run. */
static int md1_suspend(struct device *dev)
{
	struct md1 *md = dev_get_drvdata(dev);
	const char *busy;
	int i;

	if (!mutex_is_locked(&md->lock))
		return 0;
	busy = READ_ONCE(md->kick) ? "a message came" : md1_busy(md);
	if (busy) {
		dev_info(dev, "no sleep: %s\n", busy);
		return -EBUSY;
	}
	md->wakes = device_may_wakeup(dev);
	for (i = 0; md->wakes && i < ARRAY_SIZE(md->irq); i++)
		enable_irq_wake(md->irq[i]);
	md1_data_suspend(md->data);
	md->asleep = true;
	return 0;
}

/* The mailbox and half of the data engine lost their registers. */
static int md1_resume_noirq(struct device *dev)
{
	struct md1 *md = dev_get_drvdata(dev);

	if (!md->asleep)
		return 0;
	writel(1, md->ap_ccif + CCIF_CON);
	md1_data_restore(md->data);
	return 0;
}

static int md1_resume(struct device *dev)
{
	struct md1 *md = dev_get_drvdata(dev);
	int i;

	if (!md->asleep)
		return 0;
	md->asleep = false;
	md1_data_resume(md->data);
	for (i = 0; md->wakes && i < ARRAY_SIZE(md->irq); i++)
		disable_irq_wake(md->irq[i]);
	WRITE_ONCE(md->kick, true);	/* look for messages at once */
	return 0;
}

static const struct dev_pm_ops md1_pm_ops = {
	.suspend = pm_sleep_ptr(md1_suspend),
	.resume_noirq = pm_sleep_ptr(md1_resume_noirq),
	.resume = pm_sleep_ptr(md1_resume),
};

static struct attribute *md1_attrs[] = {
	&dev_attr_start.attr,
	&dev_attr_stop.attr,
	&dev_attr_result.attr,
	&dev_attr_speech.attr,
	NULL
};
ATTRIBUTE_GROUPS(md1);

static int md1_probe(struct platform_device *pdev)
{
	static const struct {
		const char *name;
		size_t offset;
	} maps[] = {
		{ "mediatek,scpsys", offsetof(struct md1, scpsys) },
		{ "mediatek,infracfg", offsetof(struct md1, infra) },
		{ "mediatek,topckgen", offsetof(struct md1, topckgen) },
		{ "mediatek,apmixedsys", offsetof(struct md1, apmixed) },
	};
	struct device *dev = &pdev->dev;
	struct regmap *map;
	struct md1 *md;
	int i, ret;

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	md->dev = dev;
	mutex_init(&md->lock);
	mutex_init(&md->tx_lock);
	mutex_init(&md->write_lock);
	mutex_init(&md->at_lock);
	spin_lock_init(&md->irq_lock);
	spin_lock_init(&md->files_lock);
	init_waitqueue_head(&md->wq);
	INIT_LIST_HEAD(&md->files_in);
	strscpy(md->result, "not started\n");
	platform_set_drvdata(pdev, md);

	for (i = 0; i < ARRAY_SIZE(maps); i++) {
		map = syscon_regmap_lookup_by_phandle(dev->of_node,
						      maps[i].name);
		if (IS_ERR(map))
			return dev_err_probe(dev, PTR_ERR(map), "%s\n",
					     maps[i].name);
		*(struct regmap **)((void *)md + maps[i].offset) = map;
	}
	md->ap_ccif = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(md->ap_ccif))
		return PTR_ERR(md->ap_ccif);
	md->md_ccif = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(md->md_ccif))
		return PTR_ERR(md->md_ccif);
	md->boot_stats = devm_ioremap(dev, MD_BOOT_STATS, 8);
	md->pll = devm_ioremap(dev, MD_PLLMIXED, SZ_4K);
	md->clksw = devm_ioremap(dev, MD_CLKSW, SZ_4K);
	md->rgu = devm_ioremap(dev, MD_RGU, 0x300);
	md->boot_en = devm_ioremap(dev, MD_BOOT_VECTOR_EN, 4);
	if (!md->boot_stats || !md->pll || !md->clksw || !md->rgu ||
	    !md->boot_en)
		return -ENOMEM;

	md->num_clks = devm_clk_bulk_get_all(dev, &md->clks);
	if (md->num_clks <= 0)
		return dev_err_probe(dev, md->num_clks ?: -ENOENT, "clocks\n");

	ret = md1_smem_from_tags(md);
	md->from_tags = !ret;
	if (ret) {
		dev_info(dev, "no memory layout from the bootloader (%d)\n",
			 ret);
		if (ret == -ENODEV)
			return ret;
		ret = md1_smem_from_reservations(md);
		if (ret)
			return dev_err_probe(dev, ret, "no shared memory\n");
	}
	dev_info(dev, "shared memory %pa, %zu bytes\n", &md->smem_phys,
		 md->smem_size);
	if (md->smem_size < SMEM_MIN_SIZE || !md1_smem_is_reserved(md))
		return dev_err_probe(dev, -EINVAL, "bad shared memory\n");
	md1_find_ccb(md);
	md->smem = devm_ioremap_wc(dev, md->smem_phys, SMEM_MIN_SIZE);
	if (!md->smem)
		return -ENOMEM;
	if (md->ccb_phys) {
		md->ccb = devm_ioremap_wc(dev, md->ccb_phys, CCB_SIZE);
		if (!md->ccb)
			return -ENOMEM;
	}

	md->speech.dev = dev;
	md->speech.mem = md->smem + SMEM_AUDIO;
	md->speech.send = md1_speech_send;
	md->speech.priv = md;
	md1_speech_init(&md->speech);

	for (i = 0; i < ARRAY_SIZE(md->irq); i++) {
		md->irq[i] = platform_get_irq(pdev, i);
		if (md->irq[i] < 0)
			return md->irq[i];
		/* off until the mailbox has its clocks */
		ret = devm_request_irq(dev, md->irq[i],
				       i < 2 ? md1_ccif_irq : md1_wdt_irq,
				       IRQF_NO_AUTOEN, dev_name(dev), md);
		if (ret)
			return ret;
	}

	md->misc.minor = MISC_DYNAMIC_MINOR;
	md->misc.name = "md1-files";
	md->misc.fops = &md1_files_fops;
	md->misc.mode = 0600;
	md->misc.parent = dev;
	md->at_misc.minor = MISC_DYNAMIC_MINOR;
	md->at_misc.name = "md1-at";
	md->at_misc.fops = &md1_at_fops;
	md->at_misc.mode = 0600;
	md->at_misc.parent = dev;
	ret = kfifo_alloc(&md->at_in, AT_WAITING, GFP_KERNEL);
	if (ret)
		return ret;
	md->data = md1_data_probe(pdev, md->infra);
	if (IS_ERR(md->data)) {
		ret = PTR_ERR(md->data);
		goto err_fifo;
	}
	ret = misc_register(&md->misc);
	if (ret)
		goto err_data;
	ret = misc_register(&md->at_misc);
	if (ret)
		goto err_files;
	device_init_wakeup(dev, true);
	md->pm.notifier_call = md1_pm;
	ret = register_pm_notifier(&md->pm);
	if (ret)
		goto err_at;
	return 0;

err_at:
	device_init_wakeup(dev, false);
	misc_deregister(&md->at_misc);
err_files:
	misc_deregister(&md->misc);
err_data:
	md1_data_remove(md->data);
err_fifo:
	kfifo_free(&md->at_in);
	return ret;
}

static void md1_remove(struct platform_device *pdev)
{
	struct md1 *md = platform_get_drvdata(pdev);

	unregister_pm_notifier(&md->pm);
	device_init_wakeup(&pdev->dev, false);
	misc_deregister(&md->at_misc);
	misc_deregister(&md->misc);
	md1_data_remove(md->data);
	md1_files_clear(md);
	kfifo_free(&md->at_in);
}

static const struct of_device_id md1_of_match[] = {
	{ .compatible = "mediatek,mt6771-md1" },
	{ }
};
MODULE_DEVICE_TABLE(of, md1_of_match);

static struct platform_driver md1_driver = {
	.probe = md1_probe,
	.remove = md1_remove,
	.driver = {
		.name = "md1-mt6771",
		.of_match_table = md1_of_match,
		.dev_groups = md1_groups,
		.pm = pm_sleep_ptr(&md1_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(md1_driver);

MODULE_DESCRIPTION("MT6771 built-in modem");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
