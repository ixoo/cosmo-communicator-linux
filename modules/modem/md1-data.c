// SPDX-License-Identifier: GPL-2.0-only
/*
 * Mobile data of the MT6771's built-in modem: its DMA engine (CLDMA) and the
 * network devices on top of it.
 *
 * The engine moves plain IP packets between two rings of descriptors in our
 * memory and the modem. There is one ring for received packets, and one of the
 * four for sending is used. Each packet carries the number of the connection it
 * belongs to, and each connection is one network device: wwan0 is number 0,
 * others are added with "ip link add ... type wwan linkid N".
 *
 * Nothing is sent unless a device is up and something sends on it, and the
 * modem drops it unless a connection was opened with commands first.
 *
 * Registers and descriptors follow ccci_hif_cldma.c and mt6771/cldma_reg.h in
 * Planet's kernel (github.com/gemian/cosmo-linux-kernel-4.4),
 * Copyright (C) 2015-2017 MediaTek Inc., GPL version 2.
 */
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/rtnetlink.h>
#include <linux/wwan.h>

#include "md1-data.h"

/* INFRACFG */
#define RST_AO_SET		0x140
#define RST_AO_CLR		0x144
#define   RST_AO_CLDMA		BIT(6)
#define RST_PD_SET		0x150
#define RST_PD_CLR		0x154
#define   RST_PD_CLDMA		BIT(2)
#define CLDMA_CTRL		0xc00
#define   CLDMA_BUSY_NO_WAKE	BIT(1)

/* the half that always has power */
#define AO_TX_START_BK(q)	(0x004 + 4 * (q))
#define AO_TX_START_BK_HI	0x014
#define AO_RX_CFG		0x400
#define   RX_CFG_ON		BIT(0)
#define AO_RX_START		0x404
#define AO_RX_START_HI		0x40c
#define AO_RX_STATUS		0x414
#define AO_RX_MTU		0x418
#define AO_RX_MASK		0x800
#define AO_RX_UNMASK_CMD	0x804
#define AO_RX_MASK_CMD		0x808

/* the other half */
#define PD_TX_START(q)		(0x000 + 4 * (q))
#define PD_TX_START_HI		0x010
#define PD_TX_STATUS		0x028
#define PD_TX_START_CMD		0x030
#define PD_TX_RESUME_CMD	0x034
#define PD_TX_STOP_CMD		0x038
#define PD_RX_START_CMD		0x404
#define PD_RX_RESUME_CMD	0x408
#define PD_RX_STOP_CMD		0x40c
#define PD_TX_IRQ		0x800
#define PD_TX_UNMASK_CMD	0x808
#define PD_TX_MASK_CMD		0x80c
#define PD_TX_ERR(n)		(0x810 + 4 * (n))
#define PD_TX_ERR_UNMASK(n)	(0x820 + 4 * (n))
#define PD_TX_ERR_MASK(n)	(0x828 + 4 * (n))
#define PD_RX_IRQ		0x830
#define PD_RX_ERR(n)		(0x838 + 4 * (n))
#define PD_RX_ERR_UNMASK(n)	(0x848 + 4 * (n))
#define PD_RX_ERR_MASK(n)	(0x850 + 4 * (n))
#define PD_BUSY			0x860

#define ALL_QUEUES		0xf
#define TXQ			0
#define TX_IRQ_DONE		BIT(TXQ)
#define TX_IRQ_EMPTY		BIT(4 + TXQ)
#define TX_IRQ_ERROR		BIT(8 + TXQ)
#define TX_IRQS			(TX_IRQ_DONE | TX_IRQ_EMPTY | TX_IRQ_ERROR)
/* one byte per event in the status register, one bit in the mask registers */
#define RX_IRQ_DONE		BIT(0)
#define RX_IRQ_EMPTY		BIT(8)
#define RX_IRQ_ERROR		BIT(16)
#define RX_IRQS			(RX_IRQ_DONE | RX_IRQ_EMPTY | RX_IRQ_ERROR)
#define RX_MASKS		0x7

/* descriptors */
#define DESC_HW			BIT(0)	/* the engine's turn */
#define DESC_LIST		BIT(1)	/* points to a list of buffers */
#define DESC_IRQ		BIT(7)
#define BUF_LAST		BIT(0)

struct tx_desc {
	u8 flags;
	u8 unused;
	u8 high;		/* address bits 32-35: buffer, next << 4 */
	u8 link;
	__le32 next;
	__le32 buf;
	__le16 len;
	__le16 number;
};

struct tx_buf {
	u8 flags;
	u8 unused;
	u8 high;
	u8 unused2;
	__le32 next;
	__le32 buf;
	__le16 len;
	__le16 unused3;
};

struct rx_desc {
	u8 flags;
	u8 unused;
	__le16 size;
	__le32 next;
	__le32 buf;
	__le16 len;
	u8 high;
	u8 unused2;
};

static_assert(sizeof(struct tx_desc) == 16);
static_assert(sizeof(struct tx_buf) == 16);
static_assert(sizeof(struct rx_desc) == 16);

/* in front of every received packet */
struct rx_header {
	__le16 count;
	u8 flow;
	u8 link;		/* number in bits 0-4, kind of network above */
};

#define LINKS			21
#define RX_RING			256
#define TX_RING			256
#define TX_WAKE			(TX_RING / 4)

struct slot {
	struct sk_buff *skb;
	dma_addr_t dma;
	unsigned int len;
};

struct link {
	struct md1_data *data;
	u8 id;
};

struct md1_data {
	struct device *dev;
	struct regmap *infra;
	void __iomem *ao, *pd;
	int irq;
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct net_device __rcu *links[LINKS];
	bool running;		/* changed under rtnl and tx_lock */
	bool asleep;		/* changed under tx_lock */

	struct rx_desc *rx;
	struct slot rx_slot[RX_RING];
	unsigned int rx_pos;

	struct tx_desc *tx;	/* and as many struct tx_buf after them */
	spinlock_t tx_lock;
	struct slot tx_slot[TX_RING];
	unsigned int tx_head, tx_tail;	/* free running */
	bool tx_started, tx_full;

	dma_addr_t rx_dma, tx_dma;
	unsigned long received, sent, dropped, errors;
};

/* --- registers --- */

/* as Planet's driver does: the opposite register has to be cleared first */
static void rx_mask(struct md1_data *d, u32 cmd, u32 bits)
{
	u32 other = cmd == AO_RX_MASK_CMD ? AO_RX_UNMASK_CMD : AO_RX_MASK_CMD;

	writel(readl(d->ao + other) & ~bits, d->ao + other);
	writel(bits, d->ao + cmd);
	readl(d->ao + cmd);
}

/* without this the modem cannot sleep */
static void clear_busy(struct md1_data *d)
{
	u32 busy = readl(d->pd + PD_BUSY);

	if (busy)
		writel(busy, d->pd + PD_BUSY);
}

/* the engine stops when it finds no descriptor of its own */
static void rx_resume(struct md1_data *d)
{
	if (!(readl(d->ao + AO_RX_STATUS) & BIT(0))) {
		writel(BIT(0), d->pd + PD_RX_RESUME_CMD);
		readl(d->pd + PD_RX_RESUME_CMD);
	}
}

static void tx_resume(struct md1_data *d)
{
	if (!d->tx_started) {
		writel(BIT(TXQ), d->pd + PD_TX_START_CMD);
		readl(d->pd + PD_TX_START_CMD);
		d->tx_started = true;
	} else if (!(readl(d->pd + PD_TX_STATUS) & BIT(TXQ))) {
		writel(BIT(TXQ), d->pd + PD_TX_RESUME_CMD);
		readl(d->pd + PD_TX_RESUME_CMD);
	}
}

/* --- receiving --- */

static struct sk_buff *rx_alloc(struct md1_data *d, dma_addr_t *dma, gfp_t gfp)
{
	struct sk_buff *skb = __netdev_alloc_skb(NULL, MD1_DATA_BUF, gfp);

	if (!skb)
		return NULL;
	*dma = dma_map_single(d->dev, skb->data, MD1_DATA_BUF, DMA_FROM_DEVICE);
	if (dma_mapping_error(d->dev, *dma)) {
		dev_kfree_skb_any(skb);
		return NULL;
	}
	return skb;
}

static void rx_give(struct md1_data *d, unsigned int i)
{
	struct rx_desc *desc = &d->rx[i];
	dma_addr_t next = d->rx_dma + (i + 1) % RX_RING * sizeof(*desc);
	dma_addr_t buf = d->rx_slot[i].dma;

	desc->size = cpu_to_le16(MD1_DATA_BUF);
	desc->next = cpu_to_le32(lower_32_bits(next));
	desc->buf = cpu_to_le32(lower_32_bits(buf));
	desc->high = (upper_32_bits(buf) & 0xf) |
		     (upper_32_bits(next) & 0xf) << 4;
	desc->len = 0;
	dma_wmb();
	WRITE_ONCE(desc->flags, DESC_IRQ | DESC_HW);
}

static void rx_packet(struct md1_data *d, struct sk_buff *skb)
{
	const struct rx_header *hdr = (void *)skb->data;
	struct net_device *dev = NULL;
	unsigned int id;
	u8 version;

	if (skb->len <= sizeof(*hdr))
		goto drop;
	id = hdr->link & 0x1f;
	if (id < LINKS)
		dev = rcu_dereference(d->links[id]);
	if (!dev || !netif_running(dev))
		goto drop;
	skb_pull(skb, sizeof(*hdr));
	version = skb->data[0] >> 4;
	if (version == 4) {
		skb->protocol = htons(ETH_P_IP);
	} else if (version == 6) {
		skb->protocol = htons(ETH_P_IPV6);
	} else {
		dev->stats.rx_errors++;
		goto drop;
	}
	skb->dev = dev;
	skb_reset_mac_header(skb);
	dev->stats.rx_packets++;
	dev->stats.rx_bytes += skb->len;
	d->received++;
	napi_gro_receive(&d->napi, skb);
	return;
drop:
	d->dropped++;
	dev_kfree_skb_any(skb);
}

static int rx_poll(struct md1_data *d, int budget)
{
	int done;

	for (done = 0; done < budget; done++) {
		struct slot *slot = &d->rx_slot[d->rx_pos];
		struct rx_desc *desc = &d->rx[d->rx_pos];
		struct sk_buff *skb = slot->skb, *fresh;
		dma_addr_t dma;
		unsigned int len;

		if (READ_ONCE(desc->flags) & DESC_HW)
			break;
		dma_rmb();
		len = le16_to_cpu(desc->len);
		/* without a new buffer this packet is lost, not the ring */
		fresh = len <= MD1_DATA_BUF ? rx_alloc(d, &dma, GFP_ATOMIC) :
					      NULL;
		if (fresh) {
			dma_unmap_single(d->dev, slot->dma, MD1_DATA_BUF,
					 DMA_FROM_DEVICE);
			slot->skb = fresh;
			slot->dma = dma;
			skb_put(skb, len);
			rx_packet(d, skb);
		} else {
			d->dropped++;
		}
		rx_give(d, d->rx_pos);
		d->rx_pos = (d->rx_pos + 1) % RX_RING;
	}
	rx_resume(d);
	return done;
}

/* --- sending --- */

static struct tx_buf *tx_bufs(struct md1_data *d)
{
	return (struct tx_buf *)(d->tx + TX_RING);
}

static void links_wake(struct md1_data *d)
{
	struct net_device *dev;
	int i;

	guard(rcu)();
	for (i = 0; i < LINKS; i++) {
		dev = rcu_dereference(d->links[i]);
		if (dev && netif_running(dev))
			netif_wake_queue(dev);
	}
}

/* called with tx_lock */
static void tx_free(struct md1_data *d, int budget)
{
	struct slot *slot = &d->tx_slot[d->tx_tail++ % TX_RING];

	dma_unmap_single(d->dev, slot->dma, slot->len, DMA_TO_DEVICE);
	napi_consume_skb(slot->skb, budget);
	slot->skb = NULL;
}

static void tx_poll(struct md1_data *d, int budget)
{
	guard(spinlock_bh)(&d->tx_lock);
	while (d->tx_tail != d->tx_head &&
	       !(READ_ONCE(d->tx[d->tx_tail % TX_RING].flags) & DESC_HW)) {
		dma_rmb();
		tx_free(d, budget);
		d->sent++;
	}
	if (d->running && d->tx_tail != d->tx_head)
		tx_resume(d);
	if (d->tx_full && TX_RING - (d->tx_head - d->tx_tail) >= TX_WAKE) {
		d->tx_full = false;
		links_wake(d);
	}
}

static netdev_tx_t link_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct link *link = wwan_netdev_drvpriv(dev);
	struct md1_data *d = link->data;
	unsigned int len = skb->len, i;
	struct tx_desc *desc;
	struct slot *slot;
	dma_addr_t dma;

	guard(spinlock_bh)(&d->tx_lock);
	if (!d->running || len > MD1_DATA_MTU)
		goto drop;
	if (d->asleep || d->tx_head - d->tx_tail >= TX_RING) {
		/* tx_poll() wakes every device once there is room */
		d->tx_full = true;
		netif_stop_queue(dev);
		return NETDEV_TX_BUSY;
	}
	dma = dma_map_single(d->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(d->dev, dma))
		goto drop;
	i = d->tx_head % TX_RING;
	slot = &d->tx_slot[i];
	slot->skb = skb;
	slot->dma = dma;
	slot->len = len;
	desc = &d->tx[i];
	tx_bufs(d)[i].buf = cpu_to_le32(lower_32_bits(dma));
	tx_bufs(d)[i].high = upper_32_bits(dma) & 0xf;
	tx_bufs(d)[i].len = cpu_to_le16(len);
	desc->len = cpu_to_le16(len);
	desc->link = link->id;
	/* once it is the engine's turn the packet can be freed at any time */
	dev->stats.tx_packets++;
	dev->stats.tx_bytes += len;
	dma_wmb();
	WRITE_ONCE(desc->flags, DESC_IRQ | DESC_LIST | DESC_HW);
	d->tx_head++;
	if (d->tx_head - d->tx_tail >= TX_RING) {
		d->tx_full = true;
		netif_stop_queue(dev);
	}
	tx_resume(d);
	return NETDEV_TX_OK;
drop:
	dev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

/* --- both --- */

static irqreturn_t data_irq(int irq, void *arg)
{
	struct md1_data *d = arg;
	u32 tx = readl(d->pd + PD_TX_IRQ), rx = readl(d->pd + PD_RX_IRQ);
	int i;

	if (!tx && !rx)
		return IRQ_NONE;
	writel(tx, d->pd + PD_TX_IRQ);
	writel(rx, d->pd + PD_RX_IRQ);
	if (tx & TX_IRQ_ERROR || rx & RX_IRQ_ERROR) {
		d->errors++;
		for (i = 0; i < 2; i++) {
			u32 txe = readl(d->pd + PD_TX_ERR(i));
			u32 rxe = readl(d->pd + PD_RX_ERR(i));

			dev_err_ratelimited(d->dev,
					    "data error %d: tx %#x rx %#x\n",
					    i, txe, rxe);
			writel(txe, d->pd + PD_TX_ERR(i));
			writel(rxe, d->pd + PD_RX_ERR(i));
		}
	}
	/* off until data_poll() has nothing left to do */
	writel(TX_IRQS, d->pd + PD_TX_MASK_CMD);
	rx_mask(d, AO_RX_MASK_CMD, RX_MASKS);
	napi_schedule(&d->napi);
	return IRQ_HANDLED;
}

static int data_poll(struct napi_struct *napi, int budget)
{
	struct md1_data *d = container_of(napi, struct md1_data, napi);
	int done;

	tx_poll(d, budget);
	done = rx_poll(d, budget);
	clear_busy(d);
	/* what arrived since the interrupt has set its status bit again */
	if (done < budget && napi_complete_done(napi, done)) {
		writel(TX_IRQS, d->pd + PD_TX_UNMASK_CMD);
		rx_mask(d, AO_RX_UNMASK_CMD, RX_MASKS);
	}
	return done;
}

/* --- network devices --- */

static int link_open(struct net_device *dev)
{
	netif_start_queue(dev);
	return 0;
}

static int link_stop(struct net_device *dev)
{
	netif_stop_queue(dev);
	return 0;
}

static const struct net_device_ops link_ops = {
	.ndo_open = link_open,
	.ndo_stop = link_stop,
	.ndo_start_xmit = link_xmit,
};

static void link_setup(struct net_device *dev)
{
	dev->netdev_ops = &link_ops;
	dev->type = ARPHRD_NONE;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP;
	dev->mtu = ETH_DATA_LEN;
	dev->min_mtu = ETH_MIN_MTU;
	dev->max_mtu = MD1_DATA_MTU;
	dev->tx_queue_len = 1000;
	dev->needs_free_netdev = true;
}

static int link_new(void *ctxt, struct net_device *dev, u32 id,
		    struct netlink_ext_ack *extack)
{
	struct link *link = wwan_netdev_drvpriv(dev);
	struct md1_data *d = ctxt;
	int ret;

	ASSERT_RTNL();
	if (id >= LINKS)
		return -EINVAL;
	if (rtnl_dereference(d->links[id]))
		return -EBUSY;
	link->data = d;
	link->id = id;
	if (!d->running)
		netif_carrier_off(dev);
	ret = register_netdevice(dev);
	if (!ret)
		rcu_assign_pointer(d->links[id], dev);
	return ret;
}

static void link_del(void *ctxt, struct net_device *dev, struct list_head *head)
{
	struct link *link = wwan_netdev_drvpriv(dev);
	struct md1_data *d = ctxt;

	/* the network core waits for readers before it frees the device */
	RCU_INIT_POINTER(d->links[link->id], NULL);
	unregister_netdevice_queue(dev, head);
}

static const struct wwan_ops data_wwan_ops = {
	.priv_size = sizeof(struct link),
	.setup = link_setup,
	.newlink = link_new,
	.dellink = link_del,
};

static void links_running(struct md1_data *d, bool on)
{
	struct net_device *dev;
	int i;

	rtnl_lock();
	scoped_guard(spinlock_bh, &d->tx_lock)
		d->running = on;
	for (i = 0; i < LINKS; i++) {
		dev = rtnl_dereference(d->links[i]);
		if (dev && on)
			netif_carrier_on(dev);
		else if (dev)
			netif_carrier_off(dev);
	}
	if (on)		/* stopped by a full ring in the last run */
		links_wake(d);
	rtnl_unlock();
}

/* --- start and stop --- */

/* the clock of the engine has to be on for these four */
void md1_data_reset(struct md1_data *d)
{
	if (!d)
		return;
	regmap_write(d->infra, RST_AO_SET, RST_AO_CLDMA);
	regmap_write(d->infra, RST_AO_CLR, RST_AO_CLDMA);
	regmap_write(d->infra, RST_PD_SET, RST_PD_CLDMA);
	regmap_write(d->infra, RST_PD_CLR, RST_PD_CLDMA);
	regmap_set_bits(d->infra, CLDMA_CTRL, CLDMA_BUSY_NO_WAKE);
}

static void rings_clear(struct md1_data *d)
{
	int i;

	for (i = 0; i < RX_RING; i++) {
		struct slot *slot = &d->rx_slot[i];

		if (!slot->skb)
			continue;
		dma_unmap_single(d->dev, slot->dma, MD1_DATA_BUF,
				 DMA_FROM_DEVICE);
		dev_kfree_skb_any(slot->skb);
		slot->skb = NULL;
	}
	scoped_guard(spinlock_bh, &d->tx_lock)
		while (d->tx_tail != d->tx_head)
			tx_free(d, 0);
}

static int rings_fill(struct md1_data *d)
{
	struct tx_buf *bufs = tx_bufs(d);
	dma_addr_t next, buf;
	int i;

	memset(d->rx, 0, RX_RING * sizeof(*d->rx));
	d->rx_pos = 0;
	for (i = 0; i < RX_RING; i++) {
		struct slot *slot = &d->rx_slot[i];

		slot->skb = rx_alloc(d, &slot->dma, GFP_KERNEL);
		if (!slot->skb) {
			rings_clear(d);
			return -ENOMEM;
		}
		rx_give(d, i);
	}
	memset(d->tx, 0, TX_RING * (sizeof(*d->tx) + sizeof(*bufs)));
	d->tx_head = 0;
	d->tx_tail = 0;
	d->tx_started = false;
	d->tx_full = false;
	for (i = 0; i < TX_RING; i++) {
		next = d->tx_dma + (i + 1) % TX_RING * sizeof(*d->tx);
		buf = d->tx_dma + TX_RING * sizeof(*d->tx) + i * sizeof(*bufs);
		d->tx[i].flags = DESC_IRQ | DESC_LIST;
		d->tx[i].next = cpu_to_le32(lower_32_bits(next));
		d->tx[i].buf = cpu_to_le32(lower_32_bits(buf));
		d->tx[i].high = (upper_32_bits(buf) & 0xf) |
				(upper_32_bits(next) & 0xf) << 4;
		bufs[i].flags = BUF_LAST;
	}
	return 0;
}

/* in the half that loses its registers when the system sleeps */
static void tx_place(struct md1_data *d, dma_addr_t desc)
{
	writel(lower_32_bits(desc), d->pd + PD_TX_START(TXQ));
	writel(upper_32_bits(desc) << (4 * TXQ), d->pd + PD_TX_START_HI);
	writel(lower_32_bits(desc), d->ao + AO_TX_START_BK(TXQ));
	writel(upper_32_bits(desc) << (4 * TXQ), d->ao + AO_TX_START_BK_HI);
}

static void errors_unmask(struct md1_data *d)
{
	int i;

	for (i = 0; i < 2; i++) {
		writel(~0, d->pd + PD_TX_ERR_UNMASK(i));
		writel(~0, d->pd + PD_RX_ERR_UNMASK(i));
	}
}

int md1_data_start(struct md1_data *d)
{
	u32 val;
	int ret;

	if (!d)
		return 0;
	d->received = 0;
	d->sent = 0;
	d->dropped = 0;
	d->errors = 0;
	ret = rings_fill(d);
	if (ret)
		return ret;

	writel(MD1_DATA_BUF, d->ao + AO_RX_MTU);
	writel(readl(d->ao + AO_RX_CFG) | RX_CFG_ON, d->ao + AO_RX_CFG);
	val = readl(d->ao + AO_RX_CFG);
	if (!(val & RX_CFG_ON)) {
		dev_err(d->dev, "data engine does not answer: %#x\n", val);
		rings_clear(d);
		return -EIO;
	}
	tx_place(d, d->tx_dma);
	writel(lower_32_bits(d->rx_dma), d->ao + AO_RX_START);
	writel(upper_32_bits(d->rx_dma), d->ao + AO_RX_START_HI);

	napi_enable(&d->napi);
	enable_irq(d->irq);
	writel(BIT(0), d->pd + PD_RX_START_CMD);
	readl(d->pd + PD_RX_START_CMD);
	errors_unmask(d);
	writel(TX_IRQS, d->pd + PD_TX_UNMASK_CMD);
	rx_mask(d, AO_RX_UNMASK_CMD, RX_MASKS);
	links_running(d, true);
	dev_info(d->dev, "data engine started, receiving %s\n",
		 readl(d->ao + AO_RX_STATUS) & BIT(0) ? "on" : "off");
	return 0;
}

void md1_data_stop(struct md1_data *d)
{
	int i;

	if (!d || !d->running)
		return;
	links_running(d, false);
	/* the last poll could turn the interrupts on again, so it goes first */
	disable_irq(d->irq);
	napi_disable(&d->napi);
	writel(ALL_QUEUES, d->pd + PD_TX_STOP_CMD);
	readl(d->pd + PD_TX_STOP_CMD);
	writel(ALL_QUEUES, d->pd + PD_RX_STOP_CMD);
	readl(d->pd + PD_RX_STOP_CMD);
	writel(~0, d->pd + PD_TX_MASK_CMD);
	rx_mask(d, AO_RX_MASK_CMD, ~0);
	for (i = 0; i < 2; i++) {
		writel(~0, d->pd + PD_TX_ERR_MASK(i));
		writel(~0, d->pd + PD_RX_ERR_MASK(i));
	}
	/*
	 * The status stays on with this generation of modem, and Planet's
	 * driver doesn't wait for it either: md1_data_clear() resets the engine.
	 */
	dev_info(d->dev,
		 "data engine stopped: %lu received, %lu sent, %lu dropped, %lu errors\n",
		 d->received, d->sent, d->dropped, d->errors);
}

/*
 * With the modem off, so that nothing feeds the engine any more. Only after
 * the reset is it certain that no buffer is written to.
 */
void md1_data_clear(struct md1_data *d)
{
	if (!d)
		return;
	md1_data_reset(d);
	rings_clear(d);
}

/*
 * Before the system sleeps. The engine stays on: what arrives fills the ring
 * and wakes the system.
 */
void md1_data_suspend(struct md1_data *d)
{
	if (!d || !d->running)
		return;
	scoped_guard(spinlock_bh, &d->tx_lock)
		d->asleep = true;
	disable_irq(d->irq);
	napi_disable(&d->napi);
}

/* First thing after a sleep, still without interrupts. */
void md1_data_restore(struct md1_data *d)
{
	unsigned int i;

	if (!d || !d->asleep)
		return;
	if (readl(d->pd + PD_TX_START(TXQ)) || readl(d->pd + PD_TX_START_HI))
		return;		/* it had power all the time */
	/* go on with the first packet that is not sent yet */
	for (i = d->tx_tail; i != d->tx_head; i++)
		if (READ_ONCE(d->tx[i % TX_RING].flags) & DESC_HW)
			break;
	tx_place(d, d->tx_dma + i % TX_RING * sizeof(*d->tx));
	d->tx_started = false;
	errors_unmask(d);
	writel(BIT(0), d->pd + PD_RX_RESUME_CMD);
	readl(d->pd + PD_RX_RESUME_CMD);
	dev_dbg(d->dev, "data engine set up again\n");
}

void md1_data_resume(struct md1_data *d)
{
	if (!d || !d->asleep)
		return;
	napi_enable(&d->napi);
	enable_irq(d->irq);
	scoped_guard(spinlock_bh, &d->tx_lock)
		d->asleep = false;
	/* look at both rings, start what stands still and unmask */
	local_bh_disable();
	napi_schedule(&d->napi);
	local_bh_enable();
}

/* NULL without its registers in the device tree: a modem without data */
struct md1_data *md1_data_probe(struct platform_device *pdev,
				struct regmap *infra)
{
	struct device *dev = &pdev->dev;
	struct md1_data *d;
	int ret;

	if (!platform_get_resource(pdev, IORESOURCE_MEM, 2))
		return NULL;
	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return ERR_PTR(-ENOMEM);
	d->dev = dev;
	d->infra = infra;
	spin_lock_init(&d->tx_lock);
	d->ao = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(d->ao))
		return ERR_CAST(d->ao);
	d->pd = devm_platform_ioremap_resource(pdev, 3);
	if (IS_ERR(d->pd))
		return ERR_CAST(d->pd);
	d->irq = platform_get_irq(pdev, 3);
	if (d->irq < 0)
		return ERR_PTR(d->irq);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		return ERR_PTR(ret);
	d->rx = dmam_alloc_coherent(dev, RX_RING * sizeof(*d->rx), &d->rx_dma,
				    GFP_KERNEL);
	d->tx = dmam_alloc_coherent(dev, TX_RING * (sizeof(struct tx_desc) +
						    sizeof(struct tx_buf)),
				    &d->tx_dma, GFP_KERNEL);
	if (!d->rx || !d->tx)
		return ERR_PTR(-ENOMEM);
	/* off until the engine has its clock */
	ret = devm_request_irq(dev, d->irq, data_irq, IRQF_NO_AUTOEN,
			       "md1-data", d);
	if (ret)
		return ERR_PTR(ret);

	d->napi_dev = alloc_netdev_dummy(0);
	if (!d->napi_dev)
		return ERR_PTR(-ENOMEM);
	netif_napi_add(d->napi_dev, &d->napi, data_poll);
	ret = wwan_register_ops(dev, &data_wwan_ops, d, 0);
	if (ret) {
		netif_napi_del(&d->napi);
		free_netdev(d->napi_dev);
		return ERR_PTR(ret);
	}
	return d;
}

/* after md1_data_stop() */
void md1_data_remove(struct md1_data *d)
{
	if (!d)
		return;
	wwan_unregister_ops(d->dev);
	netif_napi_del(&d->napi);
	free_netdev(d->napi_dev);
}
