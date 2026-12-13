// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm WCN3988 Bluetooth over a serdev UART, with HCI In-Band Sleep.
 *
 * A single-chip driver for the WCN3988 as wired on the Fossil Gen 6
 * (hoki) watch: three supplies, an enable GPIO and a 4-wire UART. It
 * replaces hci_qca.c and btqca.c for this chip and talks to hci_core
 * directly (no hci_uart line discipline).
 *
 * The chip protocol (power pulses, the baud rate command, the version
 * request, the TLV rampatch and NVM download, the NVM tags edited, the
 * bdaddr and pre-shutdown commands, and the IBS byte values) follows
 * drivers/bluetooth/hci_qca.c and drivers/bluetooth/btqca.c:
 *
 *   Copyright (C) 2007 Texas Instruments, Inc.
 *   Copyright (c) 2010, 2012, 2015, 2018 The Linux Foundation.
 *   All rights reserved.
 *
 * hci_qca.c was based on hci_ll.c, written by Ohad Ben-Cohen, which was in
 * turn based on hci_h4.c by Maxim Krasnyansky and Marcel Holtmann.
 *
 * The file is split in four parts that only meet through small interfaces:
 *   1. transport: the H4 receiver with resync, and the transmitter with the
 *      IBS state machine (one writer, so sleep bytes never land inside a
 *      packet and data never overtakes a wake request);
 *   2. power: supplies, enable GPIO and the power pulses;
 *   3. chip bring-up: version, baud rate, rampatch, NVM, reset, address;
 *   4. hci glue: hci_dev callbacks, recovery, debugfs, probe.
 */

#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

/* IBS bytes, sent between H4 packets */
#define IBS_SLEEP_IND		0xfe
#define IBS_WAKE_IND		0xfd
#define IBS_WAKE_ACK		0xfc

#define IBS_WAKE_RETRANS_MS	100
#define IBS_WAKE_MAX_TRIES	20
#define IBS_TX_IDLE_MS		2000

/* Vendor commands and events */
#define EDL_PATCH_CMD		0xfc00
#define EDL_PATCH_VER_REQ	0x19
#define EDL_PATCH_TLV_REQ	0x1e
#define EDL_SET_BAUD_CMD	0xfc48
#define EDL_WRITE_BD_ADDR	0xfc14
#define QCA_PRE_SHUTDOWN_CMD	0xfc08
#define QCA_DISABLE_LOGGING	0xfc17
#define QCA_LOGGING_SUB_OP	0x14
#define QCA_CRASH_CMD		0xfc0c
#define EDL_CMD_REQ_RES_EVT	0x00
#define EDL_APP_VER_RES_EVT	0x02
#define EDL_TLV_DNLD_RES_EVT	0x04
#define EDL_SET_BAUD_RES_EVT	0x92
#define MAX_TLV_SEGMENT		243
#define MSFT_OPCODE		0xfd70

#define QCA_POWERON_PULSE	0xfc
#define QCA_POWEROFF_PULSE	0xc0

#define QCA_DEBUG_HANDLE	0x2edc	/* ACL: handle and flags, diag log */
#define QCA_DUMP_HANDLE		0x0108	/* vendor event: first two bytes (BE), crash dump */

#define INIT_SPEED		115200
#define PULSE_SPEED		2400
#define BAUD_INDEX_3200000	0x11
#define BAUD_INDEX_115200	0x00

#define CMD_TIMEOUT		msecs_to_jiffies(1000)
#define SETUP_RETRIES		3

/* NVM tags edited before download */
#define NVM_TAG_BD_ADDR		2
#define NVM_TAG_HCI		17
#define NVM_TAG_DEEP_SLEEP	27

/* Largest H4 payloads accepted (bytes after the header) */
#define RX_HIST_LEN		512
#define MAX_ACL_DLEN		1024
#define MAX_ISO_DLEN		1024

/*
 * Recovery is started after this many framing errors within one second: a
 * single slip costs a packet, a restart costs every link.
 */
#define FRAMING_ERR_BURST	5

enum ibs_tx { TX_ASLEEP, TX_WAKING, TX_AWAKE };

enum h4_state { RX_TYPE, RX_HDR, RX_DATA };

struct tlv_patch_hdr {
	__le32 total_size;
	__le32 data_length;
	u8 format_version;
	u8 signature;
	u8 download_mode;
	u8 reserved1;
	__le16 product_id;
	__le16 rom_build;
	__le16 patch_version;
	__le16 reserved2;
	__le32 entry;
} __packed;

struct tlv_nvm_tag {
	__le16 tag_id;
	__le16 tag_len;
	__le32 reserve1;
	__le32 reserve2;
	u8 data[];
} __packed;

struct qca_version {
	__le32 product_id;
	__le16 patch_ver;
	__le16 rom_ver;
	__le32 soc_id;
} __packed;

/* rampatch download modes (in the patch header) */
enum { DNLD_ACK_ALL, DNLD_SKIP_VSE, DNLD_SKIP_CC, DNLD_SKIP_VSE_CC };

struct wcn_stats {
	u64 rx_bytes, tx_bytes;
	u64 rx_frames[6];
	u64 framing_errors, resync_skipped;
	u64 dump_pkts, diag_pkts, baud_evts;
	u64 ibs_tx_wake, ibs_tx_wake_retrans, ibs_tx_sleep, ibs_tx_ack;
	u64 ibs_rx_wake, ibs_rx_sleep, ibs_rx_ack, ibs_rx_ack_unexpected;
	u64 recoveries;
	u64 last_recovery_ms;
};

struct wcn_bt {
	struct serdev_device *serdev;
	struct hci_dev *hdev;

	/* power */
	struct regulator_bulk_data vregs[4];
	struct gpio_desc *enable;
	u32 oper_speed;
	bool powered;

	/* transport: TX */
	struct workqueue_struct *wq;
	struct work_struct tx_work;
	struct sk_buff_head txq;
	struct sk_buff *tx_cur;		/* partly written; only tx_work touches it */
	spinlock_t ibs_lock;		/* the fields below, up to rx_awake */
	bool ibs;			/* IBS active (after setup) */
	enum ibs_tx tx_state;
	bool rx_awake;
	bool send_wake_ind, send_wake_ack, send_sleep_ind, want_sleep;
	unsigned int wake_tries;
	struct timer_list wake_timer;
	struct timer_list idle_timer;

	/* transport: RX, under rx_lock */
	struct mutex rx_lock;
	enum h4_state rx_state;
	u8 rx_type;
	u8 rx_hdr[4];
	unsigned int rx_hlen, rx_hgot;
	struct sk_buff *rx_skb;
	unsigned int rx_need;
	bool rx_resync;
	unsigned long err_window;
	unsigned int err_count;
	bool baud_evt_drop;		/* drop the baud rate change response */
	bool dump_seen;
	/*
	 * The last bytes received, and a copy of them taken at the first
	 * framing error of a burst (debugfs "lasterr"), to see what broke.
	 */
	u8 rx_hist[RX_HIST_LEN];
	unsigned int rx_hist_pos;
	u8 err_hist[RX_HIST_LEN];
	size_t err_chunk;		/* length of the chunk being parsed */
	u8 err_byte;
	bool err_valid;
	size_t rx_chunk;

	/* hci glue */
	struct work_struct recover_work;
	unsigned long flags;
	ktime_t recover_start;
	bdaddr_t nvm_bdaddr;
	struct wcn_stats st;
};

/* flags */
#define WCN_RECOVERING	0	/* hci_reset_dev requested, not yet open again */
#define WCN_SETUP	1	/* setup running: command timeouts are setup's own */
#define WCN_HW_ERROR	2	/* controller is dead: skip commands on shutdown */
#define WCN_RUNNING	3	/* set up and not shutting down: faults count */

static bool ibs_enable = true;
module_param_named(ibs, ibs_enable, bool, 0444);
MODULE_PARM_DESC(ibs, "Use HCI In-Band Sleep (stock NVM sleep tags; read at setup)");

static bool soc_log_off;
module_param(soc_log_off, bool, 0644);
MODULE_PARM_DESC(soc_log_off, "Ask the controller to stop its diagnostic log stream");

/* ---------------------------------------------------------------------- */
/* 1. Transport: TX and IBS                                               */
/* ---------------------------------------------------------------------- */

static void wcn_tx_kick(struct wcn_bt *wcn)
{
	queue_work(wcn->wq, &wcn->tx_work);
}

/* Write one byte outside any packet. Returns false if the port is full. */
static bool wcn_put_byte(struct wcn_bt *wcn, u8 b)
{
	return serdev_device_write_buf(wcn->serdev, &b, 1) == 1;
}

/*
 * The only writer. Order of what goes out:
 *   1. the rest of a packet already started (nothing is ever put inside one);
 *   2. IBS bytes: WAKE_ACK, WAKE_IND, SLEEP_IND;
 *   3. data, only when the controller has acknowledged our wake (or IBS off).
 * Under ibs_lock it decides; the serdev writes happen outside the lock.
 */
static void wcn_tx_work(struct work_struct *work)
{
	struct wcn_bt *wcn = container_of(work, struct wcn_bt, tx_work);
	unsigned long flags;
	bool sent_data = false;

	for (;;) {
		struct sk_buff *skb = wcn->tx_cur;
		u8 ctl = 0;

		if (skb) {
			int n = serdev_device_write_buf(wcn->serdev, skb->data,
							skb->len);

			if (n < 0) {
				bt_dev_err(wcn->hdev, "UART write failed (%d)", n);
				break;
			}
			skb_pull(skb, n);
			wcn->st.tx_bytes += n;
			wcn->hdev->stat.byte_tx += n;
			if (skb->len)
				break;		/* port full: write_wakeup comes back */
			switch (hci_skb_pkt_type(skb)) {
			case HCI_COMMAND_PKT:
				wcn->hdev->stat.cmd_tx++;
				break;
			case HCI_ACLDATA_PKT:
				wcn->hdev->stat.acl_tx++;
				break;
			case HCI_SCODATA_PKT:
				wcn->hdev->stat.sco_tx++;
				break;
			}
			kfree_skb(skb);
			wcn->tx_cur = NULL;
			sent_data = true;
			continue;
		}

		spin_lock_irqsave(&wcn->ibs_lock, flags);
		if (wcn->send_wake_ack) {
			ctl = IBS_WAKE_ACK;
		} else if (wcn->send_wake_ind) {
			ctl = IBS_WAKE_IND;
		} else if (wcn->ibs && wcn->want_sleep) {
			wcn->want_sleep = false;
			if (wcn->tx_state == TX_AWAKE &&
			    skb_queue_empty(&wcn->txq)) {
				wcn->tx_state = TX_ASLEEP;
				wcn->send_sleep_ind = true;
			}
			if (wcn->send_sleep_ind)
				ctl = IBS_SLEEP_IND;
		} else if (wcn->send_sleep_ind) {
			ctl = IBS_SLEEP_IND;
		}

		if (!ctl && !skb_queue_empty(&wcn->txq)) {
			if (!wcn->ibs || wcn->tx_state == TX_AWAKE) {
				wcn->tx_cur = skb_dequeue(&wcn->txq);
			} else if (wcn->tx_state == TX_ASLEEP) {
				wcn->tx_state = TX_WAKING;
				wcn->wake_tries = 0;
				wcn->send_wake_ind = true;
				ctl = IBS_WAKE_IND;
				mod_timer(&wcn->wake_timer, jiffies +
					  msecs_to_jiffies(IBS_WAKE_RETRANS_MS));
			}
			/* TX_WAKING: data waits for WAKE_ACK */
		}
		spin_unlock_irqrestore(&wcn->ibs_lock, flags);

		if (wcn->tx_cur)
			continue;
		if (!ctl)
			break;
		if (!wcn_put_byte(wcn, ctl))
			break;

		spin_lock_irqsave(&wcn->ibs_lock, flags);
		switch (ctl) {
		case IBS_WAKE_ACK:
			wcn->send_wake_ack = false;
			wcn->st.ibs_tx_ack++;
			break;
		case IBS_WAKE_IND:
			wcn->send_wake_ind = false;
			wcn->st.ibs_tx_wake++;
			break;
		case IBS_SLEEP_IND:
			wcn->send_sleep_ind = false;
			wcn->st.ibs_tx_sleep++;
			break;
		}
		spin_unlock_irqrestore(&wcn->ibs_lock, flags);
	}

	if (sent_data && READ_ONCE(wcn->ibs))
		mod_timer(&wcn->idle_timer,
			  jiffies + msecs_to_jiffies(IBS_TX_IDLE_MS));
}

static void wcn_recover(struct wcn_bt *wcn, const char *why);

static void wcn_wake_timeout(struct timer_list *t)
{
	struct wcn_bt *wcn = timer_container_of(wcn, t, wake_timer);
	unsigned long flags;
	bool give_up = false;

	spin_lock_irqsave(&wcn->ibs_lock, flags);
	if (wcn->tx_state == TX_WAKING) {
		if (++wcn->wake_tries >= IBS_WAKE_MAX_TRIES) {
			give_up = true;
		} else {
			wcn->send_wake_ind = true;
			wcn->st.ibs_tx_wake_retrans++;
			mod_timer(&wcn->wake_timer, jiffies +
				  msecs_to_jiffies(IBS_WAKE_RETRANS_MS));
		}
	}
	spin_unlock_irqrestore(&wcn->ibs_lock, flags);

	if (give_up)
		wcn_recover(wcn, "no WAKE_ACK");
	else
		wcn_tx_kick(wcn);
}

static void wcn_idle_timeout(struct timer_list *t)
{
	struct wcn_bt *wcn = timer_container_of(wcn, t, idle_timer);
	unsigned long flags;

	spin_lock_irqsave(&wcn->ibs_lock, flags);
	wcn->want_sleep = true;
	spin_unlock_irqrestore(&wcn->ibs_lock, flags);
	wcn_tx_kick(wcn);
}

/* An IBS byte from the controller (only seen between packets). */
static void wcn_rx_ibs(struct wcn_bt *wcn, u8 b)
{
	unsigned long flags;
	bool kick = false;

	spin_lock_irqsave(&wcn->ibs_lock, flags);
	switch (b) {
	case IBS_WAKE_IND:
		wcn->st.ibs_rx_wake++;
		wcn->rx_awake = true;
		wcn->send_wake_ack = true;
		kick = true;
		break;
	case IBS_SLEEP_IND:
		wcn->st.ibs_rx_sleep++;
		wcn->rx_awake = false;
		break;
	case IBS_WAKE_ACK:
		if (wcn->tx_state == TX_WAKING) {
			wcn->st.ibs_rx_ack++;
			wcn->tx_state = TX_AWAKE;
			wcn->send_wake_ind = false;
			kick = true;
		} else {
			wcn->st.ibs_rx_ack_unexpected++;
		}
		break;
	}
	spin_unlock_irqrestore(&wcn->ibs_lock, flags);

	if (b == IBS_WAKE_ACK && kick)
		timer_delete(&wcn->wake_timer);
	if (kick)
		wcn_tx_kick(wcn);
}

/* Start or stop IBS. Off: TX goes out as soon as it is queued. */
static void wcn_ibs_set(struct wcn_bt *wcn, bool on)
{
	unsigned long flags;

	spin_lock_irqsave(&wcn->ibs_lock, flags);
	wcn->ibs = on;
	/*
	 * With IBS on, TX starts asleep, as hci_qca does: the first packet
	 * after setup goes out behind a WAKE_IND and its WAKE_ACK.
	 */
	wcn->tx_state = on ? TX_ASLEEP : TX_AWAKE;
	wcn->rx_awake = true;
	wcn->send_wake_ind = false;
	wcn->send_wake_ack = false;
	wcn->send_sleep_ind = false;
	wcn->want_sleep = false;
	spin_unlock_irqrestore(&wcn->ibs_lock, flags);

	if (!on) {
		timer_delete_sync(&wcn->wake_timer);
		timer_delete_sync(&wcn->idle_timer);
	}
}

static void wcn_tx_flush(struct wcn_bt *wcn)
{
	cancel_work_sync(&wcn->tx_work);
	skb_queue_purge(&wcn->txq);
	kfree_skb(wcn->tx_cur);
	wcn->tx_cur = NULL;
}

/* Queue a packet (type byte already in front) and wait until it is on the wire. */
static int wcn_send_raw_sync(struct wcn_bt *wcn, const u8 *buf, size_t len)
{
	struct sk_buff *skb = bt_skb_alloc(len, GFP_KERNEL);

	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, buf, len);
	skb_queue_tail(&wcn->txq, skb);
	wcn_tx_kick(wcn);
	flush_work(&wcn->tx_work);
	if (wcn->tx_cur || !skb_queue_empty(&wcn->txq))
		return -EIO;
	serdev_device_wait_until_sent(wcn->serdev, msecs_to_jiffies(100));
	return 0;
}

/* ---------------------------------------------------------------------- */
/* 1. Transport: H4 receiver with resync                                  */
/* ---------------------------------------------------------------------- */

static void wcn_framing_error(struct wcn_bt *wcn, const char *what, u8 b)
{
	bool first = !wcn->rx_resync;

	wcn->st.framing_errors++;
	wcn->rx_resync = true;
	/* The power pulses and a chip that powers up or down send noise. */
	if (!test_bit(WCN_RUNNING, &wcn->flags))
		return;
	wcn->hdev->stat.err_rx++;
	if (first) {
		bt_dev_err_ratelimited(wcn->hdev, "framing lost (%s 0x%02x), resyncing",
				       what, b);
		/* oldest first: the chunk being parsed ends the copy */
		memcpy(wcn->err_hist, wcn->rx_hist + wcn->rx_hist_pos,
		       RX_HIST_LEN - wcn->rx_hist_pos);
		memcpy(wcn->err_hist + RX_HIST_LEN - wcn->rx_hist_pos,
		       wcn->rx_hist, wcn->rx_hist_pos);
		wcn->err_chunk = wcn->rx_chunk;
		wcn->err_byte = b;
		wcn->err_valid = true;
	}

	if (time_after(jiffies, wcn->err_window + HZ)) {
		wcn->err_window = jiffies;
		wcn->err_count = 0;
	}
	if (++wcn->err_count == FRAMING_ERR_BURST)
		wcn_recover(wcn, "framing errors");
}

static bool wcn_conn_exists(struct wcn_bt *wcn, u16 handle)
{
	return hci_conn_hash_lookup_handle(wcn->hdev, handle);
}

static unsigned int wcn_hdr_len(u8 type)
{
	switch (type) {
	case HCI_ACLDATA_PKT:	return HCI_ACL_HDR_SIZE;
	case HCI_SCODATA_PKT:	return HCI_SCO_HDR_SIZE;
	case HCI_EVENT_PKT:	return HCI_EVENT_HDR_SIZE;
	case HCI_ISODATA_PKT:	return HCI_ISO_HDR_SIZE;
	}
	return 0;
}

/*
 * Payload length from a complete header, or -1 if the header is not
 * plausible. While resyncing the checks are stricter, so a payload byte
 * that happens to look like a packet type is less likely to be taken for one.
 */
static int wcn_hdr_dlen(struct wcn_bt *wcn)
{
	u8 *h = wcn->rx_hdr;
	u16 handle;
	int dlen;

	switch (wcn->rx_type) {
	case HCI_ACLDATA_PKT:
		handle = get_unaligned_le16(h);
		dlen = get_unaligned_le16(h + 2);
		/*
		 * From a controller: packet boundary "first, flushable" (2)
		 * or "continuing" (1), no broadcast flags.
		 */
		if (dlen > MAX_ACL_DLEN || (hci_flags(handle) != ACL_START &&
					    hci_flags(handle) != ACL_CONT))
			return -1;
		handle = hci_handle(handle);
		if (handle > 0x0eff)
			return -1;
		if (wcn->rx_resync && (!dlen || !wcn_conn_exists(wcn, handle)))
			return -1;
		return dlen;
	case HCI_SCODATA_PKT:
		/* never used here: only trusted while in step */
		if (wcn->rx_resync)
			return -1;
		return h[2];
	case HCI_EVENT_PKT:
		if (wcn->rx_resync) {
			switch (h[0]) {
			case HCI_EV_CMD_COMPLETE:
				return h[1] >= 3 ? h[1] : -1;
			case HCI_EV_CMD_STATUS:
				return h[1] == 4 ? h[1] : -1;
			case HCI_EV_NUM_COMP_PKTS:
			case HCI_EV_LE_META:
			case HCI_EV_DISCONN_COMPLETE:
			case HCI_EV_HARDWARE_ERROR:
			case HCI_EV_ENCRYPT_CHANGE:
			case HCI_EV_VENDOR:
				return h[1] ? h[1] : -1;
			default:
				return -1;
			}
		}
		return h[1];
	case HCI_ISODATA_PKT:
		if (wcn->rx_resync)
			return -1;
		dlen = get_unaligned_le16(h + 2) & 0x3fff;
		return dlen > MAX_ISO_DLEN ? -1 : dlen;
	}
	return -1;
}

static bool wcn_rx_filter_baud_evt(struct wcn_bt *wcn, struct sk_buff *skb)
{
	struct hci_event_hdr *eh = (void *)skb->data;

	if (!wcn->baud_evt_drop || skb->len < sizeof(*eh))
		return false;
	if (eh->evt == HCI_EV_VENDOR && skb->len >= 3 &&
	    skb->data[2] == EDL_SET_BAUD_RES_EVT)
		goto drop;
	if (eh->evt == HCI_EV_CMD_COMPLETE && skb->len >= 5 &&
	    get_unaligned_le16(skb->data + 3) == EDL_SET_BAUD_CMD)
		goto drop;
	return false;
drop:
	wcn->st.baud_evts++;
	return true;
}

static void wcn_rx_deliver(struct wcn_bt *wcn, struct sk_buff *skb)
{
	u8 type = hci_skb_pkt_type(skb);

	wcn->st.rx_frames[type < 6 ? type : 0]++;
	wcn->rx_resync = false;
	switch (type) {
	case HCI_EVENT_PKT:
		wcn->hdev->stat.evt_rx++;
		break;
	case HCI_ACLDATA_PKT:
		wcn->hdev->stat.acl_rx++;
		break;
	case HCI_SCODATA_PKT:
		wcn->hdev->stat.sco_rx++;
		break;
	}

	if (type == HCI_ACLDATA_PKT &&
	    get_unaligned_le16(skb->data) == QCA_DEBUG_HANDLE) {
		wcn->st.diag_pkts++;
		hci_recv_diag(wcn->hdev, skb);
		return;
	}
	if (type == HCI_EVENT_PKT && skb->len >= 4 &&
	    skb->data[0] == HCI_EV_VENDOR &&
	    get_unaligned_be16(skb->data + 2) == QCA_DUMP_HANDLE) {
		/* The controller crashed and dumps its memory: not
		 * collected; restart it instead.
		 */
		wcn->st.dump_pkts++;
		kfree_skb(skb);
		if (!wcn->dump_seen) {
			wcn->dump_seen = true;
			wcn_recover(wcn, "controller crash dump");
		}
		return;
	}
	if (type == HCI_EVENT_PKT && wcn_rx_filter_baud_evt(wcn, skb)) {
		kfree_skb(skb);
		return;
	}
	hci_recv_frame(wcn->hdev, skb);
}

static void wcn_rx_reset(struct wcn_bt *wcn)
{
	guard(mutex)(&wcn->rx_lock);
	kfree_skb(wcn->rx_skb);
	wcn->rx_skb = NULL;
	wcn->rx_state = RX_TYPE;
	wcn->rx_resync = false;
	wcn->err_count = 0;
	wcn->dump_seen = false;
}

static void wcn_rx_bytes(struct wcn_bt *wcn, const u8 *data, size_t count)
{
	size_t i = 0;

	while (i < count) {
		u8 b = data[i];
		size_t n;
		int dlen;

		switch (wcn->rx_state) {
		case RX_TYPE:
			i++;
			if (b == IBS_WAKE_IND || b == IBS_SLEEP_IND ||
			    b == IBS_WAKE_ACK) {
				if (!wcn->rx_resync)
					wcn_rx_ibs(wcn, b);
				else
					wcn->st.resync_skipped++;
				break;
			}
			wcn->rx_hlen = wcn_hdr_len(b);
			if (!wcn->rx_hlen) {
				if (wcn->rx_resync)
					wcn->st.resync_skipped++;
				else
					wcn_framing_error(wcn, "type", b);
				break;
			}
			wcn->rx_type = b;
			wcn->rx_hgot = 0;
			wcn->rx_state = RX_HDR;
			break;

		case RX_HDR:
			n = min_t(size_t, wcn->rx_hlen - wcn->rx_hgot, count - i);
			memcpy(wcn->rx_hdr + wcn->rx_hgot, data + i, n);
			wcn->rx_hgot += n;
			i += n;
			if (wcn->rx_hgot < wcn->rx_hlen)
				break;
			dlen = wcn_hdr_dlen(wcn);
			if (dlen < 0) {
				u8 hdr[4];

				/*
				 * Not a packet: drop the type byte and scan
				 * its header bytes again (at most three
				 * levels deep: each level drops a byte).
				 */
				if (!wcn->rx_resync)
					wcn_framing_error(wcn, "header",
							  wcn->rx_type);
				wcn->st.resync_skipped++;
				wcn->rx_state = RX_TYPE;
				memcpy(hdr, wcn->rx_hdr, wcn->rx_hlen);
				wcn_rx_bytes(wcn, hdr, wcn->rx_hlen);
				break;
			}
			wcn->rx_skb = bt_skb_alloc(wcn->rx_hlen + dlen, GFP_ATOMIC);
			if (!wcn->rx_skb) {
				wcn->rx_state = RX_TYPE;
				wcn_framing_error(wcn, "no memory", 0);
				break;
			}
			hci_skb_pkt_type(wcn->rx_skb) = wcn->rx_type;
			skb_put_data(wcn->rx_skb, wcn->rx_hdr, wcn->rx_hlen);
			wcn->rx_need = dlen;
			wcn->rx_state = RX_DATA;
			if (dlen)
				break;
			fallthrough;

		case RX_DATA:
			n = min_t(size_t, wcn->rx_need, count - i);
			skb_put_data(wcn->rx_skb, data + i, n);
			wcn->rx_need -= n;
			i += n;
			if (wcn->rx_need)
				break;
			wcn_rx_deliver(wcn, wcn->rx_skb);
			wcn->rx_skb = NULL;
			wcn->rx_state = RX_TYPE;
			break;
		}
	}
}

static void wcn_rx_hist(struct wcn_bt *wcn, const u8 *data, size_t count)
{
	size_t n;

	if (count > RX_HIST_LEN) {
		data += count - RX_HIST_LEN;
		count = RX_HIST_LEN;
	}
	n = min_t(size_t, count, RX_HIST_LEN - wcn->rx_hist_pos);
	memcpy(wcn->rx_hist + wcn->rx_hist_pos, data, n);
	memcpy(wcn->rx_hist, data + n, count - n);
	wcn->rx_hist_pos = (wcn->rx_hist_pos + count) % RX_HIST_LEN;
}

static size_t wcn_receive_buf(struct serdev_device *serdev, const u8 *data,
			      size_t count)
{
	struct wcn_bt *wcn = serdev_device_get_drvdata(serdev);

	mutex_lock(&wcn->rx_lock);
	wcn_rx_hist(wcn, data, count);
	wcn->rx_chunk = count;
	wcn->st.rx_bytes += count;
	wcn->hdev->stat.byte_rx += count;
	wcn_rx_bytes(wcn, data, count);
	mutex_unlock(&wcn->rx_lock);
	return count;
}

static void wcn_write_wakeup(struct serdev_device *serdev)
{
	struct wcn_bt *wcn = serdev_device_get_drvdata(serdev);

	serdev_device_write_wakeup(serdev);
	wcn_tx_kick(wcn);
}

static const struct serdev_device_ops wcn_serdev_ops = {
	.receive_buf = wcn_receive_buf,
	.write_wakeup = wcn_write_wakeup,
};

/* ---------------------------------------------------------------------- */
/* 2. Power                                                               */
/* ---------------------------------------------------------------------- */

/* flow on: RTS/CTS active. Off: RTS deasserted, TX ignores CTS. */
static void wcn_flow(struct wcn_bt *wcn, bool on)
{
	serdev_device_set_flow_control(wcn->serdev, on);
	serdev_device_set_rts(wcn->serdev, on);
}

/*
 * A power pulse is one byte at a set baud rate, decoded by a circuit on the
 * chip's RX pin; flow control must be off while it goes out.
 */
static int wcn_pulse(struct wcn_bt *wcn, u8 pulse)
{
	int ret;

	serdev_device_write_flush(wcn->serdev);
	wcn_flow(wcn, false);
	ret = serdev_device_write_buf(wcn->serdev, &pulse, 1);
	serdev_device_wait_until_sent(wcn->serdev, msecs_to_jiffies(100));
	wcn_flow(wcn, true);
	return ret == 1 ? 0 : -EIO;
}

static int wcn_power_on(struct wcn_bt *wcn)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(wcn->vregs), wcn->vregs);
	if (ret)
		return ret;
	wcn->powered = true;

	/* An off pulse first, so a chip left on starts again from boot. */
	serdev_device_set_baudrate(wcn->serdev, PULSE_SPEED);
	wcn_pulse(wcn, QCA_POWEROFF_PULSE);
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(wcn->enable, 0);
	msleep(50);
	gpiod_set_value_cansleep(wcn->enable, 1);
	msleep(50);

	serdev_device_set_baudrate(wcn->serdev, INIT_SPEED);
	ret = wcn_pulse(wcn, QCA_POWERON_PULSE);
	if (ret)
		return ret;
	msleep(100);

	/* Reopen the port so RTS/CTS start in step with the booted chip. */
	serdev_device_close(wcn->serdev);
	ret = serdev_device_open(wcn->serdev);
	if (ret)
		return ret;
	serdev_device_set_baudrate(wcn->serdev, INIT_SPEED);
	wcn_flow(wcn, true);
	wcn_rx_reset(wcn);
	return 0;
}

/* Safe to call in any state, also when the chip no longer answers. */
static void wcn_power_off(struct wcn_bt *wcn)
{
	if (!wcn->powered)
		return;
	serdev_device_set_baudrate(wcn->serdev, PULSE_SPEED);
	wcn_pulse(wcn, QCA_POWEROFF_PULSE);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(wcn->enable, 0);
	regulator_bulk_disable(ARRAY_SIZE(wcn->vregs), wcn->vregs);
	wcn->powered = false;
}

/* ---------------------------------------------------------------------- */
/* 3. Chip bring-up                                                       */
/* ---------------------------------------------------------------------- */

/* A vendor command answered by a vendor event: cresp 0, rtype as given. */
static struct sk_buff *wcn_edl_cmd(struct hci_dev *hdev, u16 opcode, u32 plen,
				   const void *param, u8 rtype, unsigned int rlen)
{
	struct sk_buff *skb;

	skb = __hci_cmd_sync_ev(hdev, opcode, plen, param, HCI_EV_VENDOR,
				CMD_TIMEOUT);
	if (IS_ERR(skb))
		return skb;
	if (skb->len < 2 || skb->len < rlen || skb->data[0] != EDL_CMD_REQ_RES_EVT ||
	    skb->data[1] != rtype) {
		bt_dev_err(hdev, "vendor event for 0x%04x: len %u, 0x%02x 0x%02x",
			   opcode, skb->len, skb->len > 0 ? skb->data[0] : 0,
			   skb->len > 1 ? skb->data[1] : 0);
		kfree_skb(skb);
		return ERR_PTR(-EIO);
	}
	return skb;
}

static int wcn_read_version(struct wcn_bt *wcn, struct qca_version *ver)
{
	struct hci_dev *hdev = wcn->hdev;
	u8 cmd = EDL_PATCH_VER_REQ;
	struct sk_buff *skb;

	skb = wcn_edl_cmd(hdev, EDL_PATCH_CMD, 1, &cmd, EDL_APP_VER_RES_EVT,
			  2 + sizeof(*ver));
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	memcpy(ver, skb->data + 2, sizeof(*ver));
	kfree_skb(skb);

	if (!ver->soc_id || !ver->rom_ver)
		return -EILSEQ;
	bt_dev_info(hdev, "WCN3988 product 0x%08x soc 0x%08x rom 0x%04x patch 0x%04x",
		    le32_to_cpu(ver->product_id), le32_to_cpu(ver->soc_id),
		    le16_to_cpu(ver->rom_ver), le16_to_cpu(ver->patch_ver));
	return 0;
}

/*
 * Switch both ends to the operating speed. The command goes out at the
 * initial speed with RTS held off, so the controller's answer (at the new
 * speed) waits until the host has switched too; the answer is dropped.
 */
static int wcn_set_speed(struct wcn_bt *wcn)
{
	u8 cmd[] = { HCI_COMMAND_PKT, 0x48, 0xfc, 0x01, BAUD_INDEX_3200000 };
	int ret;

	if (wcn->oper_speed != 3200000)
		return 0;

	wcn->baud_evt_drop = true;
	wcn_flow(wcn, false);
	ret = wcn_send_raw_sync(wcn, cmd, sizeof(cmd));
	usleep_range(1000, 10000);
	serdev_device_set_baudrate(wcn->serdev, wcn->oper_speed);
	wcn_flow(wcn, true);
	if (ret)
		return ret;
	/* the answer arrives within a few ms; drop it if it comes later */
	msleep(20);
	return 0;
}

static int wcn_tlv_segment(struct wcn_bt *wcn, const u8 *data, int len,
			   bool ack)
{
	struct hci_dev *hdev = wcn->hdev;
	u8 cmd[MAX_TLV_SEGMENT + 2];
	struct sk_buff *skb;
	int ret = 0;

	cmd[0] = EDL_PATCH_TLV_REQ;
	cmd[1] = len;
	memcpy(cmd + 2, data, len);

	if (!ack)
		return __hci_cmd_send(hdev, EDL_PATCH_CMD, len + 2, cmd);

	skb = wcn_edl_cmd(hdev, EDL_PATCH_CMD, len + 2, cmd,
			  EDL_TLV_DNLD_RES_EVT, 3);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	if (skb->data[2]) {
		bt_dev_err(hdev, "TLV segment refused (0x%02x)", skb->data[2]);
		ret = -EIO;
	}
	kfree_skb(skb);
	return ret;
}

/* The command complete the controller doesn't send after a skipped-ack download. */
static int wcn_inject_cc(struct hci_dev *hdev)
{
	struct hci_ev_cmd_complete *ev;
	struct hci_event_hdr *hdr;
	struct sk_buff *skb;

	skb = bt_skb_alloc(sizeof(*hdr) + sizeof(*ev) + 1, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	hdr = skb_put(skb, sizeof(*hdr));
	hdr->evt = HCI_EV_CMD_COMPLETE;
	hdr->plen = sizeof(*ev) + 1;
	ev = skb_put(skb, sizeof(*ev));
	ev->ncmd = 1;
	ev->opcode = cpu_to_le16(EDL_PATCH_CMD);
	skb_put_u8(skb, 0);
	hci_skb_pkt_type(skb) = HCI_EVENT_PKT;
	return hci_recv_frame(hdev, skb);
}

/* Check the NVM and set the tags that carry our transport settings. */
static int wcn_nvm_edit(struct wcn_bt *wcn, u8 *buf, size_t size)
{
	u32 type_len, len, idx = 0;
	u8 *p = buf;

	if (size < 4)
		return -EINVAL;
	type_len = get_unaligned_le32(p);
	if ((type_len & 0xff) == 4) {		/* an enclosing header */
		if (size < 8)
			return -EINVAL;
		p += 4;
		size -= 4;
		type_len = get_unaligned_le32(p);
	}
	if ((type_len & 0xff) != 2)
		return 0;
	len = type_len >> 8;
	p += 4;
	if (len > size - 4)
		return -EINVAL;

	while (idx + sizeof(struct tlv_nvm_tag) <= len) {
		struct tlv_nvm_tag *tag = (void *)(p + idx);
		u16 id = le16_to_cpu(tag->tag_id);
		u16 tlen = le16_to_cpu(tag->tag_len);

		if (idx + sizeof(*tag) + tlen > len)
			return -EINVAL;

		switch (id) {
		case NVM_TAG_BD_ADDR:
			if (tlen == sizeof(bdaddr_t))
				memcpy(&wcn->nvm_bdaddr, tag->data, tlen);
			break;
		case NVM_TAG_HCI:
			if (tlen < 3)
				return -EINVAL;
			/* bit 7: software in-band sleep; byte 2: UART speed */
			if (ibs_enable)
				tag->data[0] |= 0x80;
			else
				tag->data[0] &= ~0x80;
			tag->data[2] = wcn->oper_speed == 3200000 ?
				       BAUD_INDEX_3200000 : BAUD_INDEX_115200;
			break;
		case NVM_TAG_DEEP_SLEEP:
			if (tlen < 1)
				return -EINVAL;
			if (ibs_enable)
				tag->data[0] |= 0x01;
			break;
		}
		idx += sizeof(*tag) + tlen;
	}
	return 0;
}

static int wcn_download(struct wcn_bt *wcn, const char *name, bool patch)
{
	struct hci_dev *hdev = wcn->hdev;
	const struct firmware *fw;
	int mode = DNLD_ACK_ALL, ret;
	size_t off = 0, size;
	u8 *buf;

	ret = request_firmware(&fw, name, &hdev->dev);
	if (ret) {
		bt_dev_err(hdev, "no %s (%d)", name, ret);
		return ret;
	}
	size = fw->size;
	buf = vmalloc(size);
	if (!buf) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memcpy(buf, fw->data, size);
	release_firmware(fw);

	if (patch) {
		if (size < 4 + sizeof(struct tlv_patch_hdr) ||
		    (get_unaligned_le32(buf) & 0xff) != 1) {
			ret = -EINVAL;
			goto out;
		}
		mode = ((struct tlv_patch_hdr *)(buf + 4))->download_mode;
	} else {
		ret = wcn_nvm_edit(wcn, buf, size);
		if (ret)
			goto out;
	}

	bt_dev_info(hdev, "downloading %s (%zu bytes, mode %d)", name, size, mode);
	while (off < size) {
		int seg = min_t(size_t, MAX_TLV_SEGMENT, size - off);
		bool last = off + seg == size || seg < MAX_TLV_SEGMENT;
		bool ack = last || !(mode == DNLD_SKIP_VSE_CC || mode == DNLD_SKIP_VSE);

		ret = wcn_tlv_segment(wcn, buf + off, seg, ack);
		if (ret) {
			bt_dev_err(hdev, "%s: segment at %zu failed (%d)", name,
				   off, ret);
			goto out;
		}
		off += seg;
	}
	if (mode == DNLD_SKIP_VSE_CC || mode == DNLD_SKIP_VSE)
		ret = wcn_inject_cc(hdev);
out:
	vfree(buf);
	return ret;
}

static int wcn_check_bdaddr(struct wcn_bt *wcn)
{
	struct hci_dev *hdev = wcn->hdev;
	struct hci_rp_read_bd_addr *rp;
	struct sk_buff *skb;

	if (bacmp(&hdev->public_addr, BDADDR_ANY))
		return 0;
	skb = __hci_cmd_sync(hdev, HCI_OP_READ_BD_ADDR, 0, NULL, CMD_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	if (skb->len != sizeof(*rp)) {
		kfree_skb(skb);
		return -EIO;
	}
	rp = (void *)skb->data;
	/* Still the NVM's placeholder: userspace must set the address. */
	if (!bacmp(&rp->bdaddr, &wcn->nvm_bdaddr))
		hci_set_quirk(hdev, HCI_QUIRK_USE_BDADDR_PROPERTY);
	kfree_skb(skb);
	return 0;
}

static int wcn_chip_setup(struct wcn_bt *wcn)
{
	struct hci_dev *hdev = wcn->hdev;
	struct qca_version ver;
	struct sk_buff *skb;
	char name[32];
	u32 soc_ver;
	u8 rom;
	int ret;

	ret = wcn_power_on(wcn);
	if (ret)
		return ret;

	ret = wcn_read_version(wcn, &ver);
	if (ret)
		return ret;

	ret = wcn_set_speed(wcn);
	if (ret)
		return ret;

	soc_ver = (le32_to_cpu(ver.soc_id) << 16) | le16_to_cpu(ver.rom_ver);
	rom = ((soc_ver & 0x00000f00) >> 5) | (soc_ver & 0x0000000f);

	snprintf(name, sizeof(name), "qca/apbtfw%02x.tlv", rom);
	ret = wcn_download(wcn, name, true);
	if (ret)
		return ret;
	usleep_range(10000, 12000);
	snprintf(name, sizeof(name), "qca/apnv%02x.bin", rom);
	ret = wcn_download(wcn, name, false);
	if (ret)
		return ret;

	if (soc_log_off) {
		u8 cmd[2] = { QCA_LOGGING_SUB_OP, 0x00 };

		skb = __hci_cmd_sync_ev(hdev, QCA_DISABLE_LOGGING, sizeof(cmd),
					cmd, HCI_EV_CMD_COMPLETE, CMD_TIMEOUT);
		if (IS_ERR(skb))
			bt_dev_warn(hdev, "SoC log off refused (%ld)", PTR_ERR(skb));
		else
			kfree_skb(skb);
	}

	hci_set_msft_opcode(hdev, MSFT_OPCODE);
	hci_set_aosp_capable(hdev);

	skb = __hci_cmd_sync(hdev, HCI_OP_RESET, 0, NULL, CMD_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	kfree_skb(skb);

	return wcn_check_bdaddr(wcn);
}

/* ---------------------------------------------------------------------- */
/* 4. hci glue                                                            */
/* ---------------------------------------------------------------------- */

/*
 * Restart the controller through hci_core: a hardware error event makes the
 * core close the device (our shutdown/close power it off) and open it again
 * (setup powers it on and downloads the firmware). Idempotent until the
 * next successful setup.
 */
static void wcn_recover(struct wcn_bt *wcn, const char *why)
{
	if (!test_bit(WCN_RUNNING, &wcn->flags) ||
	    test_and_set_bit(WCN_RECOVERING, &wcn->flags))
		return;
	bt_dev_err(wcn->hdev, "restarting the controller: %s", why);
	set_bit(WCN_HW_ERROR, &wcn->flags);
	wcn->recover_start = ktime_get();
	wcn->st.recoveries++;
	queue_work(wcn->wq, &wcn->recover_work);
}

static void wcn_recover_work(struct work_struct *work)
{
	struct wcn_bt *wcn = container_of(work, struct wcn_bt, recover_work);

	/* Stop talking to the controller before the core closes it. */
	wcn_ibs_set(wcn, false);
	if (test_bit(WCN_SETUP, &wcn->flags) ||
	    !test_bit(HCI_UP, &wcn->hdev->flags)) {
		/* setup fails and retries by itself; nothing is up to reset */
		clear_bit(WCN_RECOVERING, &wcn->flags);
		return;
	}
	hci_reset_dev(wcn->hdev);
}

static int wcn_open(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);
	int ret;

	ret = serdev_device_open(wcn->serdev);
	if (ret)
		return ret;
	serdev_device_set_baudrate(wcn->serdev, INIT_SPEED);
	wcn_flow(wcn, true);
	wcn_rx_reset(wcn);
	return 0;
}

static int wcn_close(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);

	clear_bit(WCN_RUNNING, &wcn->flags);
	wcn_ibs_set(wcn, false);
	wcn_tx_flush(wcn);
	wcn_power_off(wcn);
	serdev_device_close(wcn->serdev);
	wcn_rx_reset(wcn);
	return 0;
}

static int wcn_flush(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);

	skb_queue_purge(&wcn->txq);
	return 0;
}

static int wcn_setup(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);
	ktime_t start = ktime_get();
	int ret, tries = 0;

	set_bit(WCN_SETUP, &wcn->flags);
	do {
		wcn_ibs_set(wcn, false);
		wcn_tx_flush(wcn);
		ret = wcn_chip_setup(wcn);
		wcn->baud_evt_drop = false;
		if (!ret)
			break;
		bt_dev_warn(hdev, "setup failed (%d), try %d", ret, tries + 1);
		wcn_power_off(wcn);
		serdev_device_close(wcn->serdev);
		if (serdev_device_open(wcn->serdev))
			break;
		serdev_device_set_baudrate(wcn->serdev, INIT_SPEED);
		wcn_flow(wcn, true);
	} while (++tries < SETUP_RETRIES);
	clear_bit(WCN_SETUP, &wcn->flags);

	if (ret)
		return ret;

	wcn_rx_reset(wcn);
	wcn_ibs_set(wcn, ibs_enable);
	clear_bit(WCN_HW_ERROR, &wcn->flags);
	set_bit(WCN_RUNNING, &wcn->flags);
	bt_dev_info(hdev, "setup complete in %lld ms", ktime_ms_delta(ktime_get(), start));
	if (test_and_clear_bit(WCN_RECOVERING, &wcn->flags)) {
		wcn->st.last_recovery_ms =
			ktime_ms_delta(ktime_get(), wcn->recover_start);
		bt_dev_info(hdev, "controller restarted in %llu ms",
			    wcn->st.last_recovery_ms);
	}
	return 0;
}

static int wcn_shutdown(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);
	struct sk_buff *skb;

	clear_bit(WCN_RUNNING, &wcn->flags);
	/* A dead controller gets no command: the power goes off anyway. */
	if (!test_bit(WCN_HW_ERROR, &wcn->flags)) {
		skb = __hci_cmd_sync_ev(hdev, QCA_PRE_SHUTDOWN_CMD, 0, NULL,
					HCI_EV_CMD_COMPLETE, CMD_TIMEOUT);
		if (IS_ERR(skb))
			bt_dev_warn(hdev, "pre-shutdown failed (%ld)", PTR_ERR(skb));
		else
			kfree_skb(skb);
		usleep_range(8000, 10000);
	}
	wcn_ibs_set(wcn, false);
	wcn_tx_flush(wcn);
	wcn_power_off(wcn);
	return 0;
}

static int wcn_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);

	memcpy(skb_push(skb, 1), &hci_skb_pkt_type(skb), 1);
	skb_queue_tail(&wcn->txq, skb);
	wcn_tx_kick(wcn);
	return 0;
}

static int wcn_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	bdaddr_t swapped;
	struct sk_buff *skb;

	baswap(&swapped, bdaddr);
	skb = __hci_cmd_sync_ev(hdev, EDL_WRITE_BD_ADDR, sizeof(swapped),
				&swapped, HCI_EV_VENDOR, CMD_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	kfree_skb(skb);
	return 0;
}

static void wcn_hw_error(struct hci_dev *hdev, u8 code)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);

	bt_dev_err(hdev, "hardware error 0x%02x", code);
	/* The core closes and reopens the device after this returns. */
	if (!test_and_set_bit(WCN_RECOVERING, &wcn->flags)) {
		wcn->recover_start = ktime_get();
		wcn->st.recoveries++;
	}
	set_bit(WCN_HW_ERROR, &wcn->flags);
	wcn_ibs_set(wcn, false);
}

/* A command timed out (hci_core's cmd_timer). */
static void wcn_cmd_timeout(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);

	if (test_bit(WCN_SETUP, &wcn->flags))
		return;
	wcn_recover(wcn, "command timeout");
}

static bool wcn_wakeup(struct hci_dev *hdev)
{
	struct wcn_bt *wcn = hci_get_drvdata(hdev);

	return device_may_wakeup(&wcn->serdev->ctrl->dev);
}

/* debugfs: hci0/wcn3988/{stats,inject} */
static int wcn_stats_show(struct seq_file *m, void *v)
{
	struct wcn_bt *wcn = m->private;
	struct wcn_stats *s = &wcn->st;

	seq_printf(m, "rx_bytes %llu\ntx_bytes %llu\n", s->rx_bytes, s->tx_bytes);
	seq_printf(m, "rx_acl %llu\nrx_sco %llu\nrx_evt %llu\nrx_iso %llu\n",
		   s->rx_frames[HCI_ACLDATA_PKT], s->rx_frames[HCI_SCODATA_PKT],
		   s->rx_frames[HCI_EVENT_PKT], s->rx_frames[HCI_ISODATA_PKT]);
	seq_printf(m, "framing_errors %llu\nresync_skipped %llu\n",
		   s->framing_errors, s->resync_skipped);
	seq_printf(m, "dump_pkts %llu\ndiag_pkts %llu\nbaud_evts %llu\n",
		   s->dump_pkts, s->diag_pkts, s->baud_evts);
	seq_printf(m, "ibs %d\ntx_state %d\nrx_awake %d\n", wcn->ibs,
		   wcn->tx_state, wcn->rx_awake);
	seq_printf(m, "ibs_tx_wake %llu\nibs_tx_wake_retrans %llu\nibs_tx_sleep %llu\nibs_tx_ack %llu\n",
		   s->ibs_tx_wake, s->ibs_tx_wake_retrans, s->ibs_tx_sleep,
		   s->ibs_tx_ack);
	seq_printf(m, "ibs_rx_wake %llu\nibs_rx_sleep %llu\nibs_rx_ack %llu\nibs_rx_ack_unexpected %llu\n",
		   s->ibs_rx_wake, s->ibs_rx_sleep, s->ibs_rx_ack,
		   s->ibs_rx_ack_unexpected);
	seq_printf(m, "recoveries %llu\nlast_recovery_ms %llu\nrecovering %d\n",
		   s->recoveries, s->last_recovery_ms,
		   test_bit(WCN_RECOVERING, &wcn->flags));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(wcn_stats);

/*
 * Test hooks:
 *   crash   - ask the controller to crash (vendor command 0xfc0c 0x26)
 *   garbage - feed 32 bytes of noise into the receiver
 *   recover - restart the controller
 */
static ssize_t wcn_inject_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct wcn_bt *wcn = file->private_data;
	char buf[16] = {};
	static const u8 noise[32] = {
		0x07, 0x99, 0x31, 0x00, 0x7f, 0xaa, 0x06, 0x11,
		0x42, 0x00, 0x09, 0x08, 0x55, 0x01, 0x77, 0x13,
		0x08, 0x66, 0x0a, 0x00, 0x99, 0x21, 0x07, 0x34,
		0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12,
	};

	if (copy_from_user(buf, ubuf, min(count, sizeof(buf) - 1)))
		return -EFAULT;

	if (sysfs_streq(buf, "crash")) {
		static const u8 param[] = { 0x26 };
		int ret = __hci_cmd_send(wcn->hdev, QCA_CRASH_CMD, 1, param);

		if (ret)
			return ret;
	} else if (sysfs_streq(buf, "garbage")) {
		mutex_lock(&wcn->rx_lock);
		wcn_rx_bytes(wcn, noise, sizeof(noise));
		mutex_unlock(&wcn->rx_lock);
	} else if (sysfs_streq(buf, "recover")) {
		wcn_recover(wcn, "requested");
	} else {
		return -EINVAL;
	}
	return count;
}

static const struct file_operations wcn_inject_fops = {
	.open = simple_open,
	.write = wcn_inject_write,
};

/*
 * The bytes received up to the end of the chunk in which the last burst of
 * framing errors started; the bad byte is inside the last "chunk" bytes.
 */
static int wcn_lasterr_show(struct seq_file *m, void *v)
{
	struct wcn_bt *wcn = m->private;

	guard(mutex)(&wcn->rx_lock);
	if (!wcn->err_valid)
		return 0;
	seq_printf(m, "byte 0x%02x chunk %zu\n", wcn->err_byte, wcn->err_chunk);
	seq_hex_dump(m, "", DUMP_PREFIX_OFFSET, 32, 1, wcn->err_hist,
		     RX_HIST_LEN, false);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(wcn_lasterr);

static void wcn_debugfs(struct wcn_bt *wcn)
{
	struct dentry *d;

	if (!wcn->hdev->debugfs)
		return;
	d = debugfs_create_dir("wcn3988", wcn->hdev->debugfs);
	debugfs_create_file("stats", 0400, d, wcn, &wcn_stats_fops);
	debugfs_create_file("inject", 0200, d, wcn, &wcn_inject_fops);
	debugfs_create_file("lasterr", 0400, d, wcn, &wcn_lasterr_fops);
}

static int wcn_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct hci_dev *hdev;
	struct wcn_bt *wcn;
	int ret;

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;
	wcn->serdev = serdev;

	wcn->vregs[0].supply = "vddio";
	wcn->vregs[1].supply = "vddxo";
	wcn->vregs[2].supply = "vddrf";
	wcn->vregs[3].supply = "vddch0";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(wcn->vregs), wcn->vregs);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");
	/* the loads hci_qca asks for (uA) */
	regulator_set_load(wcn->vregs[0].consumer, 15000);
	regulator_set_load(wcn->vregs[1].consumer, 80000);
	regulator_set_load(wcn->vregs[2].consumer, 300000);
	regulator_set_load(wcn->vregs[3].consumer, 450000);

	wcn->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(wcn->enable))
		return dev_err_probe(dev, PTR_ERR(wcn->enable), "enable gpio\n");

	device_property_read_u32(dev, "max-speed", &wcn->oper_speed);

	spin_lock_init(&wcn->ibs_lock);
	mutex_init(&wcn->rx_lock);
	skb_queue_head_init(&wcn->txq);
	INIT_WORK(&wcn->tx_work, wcn_tx_work);
	INIT_WORK(&wcn->recover_work, wcn_recover_work);
	timer_setup(&wcn->wake_timer, wcn_wake_timeout, 0);
	timer_setup(&wcn->idle_timer, wcn_idle_timeout, 0);
	wcn->wq = alloc_ordered_workqueue("wcn3988", WQ_HIGHPRI);
	if (!wcn->wq)
		return -ENOMEM;

	serdev_device_set_drvdata(serdev, wcn);
	serdev_device_set_client_ops(serdev, &wcn_serdev_ops);

	hdev = hci_alloc_dev();
	if (!hdev) {
		ret = -ENOMEM;
		goto err_wq;
	}
	wcn->hdev = hdev;
	hci_set_drvdata(hdev, wcn);
	hdev->bus = HCI_UART;
	hdev->manufacturer = 29;	/* Qualcomm */
	SET_HCIDEV_DEV(hdev, dev);
	hdev->open = wcn_open;
	hdev->close = wcn_close;
	hdev->flush = wcn_flush;
	hdev->setup = wcn_setup;
	hdev->shutdown = wcn_shutdown;
	hdev->send = wcn_send;
	hdev->set_bdaddr = wcn_set_bdaddr;
	hdev->hw_error = wcn_hw_error;
	hdev->reset = wcn_cmd_timeout;
	hdev->wakeup = wcn_wakeup;

	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	hci_set_quirk(hdev, HCI_QUIRK_SIMULTANEOUS_DISCOVERY);
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LE_STATES);

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		dev_err(dev, "hci_register_dev: %d\n", ret);
		goto err_hdev;
	}
	wcn_debugfs(wcn);
	return 0;

err_hdev:
	hci_free_dev(hdev);
err_wq:
	destroy_workqueue(wcn->wq);
	return ret;
}

static void wcn_remove(struct serdev_device *serdev)
{
	struct wcn_bt *wcn = serdev_device_get_drvdata(serdev);

	hci_unregister_dev(wcn->hdev);
	cancel_work_sync(&wcn->recover_work);
	timer_delete_sync(&wcn->wake_timer);
	timer_delete_sync(&wcn->idle_timer);
	wcn_tx_flush(wcn);
	destroy_workqueue(wcn->wq);
	hci_free_dev(wcn->hdev);
}

static const struct of_device_id wcn_of_match[] = {
	{ .compatible = "fossil,hoki-wcn3988-bt" },
	{ }
};
MODULE_DEVICE_TABLE(of, wcn_of_match);

static struct serdev_device_driver wcn_driver = {
	.probe = wcn_probe,
	.remove = wcn_remove,
	.driver = {
		.name = "btwcn3988",
		.of_match_table = wcn_of_match,
	},
};
module_serdev_device_driver(wcn_driver);

MODULE_DESCRIPTION("Qualcomm WCN3988 Bluetooth UART driver");
MODULE_LICENSE("GPL");
