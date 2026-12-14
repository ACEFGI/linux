// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm UART-DM v1.4 (BLSP) driver for high-speed serdev links, such as
 * a Bluetooth controller at 3.2 Mbaud with RTS/CTS flow control.
 *
 * Receive and transmit run on BAM DMA. The receiver fills a ring of
 * buffers; each UART receive transfer ends when its buffer is full or the
 * line goes idle (the stale event), and the BAM then writes back how many
 * bytes the buffer holds, which bam_dma reports as the residue. No byte
 * count is derived from the UART's own transfer counters. Transmit hands
 * the linear part of the transmit FIFO to the BAM as one transfer.
 *
 * Without DMA channels (or with use_dma=0) the port runs in programmed I/O:
 * the receiver in single-character mode (one character per RX FIFO word,
 * read while the status register says the FIFO has data), the transmitter
 * packed. At 3.2 Mbaud that receiver has left characters in the FIFO with
 * no interrupt pending, so PIO refuses rates above pio_max_baud (default
 * 115200) instead of passing on a stream with holes.
 *
 * Characters received with a break or a framing or parity error are kept
 * out of the RX FIFO by the hardware and only counted. Automatic RFR (our
 * RTS) stops the peer before the RX FIFO overflows.
 *
 * The clocks are runtime PM's. By default the serial core's power state
 * holds the port up from open to close. A port given a wake interrupt on
 * its RX line ("wakeup") instead sleeps between bursts, as the downstream
 * msm_serial_hs did: when idle it masks its interrupts, stops DMA, turns
 * its clocks off, moves its pins to the "sleep" state and arms the wake
 * interrupt. The byte that wakes it is lost; "qcom,rx-wakeup-char" names
 * one to insert in its place (0xfd, the WAKE_IND of Qualcomm's HCI in-band
 * sleep). It stays awake while it has data to transmit and while anyone
 * holds a runtime PM reference on it, which is how a client keeps it
 * awake while its peer may send without a wake byte in front. It ignores
 * its children, so an open serdev controller does not keep it awake.
 *
 * Register programming, baud selection and the transmit path are derived
 * from msm_serial.c:
 *   Copyright (C) 2007 Google, Inc.
 *   Author: Robert Love <rlove@google.com>
 *   Copyright (c) 2011, Code Aurora Forum. All rights reserved.
 * The UART-DM v1.4 register fields for BAM mode, single-character mode and
 * for keeping break and error characters out of the RX FIFO, and the sleep
 * model (clock votes from the client, RX wake interrupt, character
 * injection), are from the downstream msm_serial_hs driver of the Qualcomm
 * msm-4.9 kernel:
 *   Copyright (c) 2008 Google Inc.
 *   Copyright (c) 2007-2009, 2012-2018, The Linux Foundation.
 *   All rights reserved.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/idr.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/scatterlist.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/serial_core.h>
#include <linux/slab.h>
#include <linux/tty.h>
#include <linux/tty_flip.h>

#define HS_MR1				0x0000
#define HS_MR1_AUTO_RFR_LEVEL0		0x3f
#define HS_MR1_AUTO_RFR_LEVEL1		0xffffff00
#define HS_MR1_RX_RDY_CTL		BIT(7)
#define HS_MR1_CTS_CTL			BIT(6)

#define HS_MR2				0x0004
#define HS_MR2_BITS_PER_CHAR_5		(0x0 << 4)
#define HS_MR2_BITS_PER_CHAR_6		(0x1 << 4)
#define HS_MR2_BITS_PER_CHAR_7		(0x2 << 4)
#define HS_MR2_BITS_PER_CHAR_8		(0x3 << 4)
#define HS_MR2_STOP_BIT_LEN_ONE		(0x1 << 2)
#define HS_MR2_STOP_BIT_LEN_TWO		(0x3 << 2)
#define HS_MR2_PARITY_MODE_ODD		0x1
#define HS_MR2_PARITY_MODE_EVEN		0x2
#define HS_MR2_PARITY_MODE_SPACE	0x3
/* No 0x00 character in the RX FIFO for a break */
#define HS_MR2_RX_BREAK_ZERO_CHAR_OFF	BIT(8)
/* No character with a parity or framing error in the RX FIFO */
#define HS_MR2_RX_ERROR_CHAR_OFF	BIT(9)

#define HS_SR				0x0008
#define HS_SR_RX_BREAK			BIT(6)
#define HS_SR_PAR_FRAME_ERR		BIT(5)
#define HS_SR_OVERRUN			BIT(4)
#define HS_SR_TX_EMPTY			BIT(3)
#define HS_SR_TX_READY			BIT(2)
#define HS_SR_RX_READY			BIT(0)

#define HS_CSR				0x0008

#define HS_CR				0x0010
#define HS_CR_CMD_RESET_RX		(1 << 4)
#define HS_CR_CMD_RESET_TX		(2 << 4)
#define HS_CR_CMD_RESET_ERR		(3 << 4)
#define HS_CR_CMD_RESET_BREAK_INT	(4 << 4)
#define HS_CR_CMD_START_BREAK		(5 << 4)
#define HS_CR_CMD_STOP_BREAK		(6 << 4)
#define HS_CR_CMD_RESET_CTS		(7 << 4)
#define HS_CR_CMD_RESET_STALE_INT	(8 << 4)
#define HS_CR_CMD_SET_RFR		(13 << 4)
#define HS_CR_CMD_RESET_RFR		(14 << 4)
#define HS_CR_CMD_PROTECTION_EN		(16 << 4)
#define HS_CR_CMD_STALE_EVENT_ENABLE	(80 << 4)
#define HS_CR_CMD_RESET_TX_READY	(3 << 8)
#define HS_CR_CMD_RESET_RXBREAK_START	((1 << 11) | (2 << 4))
#define HS_CR_TX_ENABLE			BIT(2)
#define HS_CR_RX_ENABLE			BIT(0)

#define HS_IMR				0x0014
#define HS_IMR_TXLEV			BIT(0)
#define HS_IMR_RXSTALE			BIT(3)
#define HS_IMR_RXLEV			BIT(4)
#define HS_IMR_RXBREAK_START		BIT(10)

#define HS_IPR				0x0018
#define HS_IPR_STALE_LSB		0x1f
#define HS_IPR_STALE_TIMEOUT_MSB	0xffffff80

#define HS_TFWR				0x001c
#define HS_RFWR				0x0020
#define HS_MISR				0x0010
#define HS_ISR				0x0014
#define HS_ISR_TX_READY			BIT(7)

#define UARTDM_DMRX			0x0034
#define UARTDM_DMEN			0x003c
#define UARTDM_DMEN_TX_BAM_ENABLE	BIT(2)
#define UARTDM_DMEN_RX_BAM_ENABLE	BIT(3)
#define UARTDM_DMEN_RX_SC_ENABLE	BIT(5)
#define UARTDM_NCF_TX			0x0040
#define UARTDM_TXFS			0x004c
#define UARTDM_RXFS			0x0050
#define UARTDM_RXFS_BUF_SHIFT		7
#define UARTDM_RXFS_BUF_MASK		0x7
#define UARTDM_RXFS_FIFO_MASK		0x7f
#define UARTDM_TF			0x0070
#define UARTDM_RF			0x0070
#define UARTDM_BCR			0x00c8
#define UARTDM_BCR_TX_BREAK_DISABLE	BIT(0)
#define UARTDM_BCR_STALE_IRQ_EMPTY	BIT(1)
#define UARTDM_BCR_RX_DMRX_LOW_EN	BIT(2)
#define UARTDM_BCR_RX_STAL_IRQ_DMRX_EQL	BIT(4)
#define UARTDM_BCR_RX_DMRX_1BYTE_RES_EN	BIT(5)
#define UARTDM_RX_TRANS_CTRL		0x00cc
#define UARTDM_RX_STALE_AUTO_RE_EN	BIT(0)
#define UARTDM_RX_TRANS_AUTO_RE_ACTIVATE BIT(1)
#define UARTDM_RX_DMRX_CYCLIC_EN	BIT(2)

/* General commands (CR bits 11:4) */
#define HS_CR_CMD_START_RX_BAM_IFC	0x850
#define HS_CR_CMD_START_TX_BAM_IFC	0x860

/* Largest DMRX value; it is written again after every stale event */
#define HS_DMRX_MAX			0xffffff
#define HS_FIFO_WORDS			64
#define HS_RX_BATCH			64
#define HSUART_NR			4
/* Idle time before a port that sleeps between bursts suspends */
#define HS_AUTOSUSPEND_MS		100
/* Interrupts in a row that move no data before the port is masked */
#define HS_STORM_IRQS			10000

/*
 * DMA receive: a ring of buffers, each the size of one UART receive
 * transfer (DMRX). The receiver ends a transfer when DMRX bytes have come
 * in or the line went stale; either way the BAM closes the buffer's
 * descriptor and writes back how many bytes it holds.
 */
#define HS_RX_DESCS			8
#define HS_RX_DESC_SIZE			512
#define HS_DMA_BURST			16

/* Size buckets for received DMA buffers: 1, 2-3, 4-15, 16-63, 64-255, 256-511, 512 */
#define HS_RX_HIST			7

/*
 * In PIO the stale event alone does not flush short replies: characters
 * that arrive around a stale event, after the handler re-arms it, stay
 * in the FIFO with no stale or watermark interrupt pending (seen at
 * 3.2 Mbaud: 13 characters of a firmware download ack left behind, and
 * the download timed out). With the watermark at 0 any character raises
 * an interrupt, and the handler drains the whole FIFO, so interrupts
 * still batch under load.
 */
static unsigned int rx_watermark;
module_param(rx_watermark, uint, 0644);
MODULE_PARM_DESC(rx_watermark,
	"RX FIFO words above which the watermark interrupt fires in PIO, read at each line setup (default 0: any character)");

static bool use_dma = IS_ENABLED(CONFIG_SERIAL_QCOM_HSUART_DMA);
module_param(use_dma, bool, 0644);
MODULE_PARM_DESC(use_dma,
	"Use BAM DMA when the port has DMA channels, read at each open (default: CONFIG_SERIAL_QCOM_HSUART_DMA; no = single-character PIO)");

/*
 * Single-character PIO has left received characters in the RX FIFO with no
 * interrupt pending at 3.2 Mbaud, even with the watermark at 0. Faster rates
 * are clamped to this one, so a client that needs them fails visibly.
 */
static unsigned int pio_max_baud = 115200;
module_param(pio_max_baud, uint, 0644);
MODULE_PARM_DESC(pio_max_baud,
	"Highest rate allowed in PIO, read at each line setup (default 115200; faster PIO is known to lose characters)");

static unsigned int rfr_margin = 12;
module_param(rfr_margin, uint, 0644);
MODULE_PARM_DESC(rfr_margin,
	"Free RX FIFO words left when automatic RFR stops the peer (default 12)");

struct hsuart_stats {
	u64	irqs;
	u64	irq_rxlev;
	u64	irq_stale;
	u64	irq_tx;
	u64	irq_empty;	/* an RX interrupt that found the FIFO empty */
	u64	rx_bytes;
	u64	isr_ns;		/* time spent in the interrupt handler */
	u32	rx_max_batch;	/* most characters read in one interrupt */
	/* DMA */
	u64	rx_dma_bufs;	/* receive buffers completed */
	u64	rx_dma_hist[HS_RX_HIST];
	u64	rx_dma_err;	/* receive buffers that completed with an error */
	u64	rx_dma_requeue_fail;
	u64	tx_dma_bufs;
	u64	tx_bytes;
	u64	cb_ns;		/* time spent in the DMA completion callbacks */
	u64	storms;
	u64	pipe_ready;	/* BAM interface started after its pipe was seen enabled */
	u64	pipe_not_ready;	/* BAM interface left off: pipe not enabled */
	u64	rpm_suspends;
	u64	rpm_resumes;
	u64	rpm_busy;	/* suspends refused: data in flight */
	u64	wakes;		/* wake interrupts taken */
};

struct hsuart {
	struct uart_port	port;
	struct clk		*core_clk;
	struct clk		*iface_clk;
	unsigned int		imr;
	unsigned int		dmrx_left;	/* characters until DMRX runs out */

	/* Line settings from set_termios */
	u32			csr;
	u32			ipr;
	u32			mr2;
	bool			crtscts;
	bool			rts;

	/* DMA: channels for the port's lifetime, used while dma is set */
	struct dma_chan		*rx_chan;
	struct dma_chan		*tx_chan;
	bool			dma;		/* this open runs on DMA */
	bool			rx_dma_on;	/* receive buffers queued, completions wanted */
	u8			*rx_buf;
	dma_addr_t		rx_phys;
	struct hsuart_rx_slot {
		struct hsuart	*hs;
		unsigned int	idx;
	} rx_slot[HS_RX_DESCS];
	struct scatterlist	tx_sg;
	unsigned int		tx_dma_count;	/* bytes in the running TX transfer, 0 if none */
	bool			tx_bam_on;	/* the UART's TX BAM interface is started */
	bool			pipe_logged;
	unsigned int		idle_irqs;	/* interrupts in a row without data */
	dma_cookie_t		rx_cookie[HS_RX_DESCS];
	u32			bcr_reset;	/* BCR as found, for PIO */
	bool			bcr_saved;
	void __iomem		*bam_base;	/* pipe checks and debugfs */
	u32			bam_pipe[2];	/* TX, RX */

	/* Runtime PM; under the port lock where atomic paths read them */
	bool			suspended;	/* clocks off: registers unreachable */
	bool			open;		/* from startup to shutdown */
	bool			configured;	/* line settings saved by set_termios */
	bool			pm_held;	/* reference for the serial core's power state */
	bool			idle_sleep;	/* sleeps between bursts (has a wake IRQ) */
	bool			tx_pm_ref;	/* idle_sleep: reference for queued TX */

	int			wake_irq;
	struct mutex		wake_lock;	/* wake_armed and the wake IRQ's enable state */
	bool			wake_armed;
	bool			wake_irq_wake;	/* enable_irq_wake() for system sleep */
	bool			wake_pending;	/* woken during system sleep */
	bool			inject_rx;
	u8			rx_wakeup_char;

	struct hsuart_stats	st;
	struct dentry		*debugfs;
};

static DEFINE_IDA(hsuart_ida);
static struct uart_driver hsuart_driver;
static struct dentry *hsuart_debugfs_root;

static inline struct hsuart *to_hsuart(struct uart_port *port)
{
	return container_of(port, struct hsuart, port);
}

static inline void hs_write(struct uart_port *port, u32 val, unsigned int off)
{
	writel_relaxed(val, port->membase + off);
}

static inline u32 hs_read(struct uart_port *port, unsigned int off)
{
	return readl_relaxed(port->membase + off);
}

/* ---- receive ---- */

/* Start a receive transfer and its stale event; only ever after a stale event or a reset */
static void hsuart_arm_rx(struct hsuart *hs)
{
	struct uart_port *port = &hs->port;

	hs_write(port, HS_CR_CMD_RESET_STALE_INT, HS_CR);
	hs_write(port, HS_DMRX_MAX, UARTDM_DMRX);
	hs_write(port, HS_CR_CMD_STALE_EVENT_ENABLE, HS_CR);
	hs->dmrx_left = HS_DMRX_MAX;
}

static void hsuart_rx_errors(struct uart_port *port)
{
	u32 sr = hs_read(port, HS_SR);

	if (!(sr & (HS_SR_OVERRUN | HS_SR_PAR_FRAME_ERR)))
		return;

	/*
	 * Counted only: a serdev client takes no flags, so a flagged
	 * character would reach it as data.
	 */
	if (sr & HS_SR_OVERRUN)
		port->icount.overrun++;
	if (sr & HS_SR_PAR_FRAME_ERR)
		port->icount.frame++;
	hs_write(port, HS_CR_CMD_RESET_ERR, HS_CR);
}

/*
 * Read the RX FIFO until it is empty, at most @budget characters. Every
 * word is one character. Returns the number read.
 */
static unsigned int hsuart_drain_rx(struct hsuart *hs, unsigned int budget)
{
	struct uart_port *port = &hs->port;
	struct tty_port *tport = &port->state->port;
	unsigned int total = 0;
	u8 buf[HS_RX_BATCH];

	while (total < budget) {
		unsigned int n = 0;

		while (n < sizeof(buf) && total + n < budget &&
		       (hs_read(port, HS_SR) & HS_SR_RX_READY)) {
			buf[n++] = hs_read(port, UARTDM_RF);
		}
		if (!n)
			break;
		tty_insert_flip_string(tport, buf, n);
		total += n;
		if (n < sizeof(buf))
			break;
	}

	if (total) {
		port->icount.rx += total;
		hs->st.rx_bytes += total;
		hs->st.rx_max_batch = max_t(u32, hs->st.rx_max_batch, total);
		hs->dmrx_left -= min(hs->dmrx_left, total);
		pm_runtime_mark_last_busy(port->dev);
		tty_flip_buffer_push(tport);
	}
	return total;
}

static void hsuart_handle_rx(struct hsuart *hs, unsigned int misr)
	__must_hold(&hs->port.lock)
{
	struct uart_port *port = &hs->port;
	unsigned int n = 0;

	hsuart_rx_errors(port);

	if (misr & HS_IMR_RXSTALE) {
		/*
		 * The stale event ended the transfer. Start the next one
		 * before reading, so that a character arriving while we read
		 * is covered by the new stale event; everything already in
		 * the FIFO is read below.
		 */
		hs->st.irq_stale++;
		hsuart_arm_rx(hs);
	} else {
		hs->st.irq_rxlev++;
	}

	n = hsuart_drain_rx(hs, 4 * HS_FIFO_WORDS);
	if (!n)
		hs->st.irq_empty++;

	/*
	 * DMRX counts down per character; restart it long before it runs
	 * out (a stale event normally restarts it first). The count is not
	 * used for anything else, so a restart mid-burst loses nothing.
	 */
	if (hs->dmrx_left < HS_DMRX_MAX / 2)
		hsuart_arm_rx(hs);
}

/* ---- transmit ---- */

static void hsuart_wait_for_xmitr(struct uart_port *port)
{
	unsigned int timeout = 500000;

	while (!(hs_read(port, HS_SR) & HS_SR_TX_EMPTY)) {
		if (hs_read(port, HS_ISR) & HS_ISR_TX_READY)
			break;
		udelay(1);
		if (!timeout--)
			break;
	}
	hs_write(port, HS_CR_CMD_RESET_TX_READY, HS_CR);
}

static void hsuart_reset_dm_count(struct uart_port *port, int count)
{
	hsuart_wait_for_xmitr(port);
	hs_write(port, count, UARTDM_NCF_TX);
	hs_read(port, UARTDM_NCF_TX);
}

/* idle_sleep: drop the transmit reference once nothing is left to send */
static void hsuart_tx_pm_idle(struct hsuart *hs)
	__must_hold(&hs->port.lock)
{
	if (!hs->tx_pm_ref || hs->tx_dma_count ||
	    !kfifo_is_empty(&hs->port.state->port.xmit_fifo))
		return;

	/* The last bytes may still be shifting out: suspend checks TX_EMPTY */
	hs->tx_pm_ref = false;
	pm_runtime_mark_last_busy(hs->port.dev);
	pm_runtime_put_autosuspend(hs->port.dev);
}

static void hsuart_stop_tx(struct uart_port *port)
{
	struct hsuart *hs = to_hsuart(port);

	/* A DMA transfer runs to its end; nothing new starts while stopped */
	if (hs->dma)
		return;

	hs->imr &= ~HS_IMR_TXLEV;
	if (!hs->suspended)
		hs_write(port, hs->imr, HS_IMR);
}

static void hsuart_handle_tx(struct uart_port *port)
{
	struct tty_port *tport = &port->state->port;
	unsigned int count, done = 0;

	if (port->x_char) {
		unsigned char buf[4] = { port->x_char };

		hsuart_reset_dm_count(port, 1);
		iowrite32_rep(port->membase + UARTDM_TF, buf, 1);
		port->icount.tx++;
		port->x_char = 0;
		return;
	}

	if (kfifo_is_empty(&tport->xmit_fifo) || uart_tx_stopped(port)) {
		hsuart_stop_tx(port);
		hsuart_tx_pm_idle(to_hsuart(port));
		return;
	}

	count = kfifo_out_linear(&tport->xmit_fifo, NULL, UART_XMIT_SIZE);
	count = min(count, port->fifosize);
	hsuart_reset_dm_count(port, count);

	while (done < count) {
		unsigned char buf[4] = { 0 };
		unsigned int n;

		if (!(hs_read(port, HS_SR) & HS_SR_TX_READY))
			break;

		n = min(count - done, (unsigned int)sizeof(buf));
		n = uart_fifo_out(port, buf, n);
		iowrite32_rep(port->membase + UARTDM_TF, buf, 1);
		done += n;
	}

	if (kfifo_is_empty(&tport->xmit_fifo)) {
		hsuart_stop_tx(port);
		hsuart_tx_pm_idle(to_hsuart(port));
	}

	if (kfifo_len(&tport->xmit_fifo) < WAKEUP_CHARS)
		uart_write_wakeup(port);
}

/* ---- DMA ---- */

static struct device *hsuart_dma_dev(struct dma_chan *chan)
{
	return dmaengine_get_dma_device(chan);
}

static void hsuart_rx_dma_done(void *arg, const struct dmaengine_result *res);
static void hsuart_write_rfr(struct hsuart *hs);
static bool hsuart_disarm_wake(struct hsuart *hs);

/* Queue receive buffer @idx; the caller issues pending transfers */
static int hsuart_rx_queue(struct hsuart *hs, unsigned int idx)
{
	struct dma_async_tx_descriptor *desc;

	desc = dmaengine_prep_slave_single(hs->rx_chan,
					   hs->rx_phys + idx * HS_RX_DESC_SIZE,
					   HS_RX_DESC_SIZE, DMA_DEV_TO_MEM, 0);
	if (!desc)
		return -EIO;

	desc->callback_result = hsuart_rx_dma_done;
	desc->callback_param = &hs->rx_slot[idx];
	hs->rx_cookie[idx] = dmaengine_submit(desc);
	return dma_submit_error(hs->rx_cookie[idx]);
}

static void hsuart_rx_dma_done(void *arg, const struct dmaengine_result *res)
{
	struct hsuart_rx_slot *slot = arg;
	struct hsuart *hs = slot->hs;
	struct uart_port *port = &hs->port;
	struct tty_port *tport = &port->state->port;
	struct device *dmadev = hsuart_dma_dev(hs->rx_chan);
	dma_addr_t phys = hs->rx_phys + slot->idx * HS_RX_DESC_SIZE;
	u8 *buf = hs->rx_buf + slot->idx * HS_RX_DESC_SIZE;
	u64 t0 = local_clock();
	unsigned int n, b;
	unsigned long flags;

	n = HS_RX_DESC_SIZE - min_t(u32, res->residue, HS_RX_DESC_SIZE);

	uart_port_lock_irqsave(port, &flags);
	if (!hs->rx_dma_on) {
		uart_port_unlock_irqrestore(port, flags);
		return;
	}

	hsuart_rx_errors(port);

	if (res->result != DMA_TRANS_NOERROR) {
		hs->st.rx_dma_err++;
		n = 0;
	}

	dma_sync_single_for_cpu(dmadev, phys, HS_RX_DESC_SIZE, DMA_FROM_DEVICE);
	if (n) {
		tty_insert_flip_string(tport, buf, n);
		port->icount.rx += n;
		hs->st.rx_bytes += n;
		pm_runtime_mark_last_busy(port->dev);
	}
	dma_sync_single_for_device(dmadev, phys, HS_RX_DESC_SIZE,
				   DMA_FROM_DEVICE);

	hs->st.rx_dma_bufs++;
	if (n >= HS_RX_DESC_SIZE)
		b = 6;
	else if (n >= 256)
		b = 5;
	else if (n >= 64)
		b = 4;
	else if (n >= 16)
		b = 3;
	else if (n >= 4)
		b = 2;
	else if (n >= 2)
		b = 1;
	else
		b = 0;
	hs->st.rx_dma_hist[b]++;

	/* Give the buffer back to the end of the ring */
	if (hsuart_rx_queue(hs, slot->idx))
		hs->st.rx_dma_requeue_fail++;
	else
		dma_async_issue_pending(hs->rx_chan);

	hs->st.cb_ns += local_clock() - t0;
	uart_port_unlock_irqrestore(port, flags);

	if (n)
		tty_flip_buffer_push(tport);
}

#define HS_BAM_P_CTRL(p)		(0x13000 + 0x1000 * (p))
#define HS_BAM_P_EN			BIT(1)

/*
 * bam_dma sets a pipe up when its first transfer is issued. The UART must
 * not feed or drain a pipe before that: a peripheral on a disabled pipe is
 * a fatal BAM error. Check the pipe's enable bit when its registers are
 * mapped; @i is 0 for TX, 1 for RX.
 */
static bool hsuart_pipe_ready(struct hsuart *hs, unsigned int i)
{
	u32 ctrl;

	if (!hs->bam_base)
		return true;

	ctrl = readl_relaxed(hs->bam_base + HS_BAM_P_CTRL(hs->bam_pipe[i]));
	if (!(ctrl & HS_BAM_P_EN)) {
		hs->st.pipe_not_ready++;
		dev_err_ratelimited(hs->port.dev,
				    "BAM %s pipe %u not enabled (P_CTRL %#x): its UART interface stays off\n",
				    i ? "RX" : "TX", hs->bam_pipe[i], ctrl);
		return false;
	}

	hs->st.pipe_ready++;
	if (!hs->pipe_logged) {
		hs->pipe_logged = true;
		dev_info(hs->port.dev,
			 "BAM %s pipe %u enabled (P_CTRL %#x) before the UART's BAM interface\n",
			 i ? "RX" : "TX", hs->bam_pipe[i], ctrl);
	}
	return true;
}

/*
 * Queue every receive buffer and issue them, which sets the RX pipe up,
 * then start the UART's receive side on it: transfers of HS_RX_DESC_SIZE
 * bytes that the UART restarts by itself, each ended early by a stale
 * event, each closing the BAM descriptor it fills.
 */
static void hsuart_rx_dma_begin(struct hsuart *hs)
	__must_hold(&hs->port.lock)
{
	struct uart_port *port = &hs->port;
	unsigned int i;

	for (i = 0; i < HS_RX_DESCS; i++) {
		if (hsuart_rx_queue(hs, i)) {
			hs->st.rx_dma_requeue_fail++;
			dev_err_ratelimited(port->dev, "RX buffer %u not queued\n", i);
		}
	}
	hs->rx_dma_on = true;
	dma_async_issue_pending(hs->rx_chan);

	if (!hsuart_pipe_ready(hs, 1))
		return;

	hs_write(port, HS_CR_CMD_RESET_STALE_INT, HS_CR);
	hs_write(port, HS_RX_DESC_SIZE, UARTDM_DMRX);
	hs_write(port, HS_CR_CMD_STALE_EVENT_ENABLE, HS_CR);
	hs_write(port, hs_read(port, UARTDM_DMEN) | UARTDM_DMEN_RX_BAM_ENABLE,
		 UARTDM_DMEN);
	hs_write(port, UARTDM_RX_STALE_AUTO_RE_EN |
		 UARTDM_RX_TRANS_AUTO_RE_ACTIVATE |
		 UARTDM_RX_DMRX_CYCLIC_EN, UARTDM_RX_TRANS_CTRL);
	hs_write(port, HS_CR_CMD_START_RX_BAM_IFC, HS_CR);
	hs_write(port, HS_CR_RX_ENABLE, HS_CR);
	hsuart_write_rfr(hs);
}

static void hsuart_tx_dma_done(void *arg, const struct dmaengine_result *res);

static void hsuart_tx_dma_start(struct hsuart *hs)
	__must_hold(&hs->port.lock)
{
	struct uart_port *port = &hs->port;
	struct tty_port *tport = &port->state->port;
	struct device *dmadev = hsuart_dma_dev(hs->tx_chan);
	struct dma_async_tx_descriptor *desc;
	unsigned int count;

	if (hs->tx_dma_count)
		return;

	/* No software flow control on this port */
	port->x_char = 0;

	if (uart_tx_stopped(port))
		return;

	count = kfifo_out_linear(&tport->xmit_fifo, NULL, UART_XMIT_SIZE);
	if (!count)
		return;

	sg_init_table(&hs->tx_sg, 1);
	/* The linear part of the FIFO: one entry of count bytes */
	if (kfifo_dma_out_prepare(&tport->xmit_fifo, &hs->tx_sg, 1, count) != 1 ||
	    !dma_map_sg(dmadev, &hs->tx_sg, 1, DMA_TO_DEVICE))
		goto fail;

	/* One transfer per chunk: the descriptor ends it (EOT) */
	desc = dmaengine_prep_slave_sg(hs->tx_chan, &hs->tx_sg, 1,
				       DMA_MEM_TO_DEV, DMA_PREP_INTERRUPT);
	if (!desc)
		goto unmap;

	desc->callback_result = hsuart_tx_dma_done;
	desc->callback_param = hs;
	if (dma_submit_error(dmaengine_submit(desc)))
		goto unmap;

	hs->tx_dma_count = count;
	dma_async_issue_pending(hs->tx_chan);

	/* The first transfer has set the TX pipe up: start the UART's side */
	if (!hs->tx_bam_on && hsuart_pipe_ready(hs, 0)) {
		hs_write(port, hs_read(port, UARTDM_DMEN) |
			 UARTDM_DMEN_TX_BAM_ENABLE, UARTDM_DMEN);
		hs_write(port, HS_CR_CMD_START_TX_BAM_IFC, HS_CR);
		hs->tx_bam_on = true;
	}
	return;

unmap:
	dma_unmap_sg(dmadev, &hs->tx_sg, 1, DMA_TO_DEVICE);
fail:
	dev_err_ratelimited(port->dev, "TX DMA not started\n");
}

static void hsuart_tx_dma_done(void *arg, const struct dmaengine_result *res)
{
	struct hsuart *hs = arg;
	struct uart_port *port = &hs->port;
	struct tty_port *tport = &port->state->port;
	u64 t0 = local_clock();
	unsigned long flags;
	unsigned int count;

	uart_port_lock_irqsave(port, &flags);
	count = hs->tx_dma_count;
	if (!count)
		goto out;

	dma_unmap_sg(hsuart_dma_dev(hs->tx_chan), &hs->tx_sg, 1, DMA_TO_DEVICE);
	hs->tx_dma_count = 0;
	uart_xmit_advance(port, count);
	hs->st.tx_dma_bufs++;
	hs->st.tx_bytes += count;

	if (kfifo_len(&tport->xmit_fifo) < WAKEUP_CHARS)
		uart_write_wakeup(port);

	hsuart_tx_dma_start(hs);
	hsuart_tx_pm_idle(hs);
	hs->st.cb_ns += local_clock() - t0;
out:
	uart_port_unlock_irqrestore(port, flags);
}

/*
 * Stop both directions: first the UART's BAM interfaces, so the UART no
 * longer feeds or drains the pipes, then the pipes. A transmit still in
 * flight after a short wait is dropped.
 */
static void hsuart_dma_stop(struct hsuart *hs)
{
	struct uart_port *port = &hs->port;
	unsigned long flags;
	unsigned int i, count;

	for (i = 0; i < 20 && READ_ONCE(hs->tx_dma_count); i++)
		usleep_range(1000, 2000);

	uart_port_lock_irqsave(port, &flags);
	hs->rx_dma_on = false;
	hs->tx_bam_on = false;
	if (!hs->suspended)
		hs_write(port, 0, UARTDM_DMEN);
	uart_port_unlock_irqrestore(port, flags);

	dmaengine_terminate_sync(hs->rx_chan);
	dmaengine_terminate_sync(hs->tx_chan);

	uart_port_lock_irqsave(port, &flags);
	count = hs->tx_dma_count;
	if (count) {
		dma_unmap_sg(hsuart_dma_dev(hs->tx_chan), &hs->tx_sg, 1,
			     DMA_TO_DEVICE);
		hs->tx_dma_count = 0;
		uart_xmit_advance(port, count);
	}
	uart_port_unlock_irqrestore(port, flags);

	if (count)
		dev_warn(port->dev, "dropped %u bytes of an unfinished transmit\n",
			 count);
}

static void hsuart_dma_release(struct hsuart *hs)
{
	if (hs->rx_buf) {
		dma_unmap_single(hsuart_dma_dev(hs->rx_chan), hs->rx_phys,
				 HS_RX_DESCS * HS_RX_DESC_SIZE, DMA_FROM_DEVICE);
		kfree(hs->rx_buf);
		hs->rx_buf = NULL;
	}
	if (hs->rx_chan)
		dma_release_channel(hs->rx_chan);
	if (hs->tx_chan)
		dma_release_channel(hs->tx_chan);
	hs->rx_chan = NULL;
	hs->tx_chan = NULL;
	hs->dma = false;
}

/* Channels and the receive ring for one open; false means PIO */
static bool hsuart_dma_request(struct hsuart *hs)
{
	struct uart_port *port = &hs->port;
	struct dma_slave_config conf = { };
	struct dma_chan *chan;
	unsigned int i;

	chan = dma_request_chan(port->dev, "tx");
	if (IS_ERR(chan))
		return false;
	hs->tx_chan = chan;

	chan = dma_request_chan(port->dev, "rx");
	if (IS_ERR(chan))
		goto fail;
	hs->rx_chan = chan;

	conf.direction = DMA_MEM_TO_DEV;
	conf.device_fc = true;
	conf.dst_addr = port->mapbase + UARTDM_TF;
	conf.dst_maxburst = HS_DMA_BURST;
	if (dmaengine_slave_config(hs->tx_chan, &conf))
		goto fail;

	memset(&conf, 0, sizeof(conf));
	conf.direction = DMA_DEV_TO_MEM;
	conf.device_fc = true;
	conf.src_addr = port->mapbase + UARTDM_RF;
	conf.src_maxburst = HS_DMA_BURST;
	if (dmaengine_slave_config(hs->rx_chan, &conf))
		goto fail;

	hs->rx_buf = kmalloc(HS_RX_DESCS * HS_RX_DESC_SIZE, GFP_KERNEL);
	if (!hs->rx_buf)
		goto fail;
	hs->rx_phys = dma_map_single(hsuart_dma_dev(hs->rx_chan), hs->rx_buf,
				     HS_RX_DESCS * HS_RX_DESC_SIZE,
				     DMA_FROM_DEVICE);
	if (dma_mapping_error(hsuart_dma_dev(hs->rx_chan), hs->rx_phys)) {
		kfree(hs->rx_buf);
		hs->rx_buf = NULL;
		goto fail;
	}

	for (i = 0; i < HS_RX_DESCS; i++) {
		hs->rx_slot[i].hs = hs;
		hs->rx_slot[i].idx = i;
	}
	hs->dma = true;
	return true;

fail:
	hsuart_dma_release(hs);
	dev_warn(port->dev, "DMA unavailable, using PIO\n");
	return false;
}

/* ---- interrupt ---- */

static irqreturn_t hsuart_irq(int irq, void *dev_id)
{
	struct uart_port *port = dev_id;
	struct hsuart *hs = to_hsuart(port);
	u64 t0 = local_clock();
	unsigned int misr;
	u32 moved;

	uart_port_lock(port);
	if (hs->suspended) {
		uart_port_unlock(port);
		return IRQ_NONE;
	}

	misr = hs_read(port, HS_MISR);
	hs_write(port, 0, HS_IMR);

	hs->st.irqs++;
	moved = port->icount.rx + port->icount.tx;

	if (misr & HS_IMR_RXBREAK_START) {
		port->icount.brk++;
		hs_write(port, HS_CR_CMD_RESET_RXBREAK_START, HS_CR);
	}

	if (misr & (HS_IMR_RXLEV | HS_IMR_RXSTALE))
		hsuart_handle_rx(hs, misr);

	if (misr & HS_IMR_TXLEV) {
		hs->st.irq_tx++;
		hsuart_handle_tx(port);
	}

	/*
	 * Storm guard: interrupts that move no data, back to back, mean a
	 * status the handler does not clear. Mask the port and say so
	 * instead of spinning in the handler.
	 */
	if (port->icount.rx + port->icount.tx != moved) {
		hs->idle_irqs = 0;
	} else if (++hs->idle_irqs >= HS_STORM_IRQS) {
		dev_err(port->dev,
			"interrupt storm: %u interrupts without data, MISR %#x SR %#x ISR %#x IMR %#x; port masked\n",
			hs->idle_irqs, misr, hs_read(port, HS_SR),
			hs_read(port, HS_ISR), hs->imr);
		hs->st.storms++;
		hs->idle_irqs = 0;
		hs->imr = 0;
	}

	hs_write(port, hs->imr, HS_IMR);
	hs->st.isr_ns += local_clock() - t0;
	uart_port_unlock(port);

	return IRQ_HANDLED;
}

/* ---- uart_ops ---- */

static unsigned int hsuart_tx_empty(struct uart_port *port)
{
	struct hsuart *hs = to_hsuart(port);

	if (hs->tx_dma_count)
		return 0;
	if (hs->suspended)
		return TIOCSER_TEMT;
	return (hs_read(port, HS_SR) & HS_SR_TX_EMPTY) ? TIOCSER_TEMT : 0;
}

static void hsuart_start_tx(struct uart_port *port)
{
	struct hsuart *hs = to_hsuart(port);

	/* Keep a sleeping port awake until the FIFO is sent; wake it if needed */
	if (hs->idle_sleep && !hs->tx_pm_ref) {
		hs->tx_pm_ref = true;
		pm_runtime_get(port->dev);
	}

	/* Runtime resume starts the transmitter */
	if (hs->suspended)
		return;

	if (hs->dma) {
		hsuart_tx_dma_start(hs);
		hsuart_tx_pm_idle(hs);
		return;
	}

	hs->imr |= HS_IMR_TXLEV;
	hs_write(port, hs->imr, HS_IMR);
}

static void hsuart_stop_rx(struct uart_port *port)
{
	struct hsuart *hs = to_hsuart(port);

	hs->imr &= ~(HS_IMR_RXLEV | HS_IMR_RXSTALE);
	if (!hs->suspended)
		hs_write(port, hs->imr, HS_IMR);
	/* DMA receive stops at shutdown, which follows */
}

static unsigned int hsuart_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR | TIOCM_CTS | TIOCM_DSR | TIOCM_RTS;
}

/*
 * RFR (our RTS). Asserted: under hardware control, so the receiver
 * deasserts it by itself when the RX FIFO reaches the automatic RFR level.
 * Deasserted: held off.
 */
static void hsuart_write_rfr(struct hsuart *hs)
{
	struct uart_port *port = &hs->port;
	u32 mr = hs_read(port, HS_MR1);

	if (hs->rts) {
		hs_write(port, mr | HS_MR1_RX_RDY_CTL, HS_MR1);
	} else {
		hs_write(port, mr & ~HS_MR1_RX_RDY_CTL, HS_MR1);
		hs_write(port, HS_CR_CMD_RESET_RFR, HS_CR);
	}
}

static void hsuart_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
	struct hsuart *hs = to_hsuart(port);

	hs->rts = !!(mctrl & TIOCM_RTS);
	/* A suspended port applies RFR when it resumes */
	if (hs->suspended)
		return;
	/* On DMA, RFR follows once the receiver runs (hsuart_rx_dma_begin) */
	if (!hs->dma || hs->rx_dma_on)
		hsuart_write_rfr(hs);
}

static void hsuart_break_ctl(struct uart_port *port, int break_ctl)
{
	if (to_hsuart(port)->suspended)
		return;
	hs_write(port, break_ctl ? HS_CR_CMD_START_BREAK :
		 HS_CR_CMD_STOP_BREAK, HS_CR);
}

struct hsuart_baud_map {
	u16	divisor;
	u8	code;
	u8	rxstale;
};

static const struct hsuart_baud_map *
hsuart_find_best_baud(struct hsuart *hs, unsigned int baud, unsigned long *rate)
{
	static const struct hsuart_baud_map table[] = {
		{    1, 0xff, 31 },
		{    2, 0xee, 16 },
		{    3, 0xdd,  8 },
		{    4, 0xcc,  6 },
		{    6, 0xbb,  6 },
		{    8, 0xaa,  6 },
		{   12, 0x99,  6 },
		{   16, 0x88,  1 },
		{   24, 0x77,  1 },
		{   32, 0x66,  1 },
		{   48, 0x55,  1 },
		{   96, 0x44,  1 },
		{  192, 0x33,  1 },
		{  384, 0x22,  1 },
		{  768, 0x11,  1 },
		{ 1536, 0x00,  1 },
	};
	const struct hsuart_baud_map *entry, *end, *best = table;
	unsigned long target, old, best_rate = 0, diff, best_diff = ULONG_MAX;
	unsigned int divisor, result;

	target = clk_round_rate(hs->core_clk, 16 * baud);
	divisor = DIV_ROUND_CLOSEST(target, 16 * baud);

	end = table + ARRAY_SIZE(table);
	entry = table;
	while (entry < end) {
		if (entry->divisor <= divisor) {
			result = target / entry->divisor / 16;
			diff = abs(result - baud);

			if (diff < best_diff) {
				best_diff = diff;
				best = entry;
				best_rate = target;
			}

			if (result == baud)
				break;
		} else {
			old = target;
			target = clk_round_rate(hs->core_clk, old + 1);
			/* The clock can't go faster: no better divider */
			if (target == old)
				break;

			entry = table;
			divisor = DIV_ROUND_CLOSEST(target, 16 * baud);
			continue;
		}
		entry++;
	}

	*rate = best_rate;
	return best;
}

/* Program the whole port from the saved line settings and start the receiver */
static void hsuart_hw_setup(struct hsuart *hs)
	__must_hold(&hs->port.lock)
{
	struct uart_port *port = &hs->port;
	unsigned int wm = min(rx_watermark, port->fifosize - 1);
	unsigned int rfr_level = port->fifosize - min(rfr_margin, port->fifosize - 1);
	u32 mr1;

	hs_write(port, 0, HS_IMR);
	hs_write(port, hs->csr, HS_CSR);
	hs_write(port, hs->ipr, HS_IPR);
	hs_write(port, wm, HS_RFWR);
	hs_write(port, 10, HS_TFWR);
	hs_write(port, HS_CR_CMD_PROTECTION_EN, HS_CR);

	hs_write(port, HS_CR_CMD_RESET_RX, HS_CR);
	hs_write(port, HS_CR_CMD_RESET_TX, HS_CR);
	hs_write(port, HS_CR_CMD_RESET_ERR, HS_CR);
	hs_write(port, HS_CR_CMD_RESET_BREAK_INT, HS_CR);
	hs_write(port, HS_CR_CMD_RESET_CTS, HS_CR);
	hs_write(port, HS_CR_CMD_RESET_RFR, HS_CR);

	if (hs->dma) {
		/* As downstream msm_serial_hs sets it for BAM mode */
		hs_write(port, UARTDM_BCR_TX_BREAK_DISABLE |
			 UARTDM_BCR_STALE_IRQ_EMPTY | UARTDM_BCR_RX_DMRX_LOW_EN |
			 UARTDM_BCR_RX_STAL_IRQ_DMRX_EQL |
			 UARTDM_BCR_RX_DMRX_1BYTE_RES_EN, UARTDM_BCR);
		hs_write(port, 0, UARTDM_DMEN);
	} else {
		/* PIO: RX in single-character mode, TX packed */
		hs_write(port, hs->bcr_reset, UARTDM_BCR);
		hs_write(port, UARTDM_DMEN_RX_SC_ENABLE, UARTDM_DMEN);
	}

	mr1 = (HS_MR1_AUTO_RFR_LEVEL1 & (rfr_level << 2)) |
	      (HS_MR1_AUTO_RFR_LEVEL0 & rfr_level);
	if (hs->crtscts)
		mr1 |= HS_MR1_CTS_CTL;
	hs_write(port, mr1, HS_MR1);
	hs_write(port, hs->mr2 | HS_MR2_RX_BREAK_ZERO_CHAR_OFF |
		 HS_MR2_RX_ERROR_CHAR_OFF, HS_MR2);

	if (hs->dma) {
		/*
		 * The receiver, RFR and the BAM interfaces start only once
		 * the pipes are set up: hsuart_rx_dma_begin() and
		 * hsuart_tx_dma_start(). Only breaks interrupt the CPU.
		 */
		hs->tx_bam_on = false;
		hs_write(port, HS_CR_TX_ENABLE, HS_CR);
		hs->imr = HS_IMR_RXBREAK_START;
	} else {
		hsuart_write_rfr(hs);
		hs_write(port, HS_CR_TX_ENABLE | HS_CR_RX_ENABLE, HS_CR);
		hs_write(port, 0, UARTDM_RX_TRANS_CTRL);
		hsuart_arm_rx(hs);
		hs->imr = (hs->imr & HS_IMR_TXLEV) | HS_IMR_RXLEV |
			  HS_IMR_RXSTALE | HS_IMR_RXBREAK_START;
	}
	hs_write(port, hs->imr, HS_IMR);
}

static void hsuart_set_termios(struct uart_port *port, struct ktermios *termios,
			       const struct ktermios *old)
{
	struct hsuart *hs = to_hsuart(port);
	const struct hsuart_baud_map *entry;
	unsigned long flags, rate;
	unsigned int baud, rxstale;
	u32 mr2 = 0;

	if (pm_runtime_resume_and_get(port->dev) < 0) {
		dev_err(port->dev, "not resumed for set_termios\n");
		return;
	}

	/* Line settings change only with the receiver and transmitter reset */
	if (hs->dma)
		hsuart_dma_stop(hs);

	baud = uart_get_baud_rate(port, termios, old, 300, 4000000);
	if (!hs->dma && baud > pio_max_baud) {
		dev_err_ratelimited(port->dev,
				    "%u baud refused in PIO, %u set: PIO is unreliable above %u baud (pio_max_baud)\n",
				    baud, pio_max_baud, pio_max_baud);
		baud = pio_max_baud;
	}
	entry = hsuart_find_best_baud(hs, baud, &rate);
	if (rate)
		clk_set_rate(hs->core_clk, rate);
	else
		rate = clk_get_rate(hs->core_clk);
	baud = rate / 16 / entry->divisor;
	if (tty_termios_baud_rate(termios))
		tty_termios_encode_baud_rate(termios, baud, baud);

	if (termios->c_cflag & PARENB) {
		if (termios->c_cflag & PARODD)
			mr2 |= HS_MR2_PARITY_MODE_ODD;
		else if (termios->c_cflag & CMSPAR)
			mr2 |= HS_MR2_PARITY_MODE_SPACE;
		else
			mr2 |= HS_MR2_PARITY_MODE_EVEN;
	}

	switch (termios->c_cflag & CSIZE) {
	case CS5:
		mr2 |= HS_MR2_BITS_PER_CHAR_5;
		break;
	case CS6:
		mr2 |= HS_MR2_BITS_PER_CHAR_6;
		break;
	case CS7:
		mr2 |= HS_MR2_BITS_PER_CHAR_7;
		break;
	default:
		mr2 |= HS_MR2_BITS_PER_CHAR_8;
		break;
	}

	if (termios->c_cflag & CSTOPB)
		mr2 |= HS_MR2_STOP_BIT_LEN_TWO;
	else
		mr2 |= HS_MR2_STOP_BIT_LEN_ONE;

	rxstale = entry->rxstale;

	uart_port_lock_irqsave(port, &flags);
	port->uartclk = rate;
	hs->csr = entry->code;
	hs->ipr = (HS_IPR_STALE_LSB & rxstale) |
		  (HS_IPR_STALE_TIMEOUT_MSB & (rxstale << 2));
	hs->mr2 = mr2;
	hs->crtscts = !!(termios->c_cflag & CRTSCTS);
	hs->configured = true;
	port->read_status_mask = 0;
	uart_update_timeout(port, termios->c_cflag, baud);

	hsuart_hw_setup(hs);
	if (hs->dma) {
		hsuart_rx_dma_begin(hs);
		hsuart_tx_dma_start(hs);
	}
	uart_port_unlock_irqrestore(port, flags);

	pm_runtime_mark_last_busy(port->dev);
	pm_runtime_put_autosuspend(port->dev);
}

static int hsuart_startup(struct uart_port *port)
{
	struct hsuart *hs = to_hsuart(port);
	unsigned long flags;
	int ret;

	ret = pm_runtime_resume_and_get(port->dev);
	if (ret < 0)
		return ret;

	if (!hs->bcr_saved) {
		hs->bcr_reset = hs_read(port, UARTDM_BCR);
		hs->bcr_saved = true;
	}

	hs->dma = false;
	hs->pipe_logged = false;
	if (use_dma)
		hsuart_dma_request(hs);

	uart_port_lock_irqsave(port, &flags);
	hs->open = true;
	hs->configured = false;
	hs->imr = 0;
	hs_write(port, 0, HS_IMR);
	uart_port_unlock_irqrestore(port, flags);

	enable_irq(port->irq);
	dev_dbg(port->dev, "open, %s\n", hs->dma ? "DMA" : "PIO");

	pm_runtime_mark_last_busy(port->dev);
	pm_runtime_put_autosuspend(port->dev);
	return 0;
}

static void hsuart_shutdown(struct uart_port *port)
{
	struct hsuart *hs = to_hsuart(port);
	unsigned long flags;
	int ret;

	ret = pm_runtime_resume_and_get(port->dev);
	if (ret < 0)
		dev_err(port->dev, "not resumed for shutdown: %d\n", ret);

	uart_port_lock_irqsave(port, &flags);
	hs->open = false;
	hs->imr = 0;
	if (!hs->suspended)
		hs_write(port, 0, HS_IMR);
	if (hs->tx_pm_ref) {
		hs->tx_pm_ref = false;
		pm_runtime_put_noidle(port->dev);
	}
	uart_port_unlock_irqrestore(port, flags);

	if (hs->dma) {
		hsuart_dma_stop(hs);
		hsuart_dma_release(hs);
	}

	disable_irq(port->irq);
	hsuart_disarm_wake(hs);

	if (ret >= 0) {
		pm_runtime_mark_last_busy(port->dev);
		pm_runtime_put_autosuspend(port->dev);
	}
}

/*
 * The serial core powers the port up around every register access it
 * makes: open, and set_mctrl() when the port is registered. By default
 * that holds the clocks on until close. A port that sleeps between bursts
 * only wakes here; its register accesses hold their own references.
 */
static void hsuart_pm(struct uart_port *port, unsigned int state,
		      unsigned int oldstate)
{
	struct hsuart *hs = to_hsuart(port);
	bool on = state == UART_PM_STATE_ON;

	if (on == hs->pm_held)
		return;

	if (on) {
		if (pm_runtime_resume_and_get(port->dev) < 0) {
			dev_err(port->dev, "not resumed\n");
			return;
		}
		hs->pm_held = true;
		if (hs->idle_sleep) {
			hs->pm_held = false;
			pm_runtime_mark_last_busy(port->dev);
			pm_runtime_put_autosuspend(port->dev);
		}
	} else {
		hs->pm_held = false;
		pm_runtime_put(port->dev);
	}
}

static const char *hsuart_type(struct uart_port *port)
{
	return "MSM HSUART";
}

static void hsuart_release_port(struct uart_port *port)
{
}

static int hsuart_request_port(struct uart_port *port)
{
	return 0;
}

static void hsuart_config_port(struct uart_port *port, int flags)
{
	if (flags & UART_CONFIG_TYPE)
		port->type = PORT_MSM;
}

static int hsuart_verify_port(struct uart_port *port, struct serial_struct *ser)
{
	if (ser->type != PORT_UNKNOWN && ser->type != PORT_MSM)
		return -EINVAL;
	if (port->irq != ser->irq)
		return -EINVAL;
	return 0;
}

static const struct uart_ops hsuart_ops = {
	.tx_empty	= hsuart_tx_empty,
	.set_mctrl	= hsuart_set_mctrl,
	.get_mctrl	= hsuart_get_mctrl,
	.stop_tx	= hsuart_stop_tx,
	.start_tx	= hsuart_start_tx,
	.stop_rx	= hsuart_stop_rx,
	.break_ctl	= hsuart_break_ctl,
	.startup	= hsuart_startup,
	.shutdown	= hsuart_shutdown,
	.set_termios	= hsuart_set_termios,
	.type		= hsuart_type,
	.release_port	= hsuart_release_port,
	.request_port	= hsuart_request_port,
	.config_port	= hsuart_config_port,
	.pm		= hsuart_pm,
	.verify_port	= hsuart_verify_port,
};

/* ---- sleep between bursts: wake interrupt and runtime PM ---- */

static void hsuart_arm_wake(struct hsuart *hs)
{
	if (hs->wake_irq <= 0)
		return;

	mutex_lock(&hs->wake_lock);
	if (!hs->wake_armed) {
		/* enable_irq() clears an edge latched while the line was masked */
		enable_irq(hs->wake_irq);
		hs->wake_armed = true;
	}
	mutex_unlock(&hs->wake_lock);
}

/* Returns whether the wake interrupt was armed */
static bool hsuart_disarm_wake(struct hsuart *hs)
{
	bool was_armed;

	if (hs->wake_irq <= 0)
		return false;

	mutex_lock(&hs->wake_lock);
	was_armed = hs->wake_armed;
	if (was_armed) {
		/* nosync: this also runs in the wake interrupt's own thread */
		disable_irq_nosync(hs->wake_irq);
		hs->wake_armed = false;
	}
	mutex_unlock(&hs->wake_lock);

	return was_armed;
}

/* The byte that woke the port was not received: put its stand-in in */
static void hsuart_wake_inject(struct hsuart *hs)
{
	struct uart_port *port = &hs->port;
	unsigned long flags;
	bool inject = false;

	uart_port_lock_irqsave(port, &flags);
	hs->st.wakes++;
	if (hs->open && hs->inject_rx) {
		tty_insert_flip_char(&port->state->port, hs->rx_wakeup_char,
				     TTY_NORMAL);
		inject = true;
	}
	uart_port_unlock_irqrestore(port, flags);

	if (inject)
		tty_flip_buffer_push(&port->state->port);

	dev_dbg(port->dev, "RX wakeup%s\n", inject ? ", injected" : "");
}

static irqreturn_t hsuart_wake_thread(int irq, void *data)
{
	struct hsuart *hs = data;
	struct device *dev = hs->port.dev;

	if (!hsuart_disarm_wake(hs))
		return IRQ_NONE;

	pm_wakeup_event(dev, 0);

	/*
	 * A wake that ends system sleep is handled while runtime PM is still
	 * disabled (the interrupt is replayed before the device's early
	 * resume). Leave it to hsuart_system_resume(), or the port would stay
	 * suspended with its wake interrupt disarmed and the peer unheard.
	 */
	if (pm_runtime_resume_and_get(dev) < 0) {
		WRITE_ONCE(hs->wake_pending, true);
		return IRQ_HANDLED;
	}

	hsuart_wake_inject(hs);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	return IRQ_HANDLED;
}

/* Data still in flight in either direction; under the port lock, clocks on */
static bool hsuart_busy(struct hsuart *hs)
{
	struct uart_port *port = &hs->port;
	unsigned int i;
	u32 sr, rxfs;

	if (hs->tx_pm_ref || port->x_char || hs->tx_dma_count)
		return true;

	sr = hs_read(port, HS_SR);
	if (!(sr & HS_SR_TX_EMPTY) || (sr & HS_SR_RX_READY))
		return true;

	rxfs = hs_read(port, UARTDM_RXFS);
	if ((rxfs & UARTDM_RXFS_FIFO_MASK) ||
	    ((rxfs >> UARTDM_RXFS_BUF_SHIFT) & UARTDM_RXFS_BUF_MASK))
		return true;

	/* A filled receive buffer whose callback has not run yet */
	if (hs->dma && hs->rx_dma_on)
		for (i = 0; i < HS_RX_DESCS; i++)
			if (dmaengine_tx_status(hs->rx_chan, hs->rx_cookie[i],
						NULL) == DMA_COMPLETE)
				return true;

	return false;
}

static int hsuart_runtime_suspend(struct device *dev)
{
	struct hsuart *hs = dev_get_drvdata(dev);
	struct uart_port *port = &hs->port;
	unsigned long flags;
	bool open, dma;

	uart_port_lock_irqsave(port, &flags);
	open = hs->open;
	dma = open && hs->dma;
	if (open) {
		if (hsuart_busy(hs)) {
			hs->st.rpm_busy++;
			uart_port_unlock_irqrestore(port, flags);
			pm_runtime_mark_last_busy(dev);
			return -EBUSY;
		}

		hs_write(port, 0, HS_IMR);
		if (dma) {
			hs->rx_dma_on = false;
			hs->tx_bam_on = false;
			hs_write(port, 0, UARTDM_DMEN);
		}
	}
	hs->suspended = true;
	hs->st.rpm_suspends++;
	uart_port_unlock_irqrestore(port, flags);

	if (dma) {
		dmaengine_terminate_sync(hs->rx_chan);
		dmaengine_terminate_sync(hs->tx_chan);
	}

	/*
	 * Sleep pins, if the board has them: RFR asserted so the peer may
	 * send its wake byte, RX a GPIO for the wake interrupt.
	 */
	pinctrl_pm_select_sleep_state(dev);
	clk_disable_unprepare(hs->core_clk);
	clk_disable_unprepare(hs->iface_clk);

	if (open)
		hsuart_arm_wake(hs);

	dev_dbg(dev, "suspended\n");
	return 0;
}

static int hsuart_runtime_resume(struct device *dev)
{
	struct hsuart *hs = dev_get_drvdata(dev);
	struct uart_port *port = &hs->port;
	unsigned long flags;
	int ret;

	hsuart_disarm_wake(hs);

	ret = clk_prepare_enable(hs->iface_clk);
	if (ret)
		goto err_arm;
	ret = clk_prepare_enable(hs->core_clk);
	if (ret)
		goto err_iface;
	pinctrl_pm_select_default_state(dev);

	uart_port_lock_irqsave(port, &flags);
	hs->suspended = false;
	hs->st.rpm_resumes++;
	/* Registers are not trusted across a clock-off: program them again */
	if (hs->open && hs->configured) {
		hsuart_hw_setup(hs);
		if (hs->dma) {
			hsuart_rx_dma_begin(hs);
			hsuart_tx_dma_start(hs);
		} else if (hs->tx_pm_ref) {
			hs->imr |= HS_IMR_TXLEV;
			hs_write(port, hs->imr, HS_IMR);
		}
	}
	uart_port_unlock_irqrestore(port, flags);

	dev_dbg(dev, "resumed\n");
	return 0;

err_iface:
	clk_disable_unprepare(hs->iface_clk);
err_arm:
	if (hs->open)
		hsuart_arm_wake(hs);
	return ret;
}

/* Only a port that sleeps between bursts takes part in system sleep */
static int hsuart_system_suspend(struct device *dev)
{
	struct hsuart *hs = dev_get_drvdata(dev);
	int ret;

	if (!hs->idle_sleep)
		return 0;

	WRITE_ONCE(hs->wake_pending, false);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		return ret;

	if (device_may_wakeup(dev))
		hs->wake_irq_wake = !enable_irq_wake(hs->wake_irq);

	return 0;
}

static int hsuart_system_resume(struct device *dev)
{
	struct hsuart *hs = dev_get_drvdata(dev);
	int ret;

	if (!hs->idle_sleep)
		return 0;

	if (hs->wake_irq_wake) {
		disable_irq_wake(hs->wake_irq);
		hs->wake_irq_wake = false;
	}

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	/* The wake that ended system sleep: bring the port up for it now */
	if (READ_ONCE(hs->wake_pending)) {
		WRITE_ONCE(hs->wake_pending, false);
		if (pm_runtime_resume_and_get(dev) >= 0) {
			hsuart_wake_inject(hs);
			pm_runtime_mark_last_busy(dev);
			pm_runtime_put_autosuspend(dev);
		}
	}

	return 0;
}

static const struct dev_pm_ops hsuart_pm_ops = {
	RUNTIME_PM_OPS(hsuart_runtime_suspend, hsuart_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(hsuart_system_suspend, hsuart_system_resume)
};

/* ---- debugfs ---- */

static int hsuart_stats_show(struct seq_file *s, void *unused)
{
	struct hsuart *hs = s->private;
	struct uart_port *port = &hs->port;
	struct hsuart_stats st;
	unsigned long flags;

	uart_port_lock_irqsave(port, &flags);
	st = hs->st;
	uart_port_unlock_irqrestore(port, flags);

	seq_printf(s, "irqs %llu\nirq_rxlev %llu\nirq_stale %llu\nirq_tx %llu\n",
		   st.irqs, st.irq_rxlev, st.irq_stale, st.irq_tx);
	seq_printf(s, "irq_rx_empty %llu\nrx_bytes %llu\nisr_ns %llu\n",
		   st.irq_empty, st.rx_bytes, st.isr_ns);
	seq_printf(s, "rx_max_batch %u\n", st.rx_max_batch);
	seq_printf(s, "mode %s\nrx_dma_bufs %llu\nrx_dma_err %llu\nrx_dma_requeue_fail %llu\n",
		   hs->dma ? "dma" : "pio", st.rx_dma_bufs, st.rx_dma_err,
		   st.rx_dma_requeue_fail);
	seq_printf(s, "rx_dma_hist(1,2-3,4-15,16-63,64-255,256-511,512) %llu %llu %llu %llu %llu %llu %llu\n",
		   st.rx_dma_hist[0], st.rx_dma_hist[1], st.rx_dma_hist[2],
		   st.rx_dma_hist[3], st.rx_dma_hist[4], st.rx_dma_hist[5],
		   st.rx_dma_hist[6]);
	seq_printf(s, "tx_dma_bufs %llu\ntx_bytes %llu\ncb_ns %llu\n",
		   st.tx_dma_bufs, st.tx_bytes, st.cb_ns);
	seq_printf(s, "pipe_ready %llu\npipe_not_ready %llu\nstorms %llu\n",
		   st.pipe_ready, st.pipe_not_ready, st.storms);
	seq_printf(s, "idle_sleep %d\nsuspended %d\nrpm_suspends %llu\nrpm_resumes %llu\nrpm_busy %llu\nwakes %llu\n",
		   hs->idle_sleep, hs->suspended, st.rpm_suspends,
		   st.rpm_resumes, st.rpm_busy, st.wakes);
	seq_printf(s, "brk %u\noverrun %u\nframe %u\n", port->icount.brk,
		   port->icount.overrun, port->icount.frame);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hsuart_stats);

/* Registers; only while the port is open (clocks on) */
static int hsuart_regs_show(struct seq_file *s, void *unused)
{
	static const struct { const char *name; unsigned int off; } regs[] = {
		{ "MR1", HS_MR1 }, { "MR2", HS_MR2 }, { "SR", HS_SR },
		{ "MISR", HS_MISR }, { "ISR", HS_ISR }, { "IPR", HS_IPR },
		{ "TFWR", HS_TFWR }, { "RFWR", HS_RFWR },
		{ "DMRX", UARTDM_DMRX }, { "DMEN", UARTDM_DMEN },
		{ "TXFS", UARTDM_TXFS }, { "RXFS", UARTDM_RXFS },
		{ "BCR", UARTDM_BCR }, { "RXTC", UARTDM_RX_TRANS_CTRL },
	};
	struct hsuart *hs = s->private;
	struct uart_port *port = &hs->port;
	unsigned long flags;
	unsigned int i;

	if (!tty_port_initialized(&port->state->port)) {
		seq_puts(s, "closed\n");
		return 0;
	}

	uart_port_lock_irqsave(port, &flags);
	if (hs->suspended) {
		uart_port_unlock_irqrestore(port, flags);
		seq_puts(s, "suspended\n");
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%-5s 0x%08x\n", regs[i].name,
			   hs_read(port, regs[i].off));
	seq_printf(s, "imr   0x%08x\n", hs->imr);
	/* The BAM shares the iface clock, on while the port is open */
	if (hs->bam_base) {
		void __iomem *b = hs->bam_base;

		seq_printf(s, "BAM_CTRL 0x%08x IRQ_SRCS_EE0 0x%08x IRQ_SRCS_MSK_EE0 0x%08x\n",
			   readl_relaxed(b), readl_relaxed(b + 0x3000),
			   readl_relaxed(b + 0x3004));
		for (i = 0; i < 2; i++) {
			unsigned int p = hs->bam_pipe[i];

			seq_printf(s, "pipe%u(%s) CTRL 0x%08x IRQ_EN 0x%08x IRQ_STTS 0x%08x SW_OFSTS 0x%08x EVNT_REG 0x%08x\n",
				   p, i ? "rx" : "tx",
				   readl_relaxed(b + 0x13000 + 0x1000 * p),
				   readl_relaxed(b + 0x13018 + 0x1000 * p),
				   readl_relaxed(b + 0x13010 + 0x1000 * p),
				   readl_relaxed(b + 0x13800 + 0x1000 * p),
				   readl_relaxed(b + 0x13818 + 0x1000 * p));
		}
	}
	uart_port_unlock_irqrestore(port, flags);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hsuart_regs);

static void hsuart_debugfs_init(struct hsuart *hs)
{
	if (IS_ERR_OR_NULL(hsuart_debugfs_root))
		return;

	hs->debugfs = debugfs_create_dir(dev_name(hs->port.dev),
					 hsuart_debugfs_root);
	debugfs_create_file("stats", 0400, hs->debugfs, hs, &hsuart_stats_fops);
	debugfs_create_file("regs", 0400, hs->debugfs, hs, &hsuart_regs_fops);
}

/* ---- platform device ---- */

/* The BAM behind the port's DMA channels, for the debugfs register dump */
static void hsuart_map_bam(struct hsuart *hs)
{
	struct device_node *np = hs->port.dev->of_node;
	struct of_phandle_args args;
	int i, tx, rx;

	tx = of_property_match_string(np, "dma-names", "tx");
	rx = of_property_match_string(np, "dma-names", "rx");
	if (tx < 0 || rx < 0)
		return;

	for (i = 0; i < 2; i++) {
		if (of_parse_phandle_with_args(np, "dmas", "#dma-cells",
					       i ? rx : tx, &args))
			return;
		hs->bam_pipe[i] = args.args_count ? args.args[0] : 0;
		if (!i)
			hs->bam_base = of_iomap(args.np, 0);
		of_node_put(args.np);
	}
}

static int hsuart_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct uart_port *port;
	struct resource *res;
	struct hsuart *hs;
	int ret, line;
	u32 val;

	hs = devm_kzalloc(dev, sizeof(*hs), GFP_KERNEL);
	if (!hs)
		return -ENOMEM;

	port = &hs->port;
	port->dev = dev;
	port->membase = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(port->membase))
		return PTR_ERR(port->membase);
	port->mapbase = res->start;

	port->irq = platform_get_irq(pdev, 0);
	if (port->irq < 0)
		return port->irq;

	hs->wake_irq = platform_get_irq_byname_optional(pdev, "wakeup");
	if (hs->wake_irq == -EPROBE_DEFER)
		return hs->wake_irq;

	hs->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(hs->core_clk))
		return dev_err_probe(dev, PTR_ERR(hs->core_clk), "core clock\n");
	hs->iface_clk = devm_clk_get(dev, "iface");
	if (IS_ERR(hs->iface_clk))
		return dev_err_probe(dev, PTR_ERR(hs->iface_clk), "iface clock\n");

	if (!of_property_read_u32(dev->of_node, "qcom,rx-wakeup-char", &val)) {
		if (val > 0xff)
			return dev_err_probe(dev, -EINVAL, "qcom,rx-wakeup-char\n");
		hs->inject_rx = true;
		hs->rx_wakeup_char = val;
	}

	mutex_init(&hs->wake_lock);
	hs->suspended = true;

	port->iotype = UPIO_MEM32;
	port->type = PORT_MSM;
	port->fifosize = HS_FIFO_WORDS;
	port->ops = &hsuart_ops;
	port->flags = UPF_BOOT_AUTOCONF;
	port->uartclk = clk_get_rate(hs->core_clk);

	ret = devm_request_irq(dev, port->irq, hsuart_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), port);
	if (ret)
		return ret;

	if (hs->wake_irq > 0) {
		/* Mask at once on disable: no edge from normal RX may pend */
		irq_set_status_flags(hs->wake_irq, IRQ_DISABLE_UNLAZY);
		ret = devm_request_threaded_irq(dev, hs->wake_irq, NULL,
						hsuart_wake_thread,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						"hsuart-wakeup", hs);
		if (ret)
			return ret;
		device_init_wakeup(dev, true);
		hs->idle_sleep = true;
	}

	platform_set_drvdata(pdev, hs);

	/* The port starts suspended, clocks off */
	pinctrl_pm_select_sleep_state(dev);
	pm_runtime_set_autosuspend_delay(dev, HS_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_suspend_ignore_children(dev, true);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	line = ida_alloc_max(&hsuart_ida, HSUART_NR - 1, GFP_KERNEL);
	if (line < 0)
		return line;
	port->line = line;

	ret = uart_add_one_port(&hsuart_driver, port);
	if (ret) {
		ida_free(&hsuart_ida, line);
		return ret;
	}

	hsuart_map_bam(hs);
	hsuart_debugfs_init(hs);
	dev_info(dev, "ttyHS%d%s%s\n", line,
		 hs->bam_base ? ", BAM DMA" : ", PIO",
		 hs->idle_sleep ? ", sleeps between bursts" : "");
	return 0;
}

static void hsuart_remove(struct platform_device *pdev)
{
	struct hsuart *hs = platform_get_drvdata(pdev);

	debugfs_remove_recursive(hs->debugfs);
	uart_remove_one_port(&hsuart_driver, &hs->port);
	if (hs->bam_base)
		iounmap(hs->bam_base);
	ida_free(&hsuart_ida, hs->port.line);
	if (hs->idle_sleep)
		device_init_wakeup(&pdev->dev, false);
}

static const struct of_device_id hsuart_of_match[] = {
	{ .compatible = "qcom,msm-hsuart-v1.4" },
	{ }
};
MODULE_DEVICE_TABLE(of, hsuart_of_match);

static struct platform_driver hsuart_platform_driver = {
	.probe = hsuart_probe,
	.remove = hsuart_remove,
	.driver = {
		.name = "qcom-hsuart",
		.of_match_table = hsuart_of_match,
		.pm = pm_ptr(&hsuart_pm_ops),
	},
};

static struct uart_driver hsuart_driver = {
	.owner = THIS_MODULE,
	.driver_name = "qcom_hsuart",
	.dev_name = "ttyHS",
	.nr = HSUART_NR,
};

static int __init hsuart_init(void)
{
	int ret;

	ret = uart_register_driver(&hsuart_driver);
	if (ret)
		return ret;

	hsuart_debugfs_root = debugfs_create_dir("qcom_hsuart", NULL);

	ret = platform_driver_register(&hsuart_platform_driver);
	if (ret) {
		debugfs_remove_recursive(hsuart_debugfs_root);
		uart_unregister_driver(&hsuart_driver);
	}

	return ret;
}
module_init(hsuart_init);

static void __exit hsuart_exit(void)
{
	platform_driver_unregister(&hsuart_platform_driver);
	debugfs_remove_recursive(hsuart_debugfs_root);
	uart_unregister_driver(&hsuart_driver);
}
module_exit(hsuart_exit);

MODULE_DESCRIPTION("Qualcomm UART-DM driver for high-speed serdev links");
MODULE_LICENSE("GPL");
