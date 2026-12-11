// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm BG co-processor (bgcom) SPI link and crown input
 *
 * The BG is a small companion MCU on some Snapdragon Wear designs. It sits on
 * an SPI bus with the application processor as master, raises a level
 * interrupt when it has something to say, and reports the rotation of the
 * watch crown as records in its to-master FIFO.
 *
 * The register layout, the FIFO record format and the sleep handshake follow
 * the downstream (msm-4.14) drivers/soc/qcom/bgcom_spi.c and
 * drivers/soc/qcom/bg_rsb.c:
 * Copyright (c) 2017-2021, The Linux Foundation. All rights reserved.
 *
 * This driver keeps the transport, the sleep handshake and the crown input in
 * the kernel, and leaves loading the BG and its GLINK peer to userspace
 * through /dev/bgcom (include/uapi/linux/qcom_bgcom.h).
 *
 * Power: while the link is idle the BG is told to sleep (MASTER_COMMAND bit
 * 31) and no transfer is made, so the SPI controller can runtime-suspend.
 * Before the next transfer the driver waits for SLAVE_STATUS bit 31. The
 * crown sensor is powered only while the crown input device is open and not
 * inhibited, and never across system suspend; the BG interrupt is not a
 * wakeup source, so turning the crown never wakes the system.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <uapi/linux/qcom_bgcom.h>

/* Opcodes: register address << 1, | 1 for a read. */
#define BGCOM_OP_SLAVE_STATUS	0x05	/* 5 registers from here, see struct bgcom_regs */
#define BGCOM_OP_FIFO_FILL	0x0b
#define BGCOM_OP_MASTER_CMD	0x14
#define BGCOM_OP_FIFO_WRITE	0x40
#define BGCOM_OP_FIFO_READ	0x41
#define BGCOM_OP_AHB_READ	0x43

#define BGCOM_READ_HDR		4	/* opcode + 3 pad bytes before register or FIFO data */
#define BGCOM_AHB_READ_HDR	8	/* opcode + address + 3 pad bytes */

#define BGCOM_STATUS_AWAKE	BIT(31)
#define BGCOM_STATUS_APP	BIT(30)
#define BGCOM_AC_RESET		BIT(31)
#define BGCOM_AC_ERRORS		GENMASK(30, 21)
#define BGCOM_FILL_TO_MASTER	GENMASK(15, 0)
#define BGCOM_FILL_TO_SLAVE	GENMASK(31, 16)
#define BGCOM_MASTER_SLEEP	BIT(31)

#define BGCOM_REC_GLINK		0x0001
#define BGCOM_REC_RSB		0xfffe
#define BGCOM_RSB_WHEEL		1
#define BGCOM_RSB_FIELDS	7	/* u8 sub_id, u32 timestamp, s16 data */

#define BGCOM_FIFO_MAX_WORDS	((BGCOM_XFER_MAX - BGCOM_READ_HDR) / 4)
#define BGCOM_TX_RESERVE_WORDS	4	/* never fill the to-slave FIFO completely */
#define BGCOM_TX_TIMEOUT_MS	2000
#define BGCOM_AUTOSUSPEND_MS	5000
#define BGCOM_RESUME_POLLS	100	/* 1 ms apart */
#define BGCOM_RESUME_IRQ_MS	100
#define BGCOM_RSB_SETTLE_MS	50
#define BGCOM_IDLE_IRQ_MS	10
#define BGCOM_EVQ_SIZE		SZ_16K

struct bgcom {
	struct spi_device *spi;
	struct device *dev;

	/* one transfer at a time through the bounce buffers */
	struct mutex io_lock;
	u8 *tx;
	u8 *rx;

	/* one service pass at a time; @fifo is its scratch buffer */
	struct mutex svc_lock;
	u8 *fifo;

	struct gpio_desc *irq_gpio;
	struct gpio_desc *status_gpio;
	struct gpio_desc *errfatal_gpio;
	struct gpio_desc *rsb_gpio;
	int irq;
	int status_irq;
	int errfatal_irq;

	/* mode, interrupts, runtime PM and the crown sensor */
	struct mutex state_lock;
	u32 mode;
	bool irqs_on;
	bool rpm_on;
	bool forced;
	bool suspended;
	bool wheel_on;
	bool wheel_users;
	unsigned long down;
	struct work_struct wheel_work;
	struct work_struct down_work;

	/* sleep handshake: interrupts seen, and their count when the BG was told to sleep */
	atomic_t irq_seq;
	int sleep_seq;
	wait_queue_head_t irq_wq;

	/* events for the reader of /dev/bgcom */
	spinlock_t evq_lock;
	DECLARE_KFIFO_PTR(evq, u8);
	wait_queue_head_t evq_wq;
	bool overrun;
	atomic_t opened;
	struct mutex read_lock;		/* one reader; protects @rdbuf */
	u8 *rdbuf;
	struct mutex write_lock;	/* one FIFO write at a time */

	u32 regs[5];
	u64 last_wheel_ns;

	atomic64_t n_irqs;
	atomic64_t n_xfers;
	atomic64_t n_sleeps;
	atomic64_t n_resumes;
	atomic64_t n_resume_no_irq;
	atomic64_t n_wheel;
	atomic64_t n_wheel_dropped;
	atomic64_t n_idle_irqs;

	struct input_dev *input;
	struct miscdevice misc;
};

/* ---- transfers ---- */

static int bgcom_xfer_locked(struct bgcom *bg, size_t len, bool rx)
{
	struct spi_transfer t = {
		.tx_buf = bg->tx,
		.rx_buf = rx ? bg->rx : NULL,
		.len = len,
	};

	atomic64_inc(&bg->n_xfers);
	return spi_sync_transfer(bg->spi, &t, 1);
}

static int bgcom_reg_read(struct bgcom *bg, u8 op, u32 *val, unsigned int n)
{
	size_t len = BGCOM_READ_HDR + 4 * n;
	unsigned int i;
	int ret;

	mutex_lock(&bg->io_lock);
	memset(bg->tx, 0, len);
	bg->tx[0] = op;
	ret = bgcom_xfer_locked(bg, len, true);
	for (i = 0; !ret && i < n; i++)
		val[i] = get_unaligned_le32(bg->rx + BGCOM_READ_HDR + 4 * i);
	mutex_unlock(&bg->io_lock);
	return ret;
}

static int bgcom_reg_write(struct bgcom *bg, u8 op, u32 val)
{
	int ret;

	mutex_lock(&bg->io_lock);
	bg->tx[0] = op;
	put_unaligned_le32(val, bg->tx + 1);
	ret = bgcom_xfer_locked(bg, 5, false);
	mutex_unlock(&bg->io_lock);
	return ret;
}

/* Read @words from the to-master FIFO into @dst, followed by one zero byte. */
static int bgcom_fifo_read(struct bgcom *bg, u8 *dst, unsigned int words)
{
	size_t len = BGCOM_READ_HDR + 4 * words;
	int ret;

	mutex_lock(&bg->io_lock);
	memset(bg->tx, 0, len);
	bg->tx[0] = BGCOM_OP_FIFO_READ;
	ret = bgcom_xfer_locked(bg, len, true);
	if (!ret) {
		memcpy(dst, bg->rx + BGCOM_READ_HDR, 4 * words);
		dst[4 * words] = 0;
	}
	mutex_unlock(&bg->io_lock);
	return ret;
}

static int bgcom_fifo_write(struct bgcom *bg, const u8 *src, size_t len)
{
	int ret;

	mutex_lock(&bg->io_lock);
	bg->tx[0] = BGCOM_OP_FIFO_WRITE;
	memcpy(bg->tx + 1, src, len);
	ret = bgcom_xfer_locked(bg, len + 1, false);
	mutex_unlock(&bg->io_lock);
	return ret;
}

static int bgcom_ahb_read(struct bgcom *bg, u32 addr, void __user *dst, size_t len)
{
	size_t n = BGCOM_AHB_READ_HDR + len;
	int ret;

	mutex_lock(&bg->io_lock);
	memset(bg->tx, 0, n);
	bg->tx[0] = BGCOM_OP_AHB_READ;
	put_unaligned_le32(addr, bg->tx + 1);
	ret = bgcom_xfer_locked(bg, n, true);
	if (!ret && copy_to_user(dst, bg->rx + BGCOM_AHB_READ_HDR, len))
		ret = -EFAULT;
	mutex_unlock(&bg->io_lock);
	return ret;
}

/* ---- events for userspace ---- */

static void bgcom_event(struct bgcom *bg, u16 type, const void *data, u16 len)
{
	struct bgcom_event ev = { .type = type, .len = len };
	unsigned long flags;

	if (!atomic_read(&bg->opened))
		return;

	spin_lock_irqsave(&bg->evq_lock, flags);
	if (kfifo_avail(&bg->evq) < sizeof(ev) + len) {
		bg->overrun = true;
	} else {
		kfifo_in(&bg->evq, (u8 *)&ev, sizeof(ev));
		if (len)
			kfifo_in(&bg->evq, (const u8 *)data, len);
	}
	spin_unlock_irqrestore(&bg->evq_lock, flags);
	wake_up_interruptible(&bg->evq_wq);
}

static void bgcom_event_u32(struct bgcom *bg, u16 type, u32 val)
{
	bgcom_event(bg, type, &val, sizeof(val));
}

static void bgcom_link_down(struct bgcom *bg, u32 reason)
{
	if (test_and_set_bit(0, &bg->down))
		return;
	dev_warn(bg->dev, "BG link down (reason %u)\n", reason);
	bgcom_event_u32(bg, BGCOM_EV_DOWN, reason);
	schedule_work(&bg->down_work);
}

/* ---- the FIFO and the crown ---- */

static void bgcom_rsb(struct bgcom *bg, const u8 *p)
{
	struct bgcom_rsb_event ev = {
		.sub_id = p[0],
		.timestamp = get_unaligned_le32(p + 1),
		.data = (s16)get_unaligned_le16(p + 5),
	};

	if (ev.sub_id != BGCOM_RSB_WHEEL) {
		bgcom_event(bg, BGCOM_EV_RSB, &ev, sizeof(ev));
		return;
	}

	WRITE_ONCE(bg->last_wheel_ns, ktime_get_ns());
	atomic64_inc(&bg->n_wheel);
	/* the sensor is being switched off, or nobody listens */
	if (!READ_ONCE(bg->wheel_users)) {
		atomic64_inc(&bg->n_wheel_dropped);
		return;
	}
	input_report_rel(bg->input, REL_WHEEL, ev.data);
	input_sync(bg->input);
}

/*
 * Records are {u16 id, u16 len, u8 payload[len]} back to back; the BG pads
 * the last one with zero bytes, and a record starting with a zero byte ends
 * the list. @buf[len] is zero.
 */
static void bgcom_parse(struct bgcom *bg, const u8 *buf, size_t len)
{
	size_t off = 0;

	while (off + 4 <= len && buf[off]) {
		u16 id = get_unaligned_le16(buf + off);
		u16 plen = get_unaligned_le16(buf + off + 2);
		const u8 *p = buf + off + 4;
		size_t avail = len - off - 4;

		switch (id) {
		case BGCOM_REC_RSB:
			/* fixed offsets whatever the length says */
			if (avail >= BGCOM_RSB_FIELDS)
				bgcom_rsb(bg, p);
			break;
		case BGCOM_REC_GLINK:
			bgcom_event(bg, BGCOM_EV_GLINK, p, min_t(size_t, plen, avail) & ~3);
			break;
		default:
			dev_dbg_ratelimited(bg->dev, "unknown FIFO record 0x%04x\n", id);
		}
		off += 4 + plen;
	}
}

/*
 * One pass of the interrupt service: the slave registers, then whatever the
 * to-master FIFO holds. Returns the number of FIFO words read. The link must
 * be awake.
 */
static int bgcom_service(struct bgcom *bg)
{
	unsigned int words;
	u32 r[5];
	int ret;

	mutex_lock(&bg->svc_lock);
	ret = bgcom_reg_read(bg, BGCOM_OP_SLAVE_STATUS, r, ARRAY_SIZE(r));
	if (ret)
		goto out;

	if (r[0] == U32_MAX && r[3] == U32_MAX && r[4] == U32_MAX) {
		bgcom_link_down(bg, BGCOM_DOWN_DEAD);
		ret = -EIO;
		goto out;
	}
	memcpy(bg->regs, r, sizeof(r));

	if (r[2] & BGCOM_AC_RESET)
		bgcom_event(bg, BGCOM_EV_RESET, NULL, 0);
	if (r[2] & BGCOM_AC_ERRORS)
		dev_warn_ratelimited(bg->dev, "link errors 0x%08x\n", r[2]);

	words = min_t(unsigned int, FIELD_GET(BGCOM_FILL_TO_MASTER, r[3]),
		      BGCOM_FIFO_MAX_WORDS);
	ret = 0;
	if (words) {
		ret = bgcom_fifo_read(bg, bg->fifo, words);
		if (!ret) {
			bgcom_parse(bg, bg->fifo, 4 * words);
			ret = words;
		}
	}
out:
	mutex_unlock(&bg->svc_lock);
	return ret;
}

static irqreturn_t bgcom_irq(int irq, void *data)
{
	struct bgcom *bg = data;

	/* the BG is out of sleep once it raises its line */
	atomic_inc(&bg->irq_seq);
	wake_up(&bg->irq_wq);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t bgcom_irq_thread(int irq, void *data)
{
	struct bgcom *bg = data;
	int ret;

	atomic64_inc(&bg->n_irqs);
	if (test_bit(0, &bg->down)) {
		/* the line may stay high until the link is taken offline */
		msleep(BGCOM_IDLE_IRQ_MS);
		return IRQ_HANDLED;
	}

	ret = pm_runtime_resume_and_get(bg->dev);
	if (ret < 0)
		return IRQ_HANDLED;

	ret = bgcom_service(bg);
	/* a line still high with nothing to read: don't spin on it */
	if (ret == 0 && gpiod_get_value_cansleep(bg->irq_gpio) > 0) {
		atomic64_inc(&bg->n_idle_irqs);
		msleep(BGCOM_IDLE_IRQ_MS);
	}

	pm_runtime_put_autosuspend(bg->dev);
	return IRQ_HANDLED;
}

/*
 * The status and errfatal lines are levels: the link is down while status is
 * low or errfatal is high. Their interrupts are edges, and an edge can be
 * stale by the time it is handled: one that came while the interrupts were
 * disabled (the BG reset of a stop or of the next load, with the link
 * offline) is replayed by enable_irq() when the link comes back up. Act on
 * the level the line has now, not on the edge.
 */
static irqreturn_t bgcom_status_irq(int irq, void *data)
{
	struct bgcom *bg = data;

	if (gpiod_get_value_cansleep(bg->status_gpio) > 0) {
		dev_dbg(bg->dev, "bg2ap status edge, but the line is high\n");
		return IRQ_HANDLED;
	}
	bgcom_link_down(bg, BGCOM_DOWN_STATUS);
	return IRQ_HANDLED;
}

static irqreturn_t bgcom_errfatal_irq(int irq, void *data)
{
	struct bgcom *bg = data;

	if (gpiod_get_value_cansleep(bg->errfatal_gpio) == 0) {
		dev_dbg(bg->dev, "bg2ap errfatal edge, but the line is low\n");
		return IRQ_HANDLED;
	}
	bgcom_link_down(bg, BGCOM_DOWN_ERRFATAL);
	return IRQ_HANDLED;
}

/* ---- sleep handshake (runtime PM of the link) ---- */

static int bgcom_runtime_suspend(struct device *dev)
{
	struct bgcom *bg = dev_get_drvdata(dev);

	bg->sleep_seq = atomic_read(&bg->irq_seq);
	if (bgcom_reg_write(bg, BGCOM_OP_MASTER_CMD, BGCOM_MASTER_SLEEP))
		return -EAGAIN;
	atomic64_inc(&bg->n_sleeps);
	return 0;
}

static int bgcom_runtime_resume(struct device *dev)
{
	struct bgcom *bg = dev_get_drvdata(dev);
	unsigned int i;
	u32 st = 0;

	for (i = 0; i < BGCOM_RESUME_POLLS; i++) {
		if (!bgcom_reg_read(bg, BGCOM_OP_SLAVE_STATUS, &st, 1) &&
		    (st & BGCOM_STATUS_AWAKE))
			break;
		usleep_range(1000, 1200);
	}
	if (i == BGCOM_RESUME_POLLS) {
		dev_err(dev, "BG did not wake (status 0x%08x)\n", st);
		bgcom_link_down(bg, BGCOM_DOWN_RESUME);
		return -ETIMEDOUT;
	}

	/* once awake the BG raises its line, unless it already did since the sleep command */
	if (!wait_event_timeout(bg->irq_wq, atomic_read(&bg->irq_seq) != bg->sleep_seq,
				msecs_to_jiffies(BGCOM_RESUME_IRQ_MS)))
		atomic64_inc(&bg->n_resume_no_irq);
	atomic64_inc(&bg->n_resumes);
	return 0;
}

/* ---- mode, interrupts and the crown sensor ---- */

static void bgcom_irqs(struct bgcom *bg, bool on)
{
	if (bg->irqs_on == on)
		return;
	bg->irqs_on = on;
	if (on) {
		enable_irq(bg->status_irq);
		enable_irq(bg->errfatal_irq);
		enable_irq(bg->irq);
	} else {
		disable_irq(bg->irq);
		disable_irq(bg->errfatal_irq);
		disable_irq(bg->status_irq);
	}
}

static bool bgcom_wheel_wanted(struct bgcom *bg)
{
	if (bg->suspended)
		return false;
	return bg->mode == BGCOM_MODE_BRINGUP ||
	       (bg->mode == BGCOM_MODE_ONLINE && READ_ONCE(bg->wheel_users));
}

/*
 * Power the crown sensor up or down to match the mode and the input state, as
 * the downstream bg_rsb driver does around its enable command. The reader is
 * told, so that it can send the matching RSB enable command.
 */
static void bgcom_wheel_apply(struct bgcom *bg)
{
	bool want = bgcom_wheel_wanted(bg);

	lockdep_assert_held(&bg->state_lock);
	if (want == bg->wheel_on)
		return;

	/* across system suspend only the sensor goes off, as downstream */
	if (!want && bg->mode == BGCOM_MODE_ONLINE && !bg->suspended)
		bgcom_event_u32(bg, BGCOM_EV_WHEEL, 0);
	msleep(BGCOM_RSB_SETTLE_MS);
	gpiod_set_value_cansleep(bg->rsb_gpio, want);
	bg->wheel_on = want;
	if (want && bg->mode == BGCOM_MODE_ONLINE)
		bgcom_event_u32(bg, BGCOM_EV_WHEEL, 1);
}

static void bgcom_wheel_work(struct work_struct *work)
{
	struct bgcom *bg = container_of(work, struct bgcom, wheel_work);

	mutex_lock(&bg->state_lock);
	bgcom_wheel_apply(bg);
	mutex_unlock(&bg->state_lock);
}

static int bgcom_set_mode_locked(struct bgcom *bg, u32 mode)
{
	if (mode > BGCOM_MODE_ONLINE)
		return -EINVAL;
	if (mode == bg->mode)
		return 0;

	if (mode == BGCOM_MODE_OFFLINE) {
		bgcom_irqs(bg, false);
		if (bg->rpm_on) {
			/* the BG is about to be reset or reloaded: no sleep command */
			pm_runtime_disable(bg->dev);
			pm_runtime_set_suspended(bg->dev);
			bg->rpm_on = false;
		}
	} else if (bg->mode == BGCOM_MODE_OFFLINE) {
		clear_bit(0, &bg->down);
		memset(bg->regs, 0, sizeof(bg->regs));
		/* a freshly started application is awake */
		pm_runtime_set_active(bg->dev);
		pm_runtime_enable(bg->dev);
		bg->rpm_on = true;
		pm_request_autosuspend(bg->dev);
		bgcom_irqs(bg, true);
	}
	bg->mode = mode;
	bgcom_wheel_apply(bg);
	return 0;
}

static void bgcom_down_work(struct work_struct *work)
{
	struct bgcom *bg = container_of(work, struct bgcom, down_work);

	mutex_lock(&bg->state_lock);
	if (test_bit(0, &bg->down))
		bgcom_set_mode_locked(bg, BGCOM_MODE_OFFLINE);
	mutex_unlock(&bg->state_lock);
}

static int bgcom_input_open(struct input_dev *input)
{
	struct bgcom *bg = input_get_drvdata(input);

	WRITE_ONCE(bg->wheel_users, true);
	schedule_work(&bg->wheel_work);
	return 0;
}

static void bgcom_input_close(struct input_dev *input)
{
	struct bgcom *bg = input_get_drvdata(input);

	WRITE_ONCE(bg->wheel_users, false);
	schedule_work(&bg->wheel_work);
}

/* ---- /dev/bgcom ---- */

static struct bgcom *file_bg(struct file *f)
{
	return container_of(f->private_data, struct bgcom, misc);
}

static int bgcom_open(struct inode *inode, struct file *f)
{
	struct bgcom *bg = file_bg(f);
	unsigned long flags;

	if (atomic_cmpxchg(&bg->opened, 0, 1))
		return -EBUSY;
	spin_lock_irqsave(&bg->evq_lock, flags);
	kfifo_reset(&bg->evq);
	bg->overrun = false;
	spin_unlock_irqrestore(&bg->evq_lock, flags);
	return stream_open(inode, f);
}

static int bgcom_release(struct inode *inode, struct file *f)
{
	atomic_set(&file_bg(f)->opened, 0);
	return 0;
}

static ssize_t bgcom_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct bgcom *bg = file_bg(f);
	struct bgcom_event ev;
	unsigned long flags;
	size_t done = 0;
	int ret;

	if (count < sizeof(ev))
		return -EINVAL;

	mutex_lock(&bg->read_lock);
	for (;;) {
		spin_lock_irqsave(&bg->evq_lock, flags);
		if (bg->overrun || !kfifo_is_empty(&bg->evq))
			break;
		spin_unlock_irqrestore(&bg->evq_lock, flags);
		if (f->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}
		ret = wait_event_interruptible(bg->evq_wq,
					       bg->overrun || !kfifo_is_empty(&bg->evq));
		if (ret)
			goto out;
	}

	/* evq_lock held: move whole events into rdbuf */
	if (bg->overrun) {
		ev = (struct bgcom_event){ .type = BGCOM_EV_OVERRUN };
		memcpy(bg->rdbuf, &ev, sizeof(ev));
		done = sizeof(ev);
		bg->overrun = false;
	}
	while (kfifo_out_peek(&bg->evq, (u8 *)&ev, sizeof(ev)) == sizeof(ev) &&
	       done + sizeof(ev) + ev.len <= min_t(size_t, count, BGCOM_EVQ_SIZE)) {
		done += kfifo_out(&bg->evq, bg->rdbuf + done, sizeof(ev) + ev.len);
	}
	spin_unlock_irqrestore(&bg->evq_lock, flags);

	ret = done ? 0 : -EINVAL;	/* the next event does not fit into @count */
	if (done && copy_to_user(buf, bg->rdbuf, done))
		ret = -EFAULT;
out:
	mutex_unlock(&bg->read_lock);
	return ret ? ret : done;
}

static ssize_t bgcom_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
	struct bgcom *bg = file_bg(f);
	unsigned long timeout;
	unsigned int words = len / 4;
	u8 *msg;
	u32 fill;
	int ret;

	if (!len || len % 4 || len > BGCOM_XFER_MAX - 4)
		return -EINVAL;
	if (READ_ONCE(bg->mode) == BGCOM_MODE_OFFLINE)
		return -ENOTCONN;

	msg = memdup_user(buf, len);
	if (IS_ERR(msg))
		return PTR_ERR(msg);

	mutex_lock(&bg->write_lock);
	ret = pm_runtime_resume_and_get(bg->dev);
	if (ret < 0)
		goto out;

	timeout = jiffies + msecs_to_jiffies(BGCOM_TX_TIMEOUT_MS);
	for (;;) {
		ret = bgcom_reg_read(bg, BGCOM_OP_FIFO_FILL, &fill, 1);
		if (ret)
			break;
		if (FIELD_GET(BGCOM_FILL_TO_SLAVE, fill) >= words + BGCOM_TX_RESERVE_WORDS) {
			ret = bgcom_fifo_write(bg, msg, len);
			break;
		}
		if (time_after(jiffies, timeout)) {
			ret = -ETIMEDOUT;
			break;
		}
		usleep_range(1000, 1200);
	}
	pm_runtime_put_autosuspend(bg->dev);
out:
	mutex_unlock(&bg->write_lock);
	kfree(msg);
	return ret ? ret : len;
}

static __poll_t bgcom_poll(struct file *f, poll_table *wait)
{
	struct bgcom *bg = file_bg(f);

	poll_wait(f, &bg->evq_wq, wait);
	if (bg->overrun || !kfifo_is_empty(&bg->evq))
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static u32 bgcom_lines(struct bgcom *bg)
{
	return (gpiod_get_value_cansleep(bg->irq_gpio) > 0 ? BGCOM_LINE_IRQ : 0) |
	       (gpiod_get_value_cansleep(bg->status_gpio) > 0 ? BGCOM_LINE_STATUS : 0) |
	       (gpiod_get_value_cansleep(bg->errfatal_gpio) > 0 ? BGCOM_LINE_ERRFATAL : 0) |
	       (bg->wheel_on ? BGCOM_LINE_RSB : 0);
}

static long bgcom_ioctl_xfer(struct bgcom *bg, void __user *argp)
{
	struct bgcom_xfer x;
	int ret;

	if (copy_from_user(&x, argp, sizeof(x)))
		return -EFAULT;
	if (!x.len || x.len > BGCOM_XFER_MAX || x.reserved)
		return -EINVAL;

	mutex_lock(&bg->state_lock);
	if (bg->mode != BGCOM_MODE_OFFLINE) {
		ret = -EBUSY;
		goto out;
	}
	mutex_lock(&bg->io_lock);
	if (copy_from_user(bg->tx, u64_to_user_ptr(x.tx), x.len)) {
		ret = -EFAULT;
	} else {
		ret = bgcom_xfer_locked(bg, x.len, x.rx);
		if (!ret && x.rx && copy_to_user(u64_to_user_ptr(x.rx), bg->rx, x.len))
			ret = -EFAULT;
	}
	mutex_unlock(&bg->io_lock);
out:
	mutex_unlock(&bg->state_lock);
	return ret;
}

/* Run @fn on an awake link when online, directly when offline. */
static long bgcom_awake(struct bgcom *bg, long (*fn)(struct bgcom *bg, void *arg), void *arg)
{
	long ret;

	mutex_lock(&bg->state_lock);
	if (bg->mode == BGCOM_MODE_OFFLINE) {
		ret = fn(bg, arg);
		mutex_unlock(&bg->state_lock);
		return ret;
	}
	/* keeps the mode from changing under the transfer */
	ret = pm_runtime_resume_and_get(bg->dev);
	if (ret >= 0) {
		ret = fn(bg, arg);
		pm_runtime_put_autosuspend(bg->dev);
	}
	mutex_unlock(&bg->state_lock);
	return ret;
}

static long bgcom_do_ahb_read(struct bgcom *bg, void *arg)
{
	struct bgcom_ahb_read *a = arg;

	return bgcom_ahb_read(bg, a->addr, u64_to_user_ptr(a->buf), a->len);
}

static long bgcom_do_regs(struct bgcom *bg, void *arg)
{
	struct bgcom_regs *r = arg;
	int ret;

	if (bg->mode == BGCOM_MODE_OFFLINE)
		return bgcom_reg_read(bg, BGCOM_OP_SLAVE_STATUS, r->r, ARRAY_SIZE(r->r));

	ret = bgcom_service(bg);
	if (ret < 0)
		return ret;
	memcpy(r->r, bg->regs, sizeof(r->r));
	return 0;
}

static long bgcom_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct bgcom *bg = file_bg(f);
	void __user *argp = (void __user *)arg;
	struct bgcom_ahb_read a;
	struct bgcom_status st;
	struct bgcom_regs r;
	long ret;
	u32 mode;

	switch (cmd) {
	case BGCOM_IOC_XFER:
		return bgcom_ioctl_xfer(bg, argp);

	case BGCOM_IOC_AHB_READ:
		if (copy_from_user(&a, argp, sizeof(a)))
			return -EFAULT;
		if (!a.len || a.len % 4 || a.len > BGCOM_XFER_MAX - BGCOM_AHB_READ_HDR)
			return -EINVAL;
		return bgcom_awake(bg, bgcom_do_ahb_read, &a);

	case BGCOM_IOC_SET_MODE:
		if (get_user(mode, (u32 __user *)argp))
			return -EFAULT;
		mutex_lock(&bg->state_lock);
		ret = bgcom_set_mode_locked(bg, mode);
		mutex_unlock(&bg->state_lock);
		return ret;

	case BGCOM_IOC_STATUS:
		memset(&st, 0, sizeof(st));
		mutex_lock(&bg->state_lock);
		st.mode = bg->mode;
		st.lines = bgcom_lines(bg);
		st.flags = (test_bit(0, &bg->down) ? BGCOM_FLAG_DOWN : 0) |
			   (READ_ONCE(bg->wheel_users) ? BGCOM_FLAG_WHEEL_WANTED : 0) |
			   (bg->wheel_on ? BGCOM_FLAG_WHEEL_ON : 0) |
			   (bg->rpm_on && pm_runtime_status_suspended(bg->dev) ?
			    BGCOM_FLAG_ASLEEP : 0);
		mutex_unlock(&bg->state_lock);
		mutex_lock(&bg->svc_lock);
		memcpy(st.regs.r, bg->regs, sizeof(st.regs.r));
		mutex_unlock(&bg->svc_lock);
		st.last_wheel_ns = READ_ONCE(bg->last_wheel_ns);
		st.wheel_events = atomic64_read(&bg->n_wheel);
		st.irqs = atomic64_read(&bg->n_irqs);
		st.xfers = atomic64_read(&bg->n_xfers);
		st.sleeps = atomic64_read(&bg->n_sleeps);
		st.resumes = atomic64_read(&bg->n_resumes);
		return copy_to_user(argp, &st, sizeof(st)) ? -EFAULT : 0;

	case BGCOM_IOC_REGS:
		ret = bgcom_awake(bg, bgcom_do_regs, &r);
		if (ret)
			return ret;
		return copy_to_user(argp, &r, sizeof(r)) ? -EFAULT : 0;
	}
	return -ENOTTY;
}

static const struct file_operations bgcom_fops = {
	.owner = THIS_MODULE,
	.open = bgcom_open,
	.release = bgcom_release,
	.read = bgcom_read,
	.write = bgcom_write,
	.poll = bgcom_poll,
	.unlocked_ioctl = bgcom_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/* ---- sysfs ---- */

static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct bgcom *bg = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "mode %u\nwheel_on %d\nirqs %lld\nidle_irqs %lld\nxfers %lld\n"
			  "sleeps %lld\nresumes %lld\nresume_no_irq %lld\n"
			  "wheel %lld\nwheel_dropped %lld\n",
			  READ_ONCE(bg->mode), READ_ONCE(bg->wheel_on),
			  atomic64_read(&bg->n_irqs), atomic64_read(&bg->n_idle_irqs),
			  atomic64_read(&bg->n_xfers), atomic64_read(&bg->n_sleeps),
			  atomic64_read(&bg->n_resumes), atomic64_read(&bg->n_resume_no_irq),
			  atomic64_read(&bg->n_wheel), atomic64_read(&bg->n_wheel_dropped));
}
static DEVICE_ATTR_RO(stats);

static struct attribute *bgcom_attrs[] = {
	&dev_attr_stats.attr,
	NULL
};
ATTRIBUTE_GROUPS(bgcom);

/* ---- system sleep ---- */

static int bgcom_suspend(struct device *dev)
{
	struct bgcom *bg = dev_get_drvdata(dev);
	int ret = 0;

	flush_work(&bg->wheel_work);
	flush_work(&bg->down_work);

	mutex_lock(&bg->state_lock);
	bg->suspended = true;
	if (bg->mode == BGCOM_MODE_OFFLINE)
		goto out;

	/* nothing reaches the AP from here on: no service, no wake */
	bgcom_irqs(bg, false);
	/* as the downstream bg_rsb suspend: crown sensor off, no RSB command */
	bgcom_wheel_apply(bg);
	ret = pm_runtime_force_suspend(dev);
	if (ret) {
		bg->suspended = false;
		bgcom_irqs(bg, true);
		bgcom_wheel_apply(bg);
	} else {
		bg->forced = true;
	}
out:
	mutex_unlock(&bg->state_lock);
	return ret;
}

static int bgcom_resume(struct device *dev)
{
	struct bgcom *bg = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&bg->state_lock);
	bg->suspended = false;
	if (bg->forced) {
		bg->forced = false;
		/* the link stays asleep until the BG or a transfer needs it */
		ret = pm_runtime_force_resume(dev);
		bgcom_irqs(bg, true);
	}
	mutex_unlock(&bg->state_lock);
	/* the sensor comes back once the crown input is in use again */
	schedule_work(&bg->wheel_work);
	return ret;
}

static const struct dev_pm_ops bgcom_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(bgcom_suspend, bgcom_resume)
	RUNTIME_PM_OPS(bgcom_runtime_suspend, bgcom_runtime_resume, NULL)
};

/* ---- probe ---- */

static int bgcom_request_irq(struct bgcom *bg, struct gpio_desc *gpio,
			     irq_handler_t handler, irq_handler_t thread,
			     unsigned long trigger, const char *name)
{
	int irq = gpiod_to_irq(gpio);
	int ret;

	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(bg->dev, irq, handler, thread,
					trigger | IRQF_ONESHOT | IRQF_NO_AUTOEN, name, bg);
	return ret ? ret : irq;
}

static int bgcom_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct bgcom *bg;
	int ret;

	bg = devm_kzalloc(dev, sizeof(*bg), GFP_KERNEL);
	if (!bg)
		return -ENOMEM;
	bg->spi = spi;
	bg->dev = dev;
	bg->mode = BGCOM_MODE_OFFLINE;
	mutex_init(&bg->io_lock);
	mutex_init(&bg->svc_lock);
	mutex_init(&bg->state_lock);
	mutex_init(&bg->read_lock);
	mutex_init(&bg->write_lock);
	spin_lock_init(&bg->evq_lock);
	init_waitqueue_head(&bg->evq_wq);
	init_waitqueue_head(&bg->irq_wq);
	INIT_WORK(&bg->wheel_work, bgcom_wheel_work);
	INIT_WORK(&bg->down_work, bgcom_down_work);
	spi_set_drvdata(spi, bg);

	/* room for the FIFO's terminating zero after the largest read */
	bg->tx = devm_kzalloc(dev, BGCOM_XFER_MAX, GFP_KERNEL);
	bg->rx = devm_kzalloc(dev, BGCOM_XFER_MAX, GFP_KERNEL);
	bg->fifo = devm_kzalloc(dev, BGCOM_XFER_MAX + 1, GFP_KERNEL);
	bg->rdbuf = devm_kzalloc(dev, BGCOM_EVQ_SIZE, GFP_KERNEL);
	if (!bg->tx || !bg->rx || !bg->fifo || !bg->rdbuf)
		return -ENOMEM;
	ret = kfifo_alloc(&bg->evq, BGCOM_EVQ_SIZE, GFP_KERNEL);
	if (ret)
		return ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		goto err_fifo;

	bg->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	bg->status_gpio = devm_gpiod_get(dev, "status", GPIOD_IN);
	bg->errfatal_gpio = devm_gpiod_get(dev, "errfatal", GPIOD_IN);
	bg->rsb_gpio = devm_gpiod_get(dev, "rsb", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(bg->irq_gpio) ?: PTR_ERR_OR_ZERO(bg->status_gpio) ?:
	      PTR_ERR_OR_ZERO(bg->errfatal_gpio) ?: PTR_ERR_OR_ZERO(bg->rsb_gpio);
	if (ret) {
		dev_err_probe(dev, ret, "BG lines\n");
		goto err_fifo;
	}

	bg->irq = bgcom_request_irq(bg, bg->irq_gpio, bgcom_irq, bgcom_irq_thread,
				    IRQF_TRIGGER_HIGH, "bgcom");
	bg->status_irq = bgcom_request_irq(bg, bg->status_gpio, NULL, bgcom_status_irq,
					   IRQF_TRIGGER_FALLING, "bgcom-status");
	bg->errfatal_irq = bgcom_request_irq(bg, bg->errfatal_gpio, NULL, bgcom_errfatal_irq,
					     IRQF_TRIGGER_RISING, "bgcom-errfatal");
	ret = min3(bg->irq, bg->status_irq, bg->errfatal_irq);
	if (ret < 0) {
		dev_err_probe(dev, ret, "BG interrupts\n");
		goto err_fifo;
	}

	/* the link sleeps after this long without a transfer */
	pm_runtime_set_autosuspend_delay(dev, BGCOM_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);

	bg->input = devm_input_allocate_device(dev);
	if (!bg->input) {
		ret = -ENOMEM;
		goto err_fifo;
	}
	bg->input->name = "BG crown";
	bg->input->phys = "bgcom/input0";
	bg->input->id.bustype = BUS_SPI;
	bg->input->open = bgcom_input_open;
	bg->input->close = bgcom_input_close;
	input_set_capability(bg->input, EV_REL, REL_WHEEL);
	input_set_drvdata(bg->input, bg);
	ret = input_register_device(bg->input);
	if (ret)
		goto err_fifo;

	bg->misc.minor = MISC_DYNAMIC_MINOR;
	bg->misc.name = "bgcom";
	bg->misc.fops = &bgcom_fops;
	bg->misc.parent = dev;
	bg->misc.mode = 0600;
	ret = misc_register(&bg->misc);
	if (ret)
		goto err_fifo;

	return 0;

err_fifo:
	kfifo_free(&bg->evq);
	return ret;
}

static void bgcom_remove(struct spi_device *spi)
{
	struct bgcom *bg = spi_get_drvdata(spi);

	input_unregister_device(bg->input);
	misc_deregister(&bg->misc);
	mutex_lock(&bg->state_lock);
	bgcom_set_mode_locked(bg, BGCOM_MODE_OFFLINE);
	mutex_unlock(&bg->state_lock);
	cancel_work_sync(&bg->down_work);
	cancel_work_sync(&bg->wheel_work);
	pm_runtime_dont_use_autosuspend(bg->dev);
	gpiod_set_value_cansleep(bg->rsb_gpio, 0);
	kfifo_free(&bg->evq);
}

static void bgcom_shutdown(struct spi_device *spi)
{
	struct bgcom *bg = spi_get_drvdata(spi);

	mutex_lock(&bg->state_lock);
	bgcom_set_mode_locked(bg, BGCOM_MODE_OFFLINE);
	mutex_unlock(&bg->state_lock);
	gpiod_set_value_cansleep(bg->rsb_gpio, 0);
}

static const struct of_device_id bgcom_of_match[] = {
	{ .compatible = "fossil,hoki-bgcom" },
	{ }
};
MODULE_DEVICE_TABLE(of, bgcom_of_match);

static const struct spi_device_id bgcom_spi_ids[] = {
	{ "hoki-bgcom" },
	{ }
};
MODULE_DEVICE_TABLE(spi, bgcom_spi_ids);

static struct spi_driver bgcom_driver = {
	.driver = {
		.name = "qcom-bgcom",
		.of_match_table = bgcom_of_match,
		.pm = pm_ptr(&bgcom_pm_ops),
		.dev_groups = bgcom_groups,
	},
	.id_table = bgcom_spi_ids,
	.probe = bgcom_probe,
	.remove = bgcom_remove,
	.shutdown = bgcom_shutdown,
};
module_spi_driver(bgcom_driver);

MODULE_DESCRIPTION("Qualcomm BG co-processor SPI link and crown input");
MODULE_LICENSE("GPL");
