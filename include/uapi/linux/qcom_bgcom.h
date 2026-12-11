/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Userspace interface of the Qualcomm BG co-processor (bgcom) SPI link,
 * /dev/bgcom.
 *
 * The kernel owns the link while the BG runs its application: it services
 * the BG interrupt, drains the to-master FIFO, reports crown rotation through
 * an input device and lets the BG sleep when the link is idle. Userspace runs
 * the BG's GLINK peer through this device:
 *
 * read()   returns whole events, each a struct bgcom_event followed by @len
 *          bytes; it blocks unless O_NONBLOCK. poll() reports POLLIN when an
 *          event is queued.
 * write()  sends one message (a multiple of 4 bytes) into the to-slave FIFO,
 *          waking the BG first and waiting up to 2 s for room in the FIFO.
 *
 * While the link is offline (the BG is in its boot ROM or held in reset), the
 * kernel does not touch the bus and BGCOM_IOC_XFER gives userspace raw
 * transfers, for example to download the BG image.
 */
#ifndef _UAPI_LINUX_QCOM_BGCOM_H
#define _UAPI_LINUX_QCOM_BGCOM_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Largest single SPI transfer, command bytes included. */
#define BGCOM_XFER_MAX		4096

/* Event types (struct bgcom_event.type). */
#define BGCOM_EV_GLINK		1 /* the GLINK bytes of one 0x0001 FIFO record */
#define BGCOM_EV_RESET		2 /* the BG restarted: its GLINK state is gone */
#define BGCOM_EV_DOWN		3 /* __u32 reason (BGCOM_DOWN_*): link now offline */
#define BGCOM_EV_WHEEL		4 /* __u32: 1 = wheel events wanted, 0 = not */
#define BGCOM_EV_RSB		5 /* struct bgcom_rsb_event: an RSB record, not a wheel delta */
#define BGCOM_EV_OVERRUN	6 /* events were lost: the reader fell behind */

#define BGCOM_DOWN_STATUS	1 /* BG2AP status line fell */
#define BGCOM_DOWN_ERRFATAL	2 /* BG2AP errfatal line rose */
#define BGCOM_DOWN_RESUME	3 /* the BG did not wake for the link */
#define BGCOM_DOWN_DEAD		4 /* the slave registers read all ones */

struct bgcom_event {
	__u16 type;
	__u16 len;
};

struct bgcom_rsb_event {
	__u8 sub_id;
	__u8 reserved[3];
	__u32 timestamp;
	__s32 data;
};

/* BGCOM_IOC_SET_MODE */
/*
 * OFFLINE: the kernel is off the bus and ignores the BG interrupt; raw
 *          transfers are allowed.
 * BRINGUP: the link is serviced; the crown sensor is powered.
 * ONLINE:  the link is serviced; the crown sensor is powered while the crown
 *          input device is open and not inhibited.
 */
#define BGCOM_MODE_OFFLINE	0
#define BGCOM_MODE_BRINGUP	1
#define BGCOM_MODE_ONLINE	2

/* struct bgcom_status.lines */
#define BGCOM_LINE_IRQ		(1 << 0)
#define BGCOM_LINE_STATUS	(1 << 1)
#define BGCOM_LINE_ERRFATAL	(1 << 2)
#define BGCOM_LINE_RSB		(1 << 3)

/* struct bgcom_status.flags */
#define BGCOM_FLAG_DOWN		(1 << 0) /* went down since it was last set online */
#define BGCOM_FLAG_WHEEL_WANTED	(1 << 1) /* the crown input device is open and not inhibited */
#define BGCOM_FLAG_WHEEL_ON	(1 << 2) /* the crown sensor is powered */
#define BGCOM_FLAG_ASLEEP	(1 << 3) /* the BG was told to sleep and not woken since */

struct bgcom_xfer {
	__u64 tx;	/* user pointer, @len bytes */
	__u64 rx;	/* user pointer, @len bytes, or 0 */
	__u32 len;
	__u32 reserved;
};

struct bgcom_ahb_read {
	__u64 buf;	/* user pointer, @len bytes */
	__u32 addr;
	__u32 len;	/* a multiple of 4, at most BGCOM_XFER_MAX - 8 */
};

struct bgcom_regs {
	/* slave status, timestamp, status auto-clear, FIFO fill, FIFO size */
	__u32 r[5];
};

struct bgcom_status {
	__u32 mode;
	__u32 lines;
	__u32 flags;
	struct bgcom_regs regs;	/* as last read; no transfer is made */
	__u64 last_wheel_ns;	/* CLOCK_MONOTONIC of the last wheel record, 0 if none */
	__u64 wheel_events;
	__u64 irqs;
	__u64 xfers;
	__u64 sleeps;
	__u64 resumes;
};

#define BGCOM_IOC_MAGIC		'B'
/* raw transfer; offline only */
#define BGCOM_IOC_XFER		_IOW(BGCOM_IOC_MAGIC, 0x20, struct bgcom_xfer)
/* read BG memory over AHB, waking the BG if needed */
#define BGCOM_IOC_AHB_READ	_IOW(BGCOM_IOC_MAGIC, 0x21, struct bgcom_ahb_read)
/* __u32 BGCOM_MODE_* */
#define BGCOM_IOC_SET_MODE	_IOW(BGCOM_IOC_MAGIC, 0x22, __u32)
#define BGCOM_IOC_STATUS	_IOR(BGCOM_IOC_MAGIC, 0x23, struct bgcom_status)
/* read the slave registers now; online, this services the link as the interrupt does */
#define BGCOM_IOC_REGS		_IOR(BGCOM_IOC_MAGIC, 0x24, struct bgcom_regs)

#endif /* _UAPI_LINUX_QCOM_BGCOM_H */
