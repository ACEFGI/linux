// SPDX-License-Identifier: GPL-2.0

//! Raw H4 access to the Qualcomm WCN3988 Bluetooth controller of the Fossil Gen 6 (hoki) watch, driving
//! the controller's UART-DM port directly, with no tty or serdev layer in between.
//!
//! The driver binds the BLSP UART-DM controller that the chip hangs off, powers the chip and passes its
//! HCI traffic to userspace through `/dev/wcn3988`, which brings the controller up (rampatch and NVM
//! download, baud rate, address) and runs its own host.
//!
//! - open() turns the UART's clocks on and powers the chip up at 115200 baud with RTS/CTS flow control
//!   on; release() powers it down and turns the clocks off. One file at a time.
//! - read() returns one whole H4 packet (packet type byte and packet), or one HCI In-Band Sleep byte
//!   (0xfc, 0xfd or 0xfe) received between packets.
//! - write() takes one whole H4 packet (command, ACL, SCO or ISO) or one In-Band Sleep byte.
//! - poll() reports a received packet as readable.
//! - [`WCN3988_SET_BAUD`] sets the UART speed once everything written is on the wire;
//!   [`WCN3988_SET_FLOW`] turns RTS/CTS flow control on, or off with RTS deasserted.
//! - debugfs `wcn3988/stats` counts the traffic and every receive error; line errors while no file is
//!   open (the chip powering up or down) are counted apart, as `power_glitches`.
//!
//! The UART runs in programmed I/O. The receiver packs four characters into each FIFO word. The
//! watermark interrupt takes the full words; the stale interrupt (the line idle for a few character
//! times) ends the receive transfer and takes the rest, counted by the transfer's byte count. The
//! transmitter fills the FIFO and sleeps on the TX watermark interrupt while it is full. The UART
//! drives RTS from its RX FIFO level and holds its transmitter while CTS is deasserted.
//!
//! The UART-DM programming follows drivers/tty/serial/msm_serial.c, the power sequence (supplies, power
//! pulses, enable GPIO) drivers/bluetooth/btwcn3988.c and drivers/bluetooth/hci_qca.c.

use core::fmt;
use kernel::{
    bindings,
    clk::{
        Clk,
        Hertz, //
    },
    debugfs,
    device::{
        self,
        Bound,
        Core, //
    },
    devres::DevresLt,
    fs::{
        file::flags::O_NONBLOCK,
        File,
        Kiocb, //
    },
    gpio,
    io::{
        mem::IoMem,
        Io, //
    },
    ioctl::_IOW,
    iov::{
        IovIterDest,
        IovIterSource, //
    },
    irq::{
        self,
        IrqReturn, //
    },
    miscdevice::{
        MiscDevice,
        MiscDeviceOptions,
        MiscDeviceRegistration, //
    },
    new_condvar, new_mutex, new_poll_condvar, new_spinlock_irq, of, pinctrl, platform,
    prelude::*,
    regulator::{
        Disabled,
        Enabled,
        Regulator, //
    },
    sync::{
        aref::ARef,
        lock::spinlock::SpinLockIrq,
        poll::{
            PollCondVar,
            PollTable, //
        },
        Arc,
        ArcBorrow,
        CondVar,
        CondVarTimeoutResult,
        Mutex, //
    },
    time::{
        delay::fsleep,
        msecs_to_jiffies,
        Delta,
        Instant,
        Monotonic, //
    },
    uaccess::{
        UserPtr,
        UserSlice, //
    },
};

/// `_IOW('q', 1, u32)`: set the UART speed, in bits per second, once the transmitter is idle.
pub const WCN3988_SET_BAUD: u32 = _IOW::<u32>(b'q' as u32, 1);
/// `_IOW('q', 2, u32)`: 1 turns RTS/CTS flow control on, 0 turns it off and deasserts RTS.
pub const WCN3988_SET_FLOW: u32 = _IOW::<u32>(b'q' as u32, 2);

const INIT_SPEED: u32 = 115_200;
/// The power pulses are single bytes at this speed, decoded by a circuit on the chip's RX pin.
const PULSE_SPEED: u32 = 2400;
const POWERON_PULSE: u8 = 0xfc;
const POWEROFF_PULSE: u8 = 0xc0;

const HCI_COMMAND_PKT: u8 = 0x01;
const HCI_ACLDATA_PKT: u8 = 0x02;
const HCI_SCODATA_PKT: u8 = 0x03;
const HCI_EVENT_PKT: u8 = 0x04;
const HCI_ISODATA_PKT: u8 = 0x05;
const IBS_WAKE_ACK: u8 = 0xfc;
const IBS_WAKE_IND: u8 = 0xfd;
const IBS_SLEEP_IND: u8 = 0xfe;

/// The largest ACL and ISO payloads passed (the controller's buffers are smaller).
const MAX_DLEN: usize = 1024;
/// The largest H4 packet passed either way: type byte, ACL or ISO header and payload.
const MAX_PACKET: usize = 1 + 4 + MAX_DLEN;
/// Received packets waiting for read(), each behind a two-byte length.
const RX_RING: usize = 64 * 1024;
/// How long a write may wait for the controller to take a packet (RTS/CTS).
const TX_TIMEOUT_MS: i64 = 1000;
/// How long the transmitter may take to drain before a speed or flow change.
const DRAIN_TIMEOUT_MS: i64 = 100;
/// Interrupts in a row that move no data before the port's interrupts are masked.
const STORM_IRQS: u32 = 10_000;

/// UART-DM v1.4 registers and fields.
const REG_SIZE: usize = 0x200;
const MR1: usize = 0x00;
const MR1_AUTO_RFR_LEVEL0: u32 = 0x3f;
const MR1_AUTO_RFR_LEVEL1: u32 = 0xffff_ff00;
const MR1_RX_RDY_CTL: u32 = 1 << 7;
const MR1_CTS_CTL: u32 = 1 << 6;
const MR2: usize = 0x04;
const MR2_8N1: u32 = (3 << 4) | (1 << 2);
/// No 0x00 character in the RX FIFO for a break.
const MR2_RX_BREAK_ZERO_CHAR_OFF: u32 = 1 << 8;
/// No character with a parity or framing error in the RX FIFO.
const MR2_RX_ERROR_CHAR_OFF: u32 = 1 << 9;
const CSR: usize = 0x08;
const SR: usize = 0x08;
const SR_PAR_FRAME_ERR: u32 = 1 << 5;
const SR_OVERRUN: u32 = 1 << 4;
const SR_TX_EMPTY: u32 = 1 << 3;
const SR_TX_READY: u32 = 1 << 2;
const SR_RX_READY: u32 = 1 << 0;
const CR: usize = 0x10;
const MISR: usize = 0x10;
const CR_RX_ENABLE: u32 = 1 << 0;
const CR_TX_ENABLE: u32 = 1 << 2;
const CR_RESET_RX: u32 = 1 << 4;
const CR_RESET_TX: u32 = 2 << 4;
const CR_RESET_ERR: u32 = 3 << 4;
const CR_RESET_BREAK_INT: u32 = 4 << 4;
const CR_RESET_CTS: u32 = 7 << 4;
const CR_RESET_STALE_INT: u32 = 8 << 4;
const CR_RESET_RFR: u32 = 14 << 4;
const CR_PROTECTION_EN: u32 = 16 << 4;
const CR_STALE_EVENT_ENABLE: u32 = 80 << 4;
const CR_RESET_TX_READY: u32 = 3 << 8;
const CR_RESET_RXBREAK_START: u32 = (1 << 11) | (2 << 4);
const IMR: usize = 0x14;
const ISR: usize = 0x14;
const IMR_TXLEV: u32 = 1 << 0;
const IMR_RXSTALE: u32 = 1 << 3;
const IMR_RXLEV: u32 = 1 << 4;
const IMR_RXBREAK_START: u32 = 1 << 10;
const ISR_TX_READY: u32 = 1 << 7;
const IPR: usize = 0x18;
const IPR_STALE_LSB: u32 = 0x1f;
const IPR_STALE_TIMEOUT_MSB: u32 = 0xffff_ff80;
const TFWR: usize = 0x1c;
const RFWR: usize = 0x20;
const DMRX: usize = 0x34;
const RX_TOTAL_SNAP: usize = 0x38;
const DMEN: usize = 0x3c;
const NCF_TX: usize = 0x40;
const RXFS: usize = 0x50;
const RXFS_FIFO_WORDS: u32 = 0x7f;
const TF: usize = 0x70;
const RF: usize = 0x70;
const BCR: usize = 0xc8;
const RX_TRANS_CTRL: usize = 0xcc;

/// The FIFOs' size in words.
const FIFO_WORDS: u32 = 64;
/// The receive watermark interrupt fires above this many words.
const RX_WATERMARK: u32 = FIFO_WORDS * 3 / 4;
/// RTS drops with this many words in the RX FIFO.
const RFR_LEVEL: u32 = FIFO_WORDS - 12;
/// The transmit watermark interrupt fires at or below this many words.
const TX_WATERMARK: u32 = 10;
/// The largest receive transfer; restarted at every stale event.
const DMRX_MAX: u32 = 0xff_ffff;
/// The core clock's ceiling (the fastest rate of the BLSP UART clock source).
const MAX_CORE_HZ: u32 = 64_000_000;

/// The clock divider codes for the CSR, with each divider's stale timeout in character times.
const DIVIDERS: [(u32, u32, u32); 16] = [
    (1, 0xff, 31),
    (2, 0xee, 16),
    (3, 0xdd, 8),
    (4, 0xcc, 6),
    (6, 0xbb, 6),
    (8, 0xaa, 6),
    (12, 0x99, 6),
    (16, 0x88, 1),
    (24, 0x77, 1),
    (32, 0x66, 1),
    (48, 0x55, 1),
    (96, 0x44, 1),
    (192, 0x33, 1),
    (384, 0x22, 1),
    (768, 0x11, 1),
    (1536, 0x00, 1),
];

/// The packet header length after the type byte, or `None` if `ty` starts no packet.
fn header_len(ty: u8, to_host: bool) -> Option<usize> {
    match ty {
        HCI_COMMAND_PKT if !to_host => Some(3),
        HCI_EVENT_PKT if to_host => Some(2),
        HCI_ACLDATA_PKT | HCI_ISODATA_PKT => Some(4),
        HCI_SCODATA_PKT => Some(3),
        _ => None,
    }
}

/// The payload length a complete header (type byte first) announces, or `None` if the header is not
/// plausible.
fn payload_len(p: &[u8]) -> Option<usize> {
    match p[0] {
        HCI_ACLDATA_PKT => {
            let handle = u16::from_le_bytes([p[1], p[2]]);
            let dlen = usize::from(u16::from_le_bytes([p[3], p[4]]));
            // Packet boundary "continuing" (1) or "first" (2), no broadcast flags, a valid handle.
            let pb = (handle >> 12) & 3;
            (dlen <= MAX_DLEN
                && (pb == 1 || pb == 2)
                && handle >> 14 == 0
                && handle & 0xfff <= 0xeff)
                .then_some(dlen)
        }
        HCI_ISODATA_PKT => {
            let dlen = usize::from(u16::from_le_bytes([p[3], p[4]]) & 0x3fff);
            (dlen <= MAX_DLEN).then_some(dlen)
        }
        HCI_COMMAND_PKT | HCI_SCODATA_PKT => Some(usize::from(p[3])),
        HCI_EVENT_PKT => Some(usize::from(p[2])),
        _ => None,
    }
}

fn is_ibs(b: u8) -> bool {
    matches!(b, IBS_WAKE_ACK | IBS_WAKE_IND | IBS_SLEEP_IND)
}

/// Counters since probe, shown in debugfs.
#[derive(Clone, Copy, Default)]
struct Stats {
    opens: u64,
    baud: u32,
    bcr: u32,
    irqs: u64,
    stale: u64,
    rx_bytes: u64,
    tx_bytes: u64,
    /// Characters lost to a full RX FIFO.
    overrun: u64,
    /// Characters received with a parity or framing error.
    frame: u64,
    brk: u64,
    /// Overruns, framing errors and breaks while no file is open: the chip powering up or down.
    power_glitches: u64,
    /// Received bytes that started no packet.
    out_of_step: u64,
    /// Packets dropped with the read queue full.
    dropped: u64,
    /// Stale events whose byte count the RX FIFO did not hold.
    rx_short: u64,
    tx_timeouts: u64,
    storms: u64,
}

/// Whole received packets waiting for read(), each behind a two-byte length.
struct Queue {
    ring: KVVec<u8>,
    head: usize,
    len: usize,
}

impl Queue {
    fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    /// Appends one packet; returns `false` if the queue is full.
    fn push(&mut self, pkt: &[u8]) -> bool {
        if RX_RING - self.len < 2 + pkt.len() {
            return false;
        }
        // CAST: packets are at most `MAX_PACKET` bytes long, which fits into a `u16`.
        for &b in Iterator::chain((pkt.len() as u16).to_le_bytes().iter(), pkt) {
            let i = (self.head + self.len) % RX_RING;
            self.ring[i] = b;
            self.len += 1;
        }
        true
    }

    /// The length of the oldest packet.
    fn peek_len(&self) -> Option<usize> {
        (self.len > 0).then(|| {
            let lo = self.ring[self.head];
            let hi = self.ring[(self.head + 1) % RX_RING];
            usize::from(u16::from_le_bytes([lo, hi]))
        })
    }

    /// Moves the oldest packet into `out`, which must be its length.
    fn pop(&mut self, out: &mut [u8]) {
        let n = out.len();
        let start = (self.head + 2) % RX_RING;
        let first = n.min(RX_RING - start);
        out[..first].copy_from_slice(&self.ring[start..start + first]);
        out[first..].copy_from_slice(&self.ring[..n - first]);
        self.head = (self.head + 2 + n) % RX_RING;
        self.len -= 2 + n;
    }
}

/// Cuts the received byte stream into H4 packets.
struct Framer {
    /// The packet being received.
    cur: [u8; MAX_PACKET],
    cur_len: usize,
    /// Its full length, once its header is complete.
    need: Option<usize>,
}

impl Framer {
    fn clear(&mut self) {
        self.cur_len = 0;
        self.need = None;
    }

    /// Frames `data` into `queue`; returns whether a packet was queued.
    fn feed(&mut self, data: &[u8], queue: &mut Queue, stats: &mut Stats) -> bool {
        let mut queued = false;
        for &b in data {
            if self.cur_len == 0 {
                if is_ibs(b) {
                    queued |= queue_packet(queue, &[b], stats);
                } else if header_len(b, true).is_some() {
                    self.cur[0] = b;
                    self.cur_len = 1;
                } else {
                    stats.out_of_step += 1;
                }
                continue;
            }
            self.cur[self.cur_len] = b;
            self.cur_len += 1;
            let need = match self.need {
                Some(need) => need,
                None => {
                    let hlen = header_len(self.cur[0], true).unwrap_or(0);
                    if self.cur_len < 1 + hlen {
                        continue;
                    }
                    match payload_len(&self.cur[..self.cur_len]) {
                        Some(dlen) => *self.need.insert(1 + hlen + dlen),
                        None => {
                            // Not a packet: drop the type byte and scan its header bytes again.
                            stats.out_of_step += 1;
                            let mut hdr = [0u8; 4];
                            hdr[..hlen].copy_from_slice(&self.cur[1..self.cur_len]);
                            self.cur_len = 0;
                            queued |= self.feed(&hdr[..hlen], queue, stats);
                            continue;
                        }
                    }
                }
            };
            if self.cur_len == need {
                queued |= queue_packet(queue, &self.cur[..need], stats);
                self.cur_len = 0;
                self.need = None;
            }
        }
        queued
    }
}

/// Queues one received packet, or counts it as dropped if the queue is full.
fn queue_packet(queue: &mut Queue, pkt: &[u8], stats: &mut Stats) -> bool {
    let queued = queue.push(pkt);
    if !queued {
        stats.dropped += 1;
    }
    queued
}

/// The line settings: speed and flow control.
#[derive(Clone, Copy)]
struct Line {
    baud: u32,
    csr: u32,
    rxstale: u32,
    flow: bool,
}

/// The UART state that the interrupt handler shares with the file operations.
struct Port {
    /// The clocks are on and the port is set up: only then may its registers be touched.
    on: bool,
    /// A file is open: received bytes are framed; otherwise they are dropped.
    open: bool,
    line: Line,
    imr: u32,
    /// Bytes taken from the RX FIFO in the current receive transfer.
    rx_taken: u32,
    idle_irqs: u32,
    framer: Framer,
    queue: Queue,
    stats: Stats,
}

type Regs<'a> = IoMem<'a, REG_SIZE>;

impl Port {
    /// Starts a receive transfer and its stale event.
    fn arm_rx(&mut self, io: &Regs<'_>) {
        io.write32(CR_RESET_STALE_INT, CR);
        io.write32(DMRX_MAX, DMRX);
        io.write32(CR_STALE_EVENT_ENABLE, CR);
        self.rx_taken = 0;
    }

    fn write_flow(&self, io: &Regs<'_>) {
        let mr1 = (MR1_AUTO_RFR_LEVEL1 & (RFR_LEVEL << 2)) | (MR1_AUTO_RFR_LEVEL0 & RFR_LEVEL);
        if self.line.flow {
            io.write32(mr1 | MR1_CTS_CTL | MR1_RX_RDY_CTL, MR1);
        } else {
            io.write32(mr1, MR1);
            io.write32(CR_RESET_RFR, CR);
        }
    }

    /// Resets the receiver and transmitter and sets the whole port up from `self.line`.
    fn setup(&mut self, io: &Regs<'_>) {
        let rxstale = self.line.rxstale;
        io.write32(0, IMR);
        io.write32(self.line.csr, CSR);
        io.write32(
            (IPR_STALE_LSB & rxstale) | (IPR_STALE_TIMEOUT_MSB & (rxstale << 2)),
            IPR,
        );
        io.write32(RX_WATERMARK, RFWR);
        io.write32(TX_WATERMARK, TFWR);
        io.write32(CR_PROTECTION_EN, CR);
        for cmd in [
            CR_RESET_RX,
            CR_RESET_TX,
            CR_RESET_ERR,
            CR_RESET_BREAK_INT,
            CR_RESET_CTS,
            CR_RESET_RFR,
        ] {
            io.write32(cmd, CR);
        }
        io.write32(0, DMEN);
        io.write32(0, RX_TRANS_CTRL);
        self.write_flow(io);
        io.write32(
            MR2_8N1 | MR2_RX_BREAK_ZERO_CHAR_OFF | MR2_RX_ERROR_CHAR_OFF,
            MR2,
        );
        io.write32(CR_TX_ENABLE | CR_RX_ENABLE, CR);
        self.arm_rx(io);
        self.imr = IMR_RXLEV | IMR_RXSTALE | IMR_RXBREAK_START;
        io.write32(self.imr, IMR);
        self.stats.baud = self.line.baud;
    }

    /// Frames received bytes; returns whether a packet was queued.
    fn feed(&mut self, data: &[u8]) -> bool {
        self.stats.rx_bytes += data.len() as u64;
        self.open && self.framer.feed(data, &mut self.queue, &mut self.stats)
    }

    /// Takes received characters from the RX FIFO; returns whether a packet was queued.
    fn receive(&mut self, io: &Regs<'_>, stale: bool) -> bool {
        let mut queued = false;
        if stale {
            self.stats.stale += 1;
            let mut left = io.read32(RX_TOTAL_SNAP).wrapping_sub(self.rx_taken);
            while left > 0 {
                if io.read32(SR) & SR_RX_READY == 0 {
                    self.stats.rx_short += 1;
                    break;
                }
                let word = io.read32(RF).to_le_bytes();
                let n = left.min(4);
                queued |= self.feed(&word[..n as usize]);
                left -= n;
            }
            self.arm_rx(io);
        } else {
            // Until the stale event every word in the FIFO is full, except that one may end the
            // transfer if the line went stale just now: leave the newest word for the stale interrupt.
            let words = io.read32(RXFS) & RXFS_FIFO_WORDS;
            for _ in 1..words {
                let word = io.read32(RF).to_le_bytes();
                queued |= self.feed(&word);
                self.rx_taken = self.rx_taken.wrapping_add(4);
            }
        }
        queued
    }
}

/// A supply that the driver switches on and off.
enum Supply {
    Off(Regulator<Disabled>),
    On(Regulator<Enabled>),
}

impl Supply {
    fn set(self, on: bool) -> (Self, Result) {
        match (self, on) {
            (Supply::Off(r), true) => match r.try_into_enabled() {
                Ok(r) => (Supply::On(r), Ok(())),
                Err(e) => (Supply::Off(e.regulator), Err(e.error)),
            },
            (Supply::On(r), false) => match r.try_into_disabled() {
                Ok(r) => (Supply::Off(r), Ok(())),
                Err(e) => (Supply::On(e.regulator), Err(e.error)),
            },
            (s, _) => (s, Ok(())),
        }
    }
}

/// The hardware outside the UART's registers, held while the driver is bound.
struct Hw {
    dev: ARef<device::Device>,
    core: Clk,
    iface: Clk,
    /// vddio, vddrf, vddch0: enabled in this order, disabled in reverse. `None` only while one
    /// changes state.
    supplies: [Option<Supply>; 3],
    enable: gpio::Desc,
    clocked: bool,
    powered: bool,
    opened: bool,
    tx: KBox<[u8; MAX_PACKET]>,
}

/// State shared by the platform driver, its interrupt handler, the misc device and its open file.
#[pin_data]
struct Shared {
    io: DevresLt<Regs<'static>>,
    /// `None` once the driver is unbound; only then may `hw.dev` no longer be used as bound.
    #[pin]
    hw: Mutex<Option<Hw>>,
    #[pin]
    port: SpinLockIrq<Port>,
    #[pin]
    rx_wait: PollCondVar,
    #[pin]
    tx_wait: CondVar,
    /// The packet being copied out by read().
    #[pin]
    rx_buf: Mutex<KBox<[u8; MAX_PACKET]>>,
}

impl Shared {
    /// Runs `f` on the hardware while the driver is bound.
    fn with_hw<R>(
        &self,
        f: impl FnOnce(&mut Hw, &device::Device<Bound>) -> Result<R>,
    ) -> Result<R> {
        let mut guard = self.hw.lock();
        let hw = Option::as_mut(&mut *guard).ok_or(ENODEV)?;
        let dev = hw.dev.clone();
        // SAFETY: `hw` is `Some` only while the driver is bound: `unbind` takes it out under this lock
        // before the device is unbound, and the lock is held until `f` returns.
        let bound = unsafe { dev.as_bound() };
        f(hw, bound)
    }

    /// Runs `f` on the port while its registers may be touched.
    fn with_port<R>(&self, f: impl FnOnce(&mut Port, &Regs<'_>) -> Result<R>) -> Result<R> {
        let mut port = self.port.lock();
        if !port.on {
            return Err(EIO);
        }
        let io = self.io.try_access().ok_or(ENODEV)?;
        f(&mut port, &io)
    }

    fn rx_open(&self, open: bool) {
        let mut port = self.port.lock();
        port.framer.clear();
        port.queue.clear();
        port.open = open;
        drop(port);
        self.rx_wait.notify_all();
    }

    /// Sets the core clock for `baud` and the port up for it, keeping the flow control setting.
    fn set_line(&self, hw: &Hw, baud: u32) -> Result {
        let (csr, rxstale) = set_clock(&hw.core, baud)?;
        self.with_port(|port, io| {
            port.line = Line {
                baud,
                csr,
                rxstale,
                flow: port.line.flow,
            };
            port.setup(io);
            Ok(())
        })
    }

    fn set_flow(&self, on: bool) -> Result {
        self.with_port(|port, io| {
            port.line.flow = on;
            port.write_flow(io);
            Ok(())
        })
    }

    /// Waits until the transmitter has sent everything, the shift register included.
    fn drain(&self) -> Result {
        let start = Instant::<Monotonic>::now();
        while !self.with_port(|_, io| Ok(io.read32(SR) & SR_TX_EMPTY != 0))? {
            if start.elapsed() > Delta::from_millis(DRAIN_TIMEOUT_MS) {
                return Err(ETIMEDOUT);
            }
            fsleep(Delta::from_micros(100));
        }
        Ok(())
    }

    /// Writes a whole packet. A packet once started is always finished, even after a signal, so that
    /// the byte stream stays in step; only the timeout cuts it short, and resets the transmitter.
    fn transmit(&self, pkt: &[u8]) -> Result {
        let start = Instant::<Monotonic>::now();
        let timeout = Delta::from_millis(TX_TIMEOUT_MS);
        // CAST: packets are at most `MAX_PACKET` bytes long.
        let len = pkt.len() as u32;
        // The transfer before has all its characters in the FIFO by now; after a reset the
        // transmitter is empty.
        while !self.with_port(|_, io| {
            let ready = io.read32(SR) & SR_TX_EMPTY != 0 || io.read32(ISR) & ISR_TX_READY != 0;
            if ready {
                io.write32(CR_RESET_TX_READY, CR);
                io.write32(len, NCF_TX);
                io.read32(NCF_TX);
            }
            Ok(ready)
        })? {
            if start.elapsed() > timeout {
                return Err(self.tx_timeout());
            }
            fsleep(Delta::from_micros(100));
        }
        let mut off = 0;
        while off < pkt.len() {
            let mut port = self.port.lock();
            if !port.on {
                return Err(EIO);
            }
            {
                let io = self.io.try_access().ok_or(ENODEV)?;
                while off < pkt.len() && io.read32(SR) & SR_TX_READY != 0 {
                    let n = (pkt.len() - off).min(4);
                    let mut word = [0u8; 4];
                    word[..n].copy_from_slice(&pkt[off..off + n]);
                    io.write32(u32::from_le_bytes(word), TF);
                    off += n;
                }
                if off == pkt.len() {
                    port.stats.tx_bytes += pkt.len() as u64;
                    return Ok(());
                }
                port.imr |= IMR_TXLEV;
                io.write32(port.imr, IMR);
            }
            if start.elapsed() > timeout {
                drop(port);
                return Err(self.tx_timeout());
            }
            if let CondVarTimeoutResult::Signal { .. } = self
                .tx_wait
                .wait_interruptible_timeout(&mut port, msecs_to_jiffies(10))
            {
                drop(port);
                fsleep(Delta::from_micros(200));
            }
        }
        Ok(())
    }

    /// Resets a transmitter that did not take a packet in time; returns the error for it.
    fn tx_timeout(&self) -> Error {
        let _ = self.with_port(|port, io| {
            port.stats.tx_timeouts += 1;
            port.imr &= !IMR_TXLEV;
            io.write32(port.imr, IMR);
            io.write32(CR_RESET_TX, CR);
            io.write32(CR_TX_ENABLE, CR);
            Ok(())
        });
        ETIMEDOUT
    }

    /// Sends a power pulse: one byte at the current speed with flow control off.
    fn pulse(&self, byte: u8) -> Result {
        self.set_flow(false)?;
        let sent = self.transmit(&[byte]).and_then(|()| self.drain());
        self.set_flow(true)?;
        sent
    }

    fn clocks_on(&self, hw: &mut Hw, dev: &device::Device<Bound>) -> Result {
        if hw.clocked {
            return Ok(());
        }
        hw.iface.prepare_enable()?;
        if let Err(e) = hw.core.prepare_enable() {
            hw.iface.disable_unprepare();
            return Err(e);
        }
        hw.clocked = true;
        let _ = pinctrl::select_default_state(dev);
        let bcr = match self.io.try_access() {
            Some(io) => io.read32(BCR),
            None => return Err(ENODEV),
        };
        let mut port = self.port.lock();
        port.stats.bcr = bcr;
        port.on = true;
        Ok(())
    }

    /// Masks the port's interrupts and turns its clocks off.
    fn clocks_off(&self, hw: &mut Hw, dev: &device::Device<Bound>) {
        if !hw.clocked {
            return;
        }
        {
            let mut port = self.port.lock();
            if let Some(io) = self.io.try_access() {
                io.write32(0, IMR);
                io.write32(CR_RESET_RX, CR);
                io.write32(CR_RESET_TX, CR);
            }
            port.imr = 0;
            port.on = false;
        }
        let _ = pinctrl::select_sleep_state(dev);
        hw.core.disable_unprepare();
        hw.iface.disable_unprepare();
        hw.clocked = false;
    }

    fn power_on(&self, hw: &mut Hw, dev: &device::Device<Bound>) -> Result {
        self.clocks_on(hw, dev)?;
        self.with_port(|port, _| {
            port.line.flow = true;
            Ok(())
        })?;
        self.set_line(hw, PULSE_SPEED)?;
        if let Err(e) = hw.set_supplies(true) {
            let _ = hw.set_supplies(false);
            return Err(e);
        }
        hw.powered = true;

        // An off pulse first, so a chip left on starts again from its boot ROM.
        let _ = self.pulse(POWEROFF_PULSE);
        fsleep(Delta::from_millis(1));

        hw.enable.set_value_cansleep(false)?;
        fsleep(Delta::from_millis(50));
        hw.enable.set_value_cansleep(true)?;
        fsleep(Delta::from_millis(50));

        self.set_line(hw, INIT_SPEED)?;
        self.pulse(POWERON_PULSE)?;
        fsleep(Delta::from_millis(100));

        // Start again from a reset receiver, RTS/CTS in step with the booted chip.
        self.set_line(hw, INIT_SPEED)
    }

    /// Safe in any state, also when the chip no longer answers.
    fn power_off(&self, hw: &mut Hw, dev: &device::Device<Bound>) {
        if hw.powered {
            if self.set_line(hw, PULSE_SPEED).is_ok() {
                let _ = self.pulse(POWEROFF_PULSE);
            }
            fsleep(Delta::from_millis(1));
            let _ = hw.enable.set_value_cansleep(false);
            let _ = hw.set_supplies(false);
            hw.powered = false;
        }
        self.clocks_off(hw, dev);
    }
}

/// Sets `core` to a rate that one of the UART's dividers takes to 16 times `baud`, within 0.5% (the
/// clock source's M/N counters miss round rates by a few Hz); returns that divider's CSR code and stale
/// timeout.
fn set_clock(core: &Clk, baud: u32) -> Result<(u32, u32)> {
    for (div, csr, rxstale) in DIVIDERS {
        let Some(rate) = baud
            .checked_mul(16 * div)
            .filter(|&r| r > 0 && r <= MAX_CORE_HZ)
        else {
            continue;
        };
        if core.set_rate(Hertz(usize::try_from(rate)?)).is_err() {
            continue;
        }
        let got = core.rate().as_hz();
        let want = usize::try_from(rate)?;
        if got.abs_diff(want) * 200 <= want {
            return Ok((csr, rxstale));
        }
    }
    Err(EINVAL)
}

impl Hw {
    fn set_supplies(&mut self, on: bool) -> Result {
        let mut ret = Ok(());
        let n = self.supplies.len();
        for k in 0..n {
            let i = if on { k } else { n - 1 - k };
            let Some(supply) = self.supplies[i].take() else {
                continue;
            };
            let (supply, r) = supply.set(on);
            self.supplies[i] = Some(supply);
            if let Err(e) = r {
                if ret.is_ok() {
                    ret = Err(e);
                }
                if on {
                    break;
                }
            }
        }
        ret
    }
}

/// Checks that `pkt` is exactly one H4 packet for the controller, or one In-Band Sleep byte.
fn check_tx(pkt: &[u8]) -> Result {
    if pkt.len() == 1 && is_ibs(pkt[0]) {
        return Ok(());
    }
    let hlen = pkt
        .first()
        .and_then(|&t| header_len(t, false))
        .ok_or(EINVAL)?;
    if pkt.len() < 1 + hlen {
        return Err(EINVAL);
    }
    let dlen = match pkt[0] {
        HCI_ACLDATA_PKT => usize::from(u16::from_le_bytes([pkt[3], pkt[4]])),
        _ => payload_len(&pkt[..1 + hlen]).ok_or(EINVAL)?,
    };
    if pkt.len() == 1 + hlen + dlen {
        Ok(())
    } else {
        Err(EINVAL)
    }
}

/// The UART's interrupt handler.
#[pin_data]
struct Irq {
    shared: Arc<Shared>,
}

impl irq::Handler for Irq {
    fn handle(&self) -> IrqReturn {
        let shared = &*self.shared;
        let mut port = shared.port.lock();
        if !port.on {
            return IrqReturn::None;
        }
        let Some(io) = shared.io.try_access() else {
            return IrqReturn::None;
        };
        let misr = io.read32(MISR);
        io.write32(0, IMR);
        port.stats.irqs += 1;
        let moved = port.stats.rx_bytes;

        let sr = io.read32(SR);
        let glitches = u64::from(sr & SR_OVERRUN != 0)
            + u64::from(sr & SR_PAR_FRAME_ERR != 0)
            + u64::from(misr & IMR_RXBREAK_START != 0);
        if !port.open {
            port.stats.power_glitches += glitches;
        } else {
            port.stats.overrun += u64::from(sr & SR_OVERRUN != 0);
            port.stats.frame += u64::from(sr & SR_PAR_FRAME_ERR != 0);
            port.stats.brk += u64::from(misr & IMR_RXBREAK_START != 0);
        }
        if sr & (SR_OVERRUN | SR_PAR_FRAME_ERR) != 0 {
            io.write32(CR_RESET_ERR, CR);
        }
        if misr & IMR_RXBREAK_START != 0 {
            io.write32(CR_RESET_RXBREAK_START, CR);
        }
        let queued =
            misr & (IMR_RXLEV | IMR_RXSTALE) != 0 && port.receive(&io, misr & IMR_RXSTALE != 0);
        let tx = misr & IMR_TXLEV != 0;
        if tx {
            port.imr &= !IMR_TXLEV;
        }

        if tx || port.stats.rx_bytes != moved {
            port.idle_irqs = 0;
        } else {
            port.idle_irqs += 1;
            if port.idle_irqs >= STORM_IRQS {
                port.stats.storms += 1;
                port.idle_irqs = 0;
                port.imr = 0;
            }
        }
        io.write32(port.imr, IMR);
        drop(io);
        drop(port);
        if queued {
            shared.rx_wait.notify_all();
        }
        if tx {
            shared.tx_wait.notify_all();
        }
        IrqReturn::Handled
    }
}

/// The misc device `/dev/wcn3988`.
#[pin_data]
struct Misc {
    shared: Arc<Shared>,
}

#[vtable]
impl MiscDevice for Misc {
    type File = Arc<Shared>;

    fn open(_file: &File, misc: &MiscDeviceRegistration<Self>) -> Result<Arc<Shared>> {
        let shared = misc.shared.clone();
        shared.with_hw(|hw, dev| {
            if hw.opened {
                return Err(EBUSY);
            }
            if let Err(e) = shared.power_on(hw, dev) {
                shared.power_off(hw, dev);
                dev_err!(dev, "power on failed: {:?}\n", e);
                return Err(e);
            }
            hw.opened = true;
            shared.port.lock().stats.opens += 1;
            Ok(())
        })?;
        shared.rx_open(true);
        Ok(shared)
    }

    fn release(shared: Arc<Shared>, _file: &File) {
        shared.rx_open(false);
        let s = shared.port.lock().stats;
        let _ = shared.with_hw(|hw, dev| {
            shared.power_off(hw, dev);
            hw.opened = false;
            dev_info!(
                dev,
                "closed: {} bytes in, {} out; overrun {}, frame {}, break {}, out of step {}, dropped {}, short {}, power glitches {}\n",
                s.rx_bytes,
                s.tx_bytes,
                s.overrun,
                s.frame,
                s.brk,
                s.out_of_step,
                s.dropped,
                s.rx_short,
                s.power_glitches
            );
            Ok(())
        });
    }

    fn read_iter(kiocb: Kiocb<'_, Self::File>, iov: &mut IovIterDest<'_>) -> Result<usize> {
        let shared = kiocb.file();
        let nonblock = kiocb.file_flags() & O_NONBLOCK != 0;
        let mut buf = shared.rx_buf.lock();
        let mut port = shared.port.lock();
        loop {
            if !port.open {
                return Err(ENODEV);
            }
            if let Some(n) = port.queue.peek_len() {
                if iov.len() < n {
                    return Err(EMSGSIZE);
                }
                port.queue.pop(&mut buf[..n]);
                drop(port);
                return if iov.copy_to_iter(&buf[..n]) == n {
                    Ok(n)
                } else {
                    Err(EFAULT)
                };
            }
            if nonblock {
                return Err(EAGAIN);
            }
            if shared.rx_wait.wait_interruptible(&mut port) {
                return Err(ERESTARTSYS);
            }
        }
    }

    fn write_iter(kiocb: Kiocb<'_, Self::File>, iov: &mut IovIterSource<'_>) -> Result<usize> {
        let shared = kiocb.file();
        let len = iov.len();
        if len == 0 || len > MAX_PACKET {
            return Err(EINVAL);
        }
        shared.with_hw(|hw, _| {
            if !hw.powered {
                return Err(EIO);
            }
            let buf = &mut hw.tx[..len];
            if iov.copy_from_iter(buf) != len {
                return Err(EFAULT);
            }
            check_tx(buf)?;
            shared.transmit(buf)?;
            Ok(len)
        })
    }

    fn poll(shared: ArcBorrow<'_, Shared>, file: &File, table: PollTable<'_>) -> Result<u32> {
        table.register_wait(file, &shared.rx_wait);
        let port = shared.port.lock();
        let mut mask = 0;
        if !port.open {
            mask |= bindings::POLLERR | bindings::POLLHUP;
        } else {
            mask |= bindings::POLLOUT | bindings::POLLWRNORM;
            if port.queue.peek_len().is_some() {
                mask |= bindings::POLLIN | bindings::POLLRDNORM;
            }
        }
        Ok(mask)
    }

    fn ioctl(shared: ArcBorrow<'_, Shared>, _file: &File, cmd: u32, arg: usize) -> Result<isize> {
        let value = match cmd {
            WCN3988_SET_BAUD | WCN3988_SET_FLOW => {
                UserSlice::new(UserPtr::from_addr(arg), core::mem::size_of::<u32>())
                    .reader()
                    .read::<u32>()?
            }
            _ => return Err(ENOTTY),
        };
        shared.with_hw(|hw, _| {
            if !hw.powered {
                return Err(EIO);
            }
            match cmd {
                WCN3988_SET_BAUD => {
                    let _ = shared.drain();
                    fsleep(Delta::from_millis(1));
                    shared.set_line(hw, value)?;
                }
                _ => shared.set_flow(value != 0)?,
            }
            Ok(0)
        })
    }
}

/// debugfs `wcn3988/stats`: one `name value` pair per line.
fn write_stats(shared: &Arc<Shared>, f: &mut fmt::Formatter<'_>) -> fmt::Result {
    let (on, s) = {
        let port = shared.port.lock();
        (port.on, port.stats)
    };
    writeln!(f, "clocks {}", if on { "on" } else { "off" })?;
    writeln!(f, "opens {}", s.opens)?;
    writeln!(f, "baud {}", s.baud)?;
    writeln!(f, "bcr {:#x}", s.bcr)?;
    writeln!(f, "irqs {}", s.irqs)?;
    writeln!(f, "stale {}", s.stale)?;
    writeln!(f, "rx_bytes {}", s.rx_bytes)?;
    writeln!(f, "tx_bytes {}", s.tx_bytes)?;
    writeln!(f, "overrun {}", s.overrun)?;
    writeln!(f, "frame {}", s.frame)?;
    writeln!(f, "break {}", s.brk)?;
    writeln!(f, "power_glitches {}", s.power_glitches)?;
    writeln!(f, "out_of_step {}", s.out_of_step)?;
    writeln!(f, "dropped {}", s.dropped)?;
    writeln!(f, "rx_short {}", s.rx_short)?;
    writeln!(f, "tx_timeouts {}", s.tx_timeouts)?;
    writeln!(f, "storms {}", s.storms)
}

/// The driver data: the interrupt, the misc device and the debugfs files, around the shared state.
#[pin_data]
struct Wcn3988<'bound> {
    shared: Arc<Shared>,
    #[pin]
    irq: irq::Registration<'bound, Irq>,
    #[pin]
    misc: MiscDeviceRegistration<Misc>,
    _stats: Pin<KBox<debugfs::File<Arc<Shared>>>>,
    _debugfs: debugfs::Dir,
}

struct Wcn3988Driver;

kernel::of_device_table!(
    OF_TABLE,
    <Wcn3988Driver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c"fossil,hoki-wcn3988-uart"), ())]
);

impl platform::Driver for Wcn3988Driver {
    type IdInfo = ();
    type Data<'bound> = Wcn3988<'bound>;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pin_init::pin_init_scope(move || {
            let dev = pdev.as_ref();
            let io = pdev
                .io_request_by_index(0)
                .ok_or(ENODEV)?
                .iomap_sized::<REG_SIZE>()?
                .into_devres()?;
            let supply = |name| Regulator::<Disabled>::get(dev, name).map(|r| Some(Supply::Off(r)));
            let supplies = [supply(c"vddio")?, supply(c"vddrf")?, supply(c"vddch0")?];
            let hw = Hw {
                dev: dev.into(),
                core: Clk::get(dev, Some(c"core"))?,
                iface: Clk::get(dev, Some(c"iface"))?,
                supplies,
                enable: gpio::Desc::get(dev, c"enable", gpio::Flags::OutLow)?,
                clocked: false,
                powered: false,
                opened: false,
                tx: KBox::new([0u8; MAX_PACKET], GFP_KERNEL)?,
            };
            let _ = pinctrl::select_sleep_state(dev);
            dev_info!(dev, "/dev/wcn3988 on this UART-DM, programmed I/O\n");
            let ring = KVVec::from_elem(0u8, RX_RING, GFP_KERNEL)?;
            let rx_buf = KBox::new([0u8; MAX_PACKET], GFP_KERNEL)?;

            let shared = Arc::pin_init(
                try_pin_init!(Shared {
                    io,
                    hw <- new_mutex!(Some(hw)),
                    port <- new_spinlock_irq!(Port {
                        on: false,
                        open: false,
                        line: Line { baud: 0, csr: 0, rxstale: 1, flow: true },
                        imr: 0,
                        rx_taken: 0,
                        idle_irqs: 0,
                        framer: Framer { cur: [0; MAX_PACKET], cur_len: 0, need: None },
                        queue: Queue { ring, head: 0, len: 0 },
                        stats: Stats::default(),
                    }),
                    rx_wait <- new_poll_condvar!("wcn3988_uart::rx_wait"),
                    tx_wait <- new_condvar!("wcn3988_uart::tx_wait"),
                    rx_buf <- new_mutex!(rx_buf),
                }),
                GFP_KERNEL,
            )?;
            let irq_shared = shared.clone();
            let misc_shared = shared.clone();
            let debugfs = debugfs::Dir::new(c"wcn3988");
            let stats = KBox::pin_init(
                debugfs.read_callback_file(c"stats", shared.clone(), &write_stats),
                GFP_KERNEL,
            )?;
            Ok(try_pin_init!(Wcn3988 {
                shared,
                // SAFETY: `irq` is stored in the driver data and dropped when the driver is unbound;
                // it is never forgotten.
                irq <- unsafe {
                    pdev.request_irq_by_index(
                        irq::Flags::TRIGGER_NONE,
                        0,
                        c"wcn3988",
                        try_pin_init!(Irq { shared: irq_shared }),
                    )
                },
                // SAFETY: `misc` is stored in the driver data and dropped when the driver is unbound;
                // it is never forgotten.
                misc <- unsafe {
                    MiscDeviceRegistration::register(
                        MiscDeviceOptions { name: c"wcn3988" },
                        try_pin_init!(Misc { shared: misc_shared }),
                    )
                },
                _stats: stats,
                _debugfs: debugfs,
            }))
        })
    }

    fn unbind<'bound>(pdev: &'bound platform::Device<Core<'_>>, this: Pin<&Wcn3988<'bound>>) {
        this.shared.rx_open(false);
        let mut hw = this.shared.hw.lock();
        if let Some(mut hw) = hw.take() {
            this.shared.power_off(&mut hw, pdev.as_ref());
        }
    }
}

kernel::module_platform_driver! {
    type: Wcn3988Driver,
    name: "wcn3988_uart",
    authors: ["Zac"],
    description: "Raw H4 access to the Qualcomm WCN3988 Bluetooth controller on its UART-DM",
    license: "GPL",
}
