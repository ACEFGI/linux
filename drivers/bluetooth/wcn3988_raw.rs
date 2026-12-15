// SPDX-License-Identifier: GPL-2.0

//! Raw H4 access to the Qualcomm WCN3988 Bluetooth controller of the Fossil Gen 6 (hoki) watch.
//!
//! No Bluetooth host runs in the kernel: the driver powers the chip and passes its HCI traffic to
//! userspace through `/dev/wcn3988`, which brings the controller up (rampatch and NVM download, baud
//! rate, address) and runs its own host.
//!
//! - open() powers the chip up at 115200 baud with RTS/CTS flow control on; release() powers it down.
//!   One file at a time.
//! - read() returns one whole H4 packet (packet type byte and packet), or one HCI In-Band Sleep byte
//!   (0xfc, 0xfd or 0xfe) received between packets.
//! - write() takes one whole H4 packet (command, ACL, SCO or ISO) or one In-Band Sleep byte.
//! - poll() reports a received packet as readable.
//! - [`WCN3988_SET_BAUD`] sets the UART speed once everything written is on the wire;
//!   [`WCN3988_SET_FLOW`] turns RTS/CTS flow control on, or off with RTS deasserted.
//!
//! The power sequence (supplies, power pulses, enable GPIO) follows drivers/bluetooth/btwcn3988.c and
//! drivers/bluetooth/hci_qca.c.

use kernel::{
    bindings,
    device::{
        Bound,
        Core, //
    },
    fs::{
        file::flags::O_NONBLOCK,
        File,
        Kiocb, //
    },
    gpio,
    ioctl::_IOW,
    iov::{
        IovIterDest,
        IovIterSource, //
    },
    miscdevice::{
        MiscDevice,
        MiscDeviceOptions,
        MiscDeviceRegistration, //
    },
    new_mutex, new_poll_condvar, of,
    prelude::*,
    regulator::{
        Disabled,
        Enabled,
        Regulator, //
    },
    serdev,
    sync::{
        aref::ARef,
        poll::{
            PollCondVar,
            PollTable, //
        },
        Arc,
        ArcBorrow,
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

/// Whole received packets waiting for read(), each behind a two-byte length.
struct Queue {
    ring: KVVec<u8>,
    head: usize,
    len: usize,
    /// Packets dropped with the queue full.
    overruns: u64,
}

impl Queue {
    fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
        self.overruns = 0;
    }

    /// Appends one packet, or drops it if the queue is full; returns whether it was queued.
    fn push(&mut self, pkt: &[u8]) -> bool {
        if RX_RING - self.len < 2 + pkt.len() {
            self.overruns += 1;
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

    /// Copies the oldest packet to `out` and removes it; `out` must take it whole.
    fn pop(&mut self, out: &mut IovIterDest<'_>) -> Result<usize> {
        let n = self.peek_len().ok_or(EAGAIN)?;
        if out.len() < n {
            return Err(EMSGSIZE);
        }
        let start = (self.head + 2) % RX_RING;
        let first = n.min(RX_RING - start);
        let mut copied = out.copy_to_iter(&self.ring[start..start + first]);
        if first < n {
            copied += out.copy_to_iter(&self.ring[..n - first]);
        }
        self.head = (self.head + 2 + n) % RX_RING;
        self.len -= 2 + n;
        if copied == n {
            Ok(n)
        } else {
            Err(EFAULT)
        }
    }
}

/// Cuts the received byte stream into H4 packets.
struct Framer {
    /// The packet being received.
    cur: [u8; MAX_PACKET],
    cur_len: usize,
    /// Its full length, once its header is complete.
    need: Option<usize>,
    /// Bytes dropped while out of step.
    framing_errors: u64,
}

impl Framer {
    fn clear(&mut self) {
        self.cur_len = 0;
        self.need = None;
        self.framing_errors = 0;
    }

    /// Frames `data` into `queue`; returns whether a packet was queued.
    fn feed(&mut self, data: &[u8], queue: &mut Queue) -> bool {
        let mut queued = false;
        for &b in data {
            if self.cur_len == 0 {
                if is_ibs(b) {
                    queued |= queue.push(&[b]);
                } else if header_len(b, true).is_some() {
                    self.cur[0] = b;
                    self.cur_len = 1;
                } else {
                    self.framing_errors += 1;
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
                            self.framing_errors += 1;
                            let mut hdr = [0u8; 4];
                            hdr[..hlen].copy_from_slice(&self.cur[1..self.cur_len]);
                            self.cur_len = 0;
                            queued |= self.feed(&hdr[..hlen], queue);
                            continue;
                        }
                    }
                }
            };
            if self.cur_len == need {
                queued |= queue.push(&self.cur[..need]);
                self.cur_len = 0;
                self.need = None;
            }
        }
        queued
    }
}

/// The receive side.
struct Rx {
    /// A file is open and the chip powered: received bytes are framed; otherwise they are dropped.
    open: bool,
    framer: Framer,
    queue: Queue,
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

/// The hardware, held while the driver is bound.
struct Hw {
    sdev: ARef<serdev::Device>,
    /// vddio, vddrf, vddch0: enabled in this order, disabled in reverse. `None` only while one
    /// changes state.
    supplies: [Option<Supply>; 3],
    enable: gpio::Desc,
    powered: bool,
    opened: bool,
    tx: KBox<[u8; MAX_PACKET]>,
}

/// Flow control on (RTS/CTS active) or off (RTS deasserted, TX ignores CTS). On this UART each change
/// reprograms the port, which also brings its RTS/CTS state in step with the chip.
fn flow(sdev: &serdev::Device<Bound>, on: bool) {
    sdev.set_flow_control(on);
    let _ = sdev.set_rts(on);
}

/// Sends a power pulse: one byte at the current speed with flow control off.
fn pulse(sdev: &serdev::Device<Bound>, byte: u8) -> Result {
    sdev.write_flush();
    flow(sdev, false);
    let sent = sdev.write(&[byte]);
    sdev.wait_until_sent(msecs_to_jiffies(100));
    flow(sdev, true);
    match sent {
        Ok(1) => Ok(()),
        Ok(_) => Err(EIO),
        Err(e) => Err(e),
    }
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

    fn power_on(&mut self, sdev: &serdev::Device<Bound>) -> Result {
        if let Err(e) = self.set_supplies(true) {
            let _ = self.set_supplies(false);
            return Err(e);
        }
        self.powered = true;

        // An off pulse first, so a chip left on starts again from its boot ROM.
        let _ = sdev.set_baudrate(PULSE_SPEED);
        let _ = pulse(sdev, POWEROFF_PULSE);
        fsleep(Delta::from_millis(1));

        self.enable.set_value_cansleep(false)?;
        fsleep(Delta::from_millis(50));
        self.enable.set_value_cansleep(true)?;
        fsleep(Delta::from_millis(50));

        let _ = sdev.set_baudrate(INIT_SPEED);
        pulse(sdev, POWERON_PULSE)?;
        fsleep(Delta::from_millis(100));

        // As hci_qca reopens the port here: start RTS/CTS in step with the booted chip.
        flow(sdev, false);
        flow(sdev, true);
        Ok(())
    }

    /// Safe in any state, also when the chip no longer answers.
    fn power_off(&mut self, sdev: &serdev::Device<Bound>) {
        if !self.powered {
            return;
        }
        let _ = sdev.set_baudrate(PULSE_SPEED);
        let _ = pulse(sdev, POWEROFF_PULSE);
        fsleep(Delta::from_millis(1));
        let _ = self.enable.set_value_cansleep(false);
        let _ = self.set_supplies(false);
        self.powered = false;
    }
}

/// State shared by the serdev driver, the misc device and its open file.
#[pin_data]
struct Shared {
    /// `None` once the driver is unbound; only then may `hw.sdev` no longer be used as bound.
    #[pin]
    hw: Mutex<Option<Hw>>,
    #[pin]
    rx: Mutex<Rx>,
    #[pin]
    rx_wait: PollCondVar,
}

impl Shared {
    /// Runs `f` on the hardware while the driver is bound.
    fn with_hw<R>(
        &self,
        f: impl FnOnce(&mut Hw, &serdev::Device<Bound>) -> Result<R>,
    ) -> Result<R> {
        let mut guard = self.hw.lock();
        let hw = Option::as_mut(&mut *guard).ok_or(ENODEV)?;
        let sdev = hw.sdev.clone();
        // SAFETY: `hw` is `Some` only while the driver is bound: `unbind` takes it out under this lock
        // before the device is unbound, and the lock is held until `f` returns.
        let bound = unsafe { sdev.as_bound() };
        f(hw, bound)
    }

    fn rx_open(&self, open: bool) {
        let mut rx = self.rx.lock();
        rx.framer.clear();
        rx.queue.clear();
        rx.open = open;
        drop(rx);
        self.rx_wait.notify_all();
    }
}

/// Writes a whole packet. A packet once started is always finished, even after a signal, so that the
/// byte stream stays in step; only the timeout cuts it short.
fn write_packet(sdev: &serdev::Device<Bound>, pkt: &[u8]) -> Result {
    let start = Instant::<Monotonic>::now();
    let mut off = 0;
    while off < pkt.len() {
        if start.elapsed() > Delta::from_millis(TX_TIMEOUT_MS) {
            return Err(ETIMEDOUT);
        }
        match sdev.write_all(&pkt[off..], msecs_to_jiffies(100)) {
            Ok(n) => off += n,
            Err(e) if e == ERESTARTSYS && off == 0 => return Err(e),
            Err(e) if e == ERESTARTSYS || e == ETIMEDOUT => fsleep(Delta::from_millis(1)),
            Err(e) => return Err(e),
        }
    }
    Ok(())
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
        shared.with_hw(|hw, sdev| {
            if hw.opened {
                return Err(EBUSY);
            }
            if let Err(e) = hw.power_on(sdev) {
                hw.power_off(sdev);
                dev_err!(sdev.as_ref(), "power on failed: {:?}\n", e);
                return Err(e);
            }
            hw.opened = true;
            Ok(())
        })?;
        shared.rx_open(true);
        Ok(shared)
    }

    fn release(shared: Arc<Shared>, _file: &File) {
        let rx = shared.rx.lock();
        let (framing_errors, overruns) = (rx.framer.framing_errors, rx.queue.overruns);
        drop(rx);
        shared.rx_open(false);
        let _ = shared.with_hw(|hw, sdev| {
            dev_dbg!(
                sdev.as_ref(),
                "closed: {} bytes out of step, {} packets dropped\n",
                framing_errors,
                overruns
            );
            hw.power_off(sdev);
            hw.opened = false;
            Ok(())
        });
    }

    fn read_iter(kiocb: Kiocb<'_, Self::File>, iov: &mut IovIterDest<'_>) -> Result<usize> {
        let shared = kiocb.file();
        let nonblock = kiocb.file_flags() & O_NONBLOCK != 0;
        let mut rx = shared.rx.lock();
        loop {
            if !rx.open {
                return Err(ENODEV);
            }
            if rx.queue.peek_len().is_some() {
                return rx.queue.pop(iov);
            }
            if nonblock {
                return Err(EAGAIN);
            }
            if shared.rx_wait.wait_interruptible(&mut rx) {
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
        shared.with_hw(|hw, sdev| {
            if !hw.powered {
                return Err(EIO);
            }
            let buf = &mut hw.tx[..len];
            if iov.copy_from_iter(buf) != len {
                return Err(EFAULT);
            }
            check_tx(buf)?;
            write_packet(sdev, buf)?;
            Ok(len)
        })
    }

    fn poll(shared: ArcBorrow<'_, Shared>, file: &File, table: PollTable<'_>) -> Result<u32> {
        table.register_wait(file, &shared.rx_wait);
        let rx = shared.rx.lock();
        let mut mask = 0;
        if !rx.open {
            mask |= bindings::POLLERR | bindings::POLLHUP;
        } else {
            mask |= bindings::POLLOUT | bindings::POLLWRNORM;
            if rx.queue.peek_len().is_some() {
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
        shared.with_hw(|hw, sdev| {
            if !hw.powered {
                return Err(EIO);
            }
            match cmd {
                WCN3988_SET_BAUD => {
                    sdev.wait_until_sent(msecs_to_jiffies(100));
                    fsleep(Delta::from_millis(1));
                    let _ = sdev.set_baudrate(value);
                }
                _ => flow(sdev, value != 0),
            }
            Ok(0)
        })
    }
}

/// The driver data: the misc device, and the state it shares with the receive callback.
#[pin_data]
struct Wcn3988 {
    shared: Arc<Shared>,
    #[pin]
    misc: MiscDeviceRegistration<Misc>,
}

kernel::of_device_table!(
    OF_TABLE,
    <Wcn3988 as serdev::Driver>::IdInfo,
    [(of::DeviceId::new(c"fossil,hoki-wcn3988-bt"), ())]
);

#[vtable]
impl serdev::Driver for Wcn3988 {
    type IdInfo = ();
    type Data<'bound> = Self;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        sdev: &'bound serdev::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self, Error> + 'bound {
        pin_init::pin_init_scope(move || {
            let dev = sdev.as_ref();
            let supply = |name| Regulator::<Disabled>::get(dev, name).map(|r| Some(Supply::Off(r)));
            let supplies = [supply(c"vddio")?, supply(c"vddrf")?, supply(c"vddch0")?];
            let enable = gpio::Desc::get(dev, c"enable", gpio::Flags::OutLow)?;
            let hw = Hw {
                sdev: sdev.into(),
                supplies,
                enable,
                powered: false,
                opened: false,
                tx: KBox::new([0u8; MAX_PACKET], GFP_KERNEL)?,
            };
            let _ = sdev.set_baudrate(INIT_SPEED);
            flow(sdev, true);
            let ring = KVVec::from_elem(0u8, RX_RING, GFP_KERNEL)?;

            let shared = Arc::pin_init(
                try_pin_init!(Shared {
                    hw <- new_mutex!(Some(hw)),
                    rx <- new_mutex!(Rx {
                        open: false,
                        framer: Framer {
                            cur: [0; MAX_PACKET],
                            cur_len: 0,
                            need: None,
                            framing_errors: 0,
                        },
                        queue: Queue { ring, head: 0, len: 0, overruns: 0 },
                    }),
                    rx_wait <- new_poll_condvar!("wcn3988_raw::rx_wait"),
                }),
                GFP_KERNEL,
            )?;
            let misc_shared = shared.clone();
            Ok(try_pin_init!(Self {
                shared,
                // SAFETY: `misc` is stored in the driver data and dropped when the driver is unbound;
                // it is never forgotten.
                misc <- unsafe {
                    MiscDeviceRegistration::register(
                        MiscDeviceOptions { name: c"wcn3988" },
                        try_pin_init!(Misc { shared: misc_shared }),
                    )
                },
            }))
        })
    }

    fn unbind<'bound>(sdev: &'bound serdev::Device<Core<'_>>, this: Pin<&Self>) {
        this.shared.rx_open(false);
        let mut hw = this.shared.hw.lock();
        if let Some(mut hw) = hw.take() {
            hw.power_off(sdev);
        }
    }

    fn receive<'bound>(
        _sdev: &'bound serdev::Device<Bound>,
        this: Pin<&Self>,
        data: &[u8],
    ) -> usize {
        let mut guard = this.shared.rx.lock();
        let rx = &mut *guard;
        if rx.open && rx.framer.feed(data, &mut rx.queue) {
            drop(guard);
            this.shared.rx_wait.notify_all();
        }
        data.len()
    }
}

kernel::module_serdev_device_driver! {
    type: Wcn3988,
    name: "wcn3988_raw",
    authors: ["Zac"],
    description: "Raw H4 access to the Qualcomm WCN3988 Bluetooth controller",
    license: "GPL",
}
