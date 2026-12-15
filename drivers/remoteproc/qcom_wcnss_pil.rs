// SPDX-License-Identifier: GPL-2.0-only

//! Qualcomm Wireless Connectivity Subsystem (WCNSS) peripheral image loader, for Pronto v3 with a
//! WCN3620 radio ("iris").
//!
//! The firmware drives the radio's supplies and clock itself, but only once it is up. Until then
//! they are held on its behalf, together with the core's own supply and power domains, and the path
//! to the system NoC: the cold boot calibration fails while the bus is slow. The handover
//! interrupt, by which the firmware is meant to take them over, comes too early, so they are held
//! until the ready interrupt.
//!
//! Derived from drivers/remoteproc/qcom_wcnss.c and qcom_wcnss_iris.c:
//! Copyright (C) 2016 Linaro Ltd
//! Copyright (C) 2014 Sony Mobile Communications AB
//! Copyright (c) 2012-2013, The Linux Foundation. All rights reserved.

use kernel::{
    bindings,
    clk::Clk,
    device::{
        property::FwNode,
        Bound,
        Core,
        Device, //
    },
    interconnect,
    io::{
        mem::IoMem,
        poll::read_poll_timeout,
        Io, //
    },
    irq::{
        self,
        IrqReturn,
        ThreadedRegistration, //
    },
    new_mutex, of, platform,
    pm_domain::PmDomain,
    prelude::*,
    regulator::{
        Disabled,
        Regulator,
        Voltage, //
    },
    remoteproc::{
        self,
        CrashType,
        ElfClass,
        Firmware,
        Locked,
        Operations,
        RemoteProc,
        Unregistered, //
    },
    reserved_mem::{
        self,
        ReservedMem, //
    },
    str::{
        BStr,
        CString, //
    },
    sync::{
        atomic::{
            Atomic,
            Relaxed, //
        },
        Arc,
        Completion,
        Mutex, //
    },
    time::{
        delay::fsleep,
        Delta, //
    },
};

mod qcom;

const PAS_ID: u32 = 6;
const CRASH_REASON_SMEM: u32 = 422;
const SSCTL_ID: c_int = 0x13;
const DEFAULT_FIRMWARE: &CStr = c"wcnss.mdt";

/// How long the firmware may take to boot, and to acknowledge that it stopped.
const FIRMWARE_TIMEOUT: Delta = Delta::from_secs(5);
/// How long the PMU may take for each step of the radio's setup, which normally is over at once.
const PMU_TIMEOUT: Delta = Delta::from_millis(100);

/// The power management unit's registers.
const PMU_SIZE: usize = 0x3000;
const PMU_CFG: usize = 0x1004;
const PMU_SPARE: usize = 0x1088;

/// Tells the firmware that the host can download the calibration data to it.
const SPARE_NVBIN_DLND: u32 = 1 << 25;

/// The crystal's frequency, in bits 2:1 of `PMU_CFG`: 0 for 19.2 MHz.
const CFG_IRIS_XO_CFG: u32 = 1 << 3;
const CFG_IRIS_XO_EN: u32 = 1 << 4;
const CFG_GC_BUS_MUX_SEL_TOP: u32 = 1 << 5;
/// Set while the crystal is being configured.
const CFG_IRIS_XO_CFG_STS: u32 = 1 << 6;
const CFG_IRIS_RESET: u32 = 1 << 7;
/// Set while the radio is being reset.
const CFG_IRIS_RESET_STS: u32 = 1 << 8;

/// The radio's supplies: name, voltage in microvolts and load in microamperes.
const IRIS_SUPPLIES: [(&CStr, i32, i32); 4] = [
    (c"vddxo", 1_800_000, 10_000),
    (c"vddrfa", 1_300_000, 100_000),
    (c"vddpa", 3_300_000, 515_000),
    (c"vdddig", 1_800_000, 10_000),
];

/// What the core signals with an interrupt.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Signal {
    Crash(CrashType),
    Ready,
    Handover,
    StopAck,
}

/// What the core is doing, as far as the driver knows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    /// In reset.
    Off,
    /// Out of reset, and to signal that it is ready.
    Booting,
    Running,
    /// Asked to stop, and to acknowledge that.
    Stopping,
    /// Crashed or stopped, but not in reset.
    Halted,
}

impl Phase {
    /// Returns the phase that `signal` leads to, or `None` if it means nothing now.
    fn after(self, signal: Signal) -> Option<Self> {
        match (self, signal) {
            (Phase::Booting, Signal::Ready) => Some(Phase::Running),
            (Phase::Stopping, Signal::StopAck) => Some(Phase::Halted),
            (Phase::Booting | Phase::Running | Phase::Stopping, Signal::Crash(_)) => {
                Some(Phase::Halted)
            }
            _ => None,
        }
    }
}

/// What is held on behalf of the core while it boots.
struct Resources<'bound> {
    bus: Option<interconnect::Path<'bound>>,
    mx: PmDomain<'bound>,
    cx: PmDomain<'bound>,
    vddpx: Regulator<Disabled>,
    iris: [Regulator<Disabled>; 4],
    xo: Clk,
}

impl<'bound> Resources<'bound> {
    /// Gets everything that `dev`'s node and its `iris` child refer to.
    fn get(dev: &'bound Device<Bound>) -> Result<Self> {
        let node = dev.fwnode().ok_or(ENODEV)?;
        let iris = node.get_child_by_name(c"iris").ok_or_else(|| {
            dev_err!(dev, "no iris node\n");
            EINVAL
        })?;
        if iris
            .property_match_string(c"compatible", c"qcom,wcn3620")
            .is_err()
        {
            dev_err!(dev, "only the WCN3620 is supported\n");
            return Err(EINVAL);
        }
        let [xo, rfa, pa, dig] = IRIS_SUPPLIES;

        Ok(Self {
            bus: interconnect::Path::get(dev, None)?,
            mx: PmDomain::attach_by_name(dev, c"mx")?,
            cx: PmDomain::attach_by_name(dev, c"cx")?,
            vddpx: supply(dev, node, (c"vddpx", 1_800_000, 0))?,
            iris: [
                supply(dev, &iris, xo)?,
                supply(dev, &iris, rfa)?,
                supply(dev, &iris, pa)?,
                supply(dev, &iris, dig)?,
            ],
            xo: Clk::get_from_node(&iris, c"xo")?,
        })
    }
}

/// Gets a supply from `node` and sets its voltage and, unless 0, its load.
fn supply(
    dev: &Device<Bound>,
    node: &FwNode,
    (name, microvolts, microamps): (&CStr, i32, i32),
) -> Result<Regulator<Disabled>> {
    let supply = Regulator::<Disabled>::get_from_node(dev, node, name)?;
    let voltage = Voltage::from_microvolts(microvolts);
    // A supply that the node leaves out is a dummy, which refuses this.
    if let Err(e) = supply.set_voltage(voltage, voltage) {
        dev_warn!(dev, "{name}: {microvolts} uV not set: {e:?}\n");
    }
    if microamps != 0 {
        if let Err(e) = supply.set_load(microamps) {
            dev_warn!(dev, "{name}: {microamps} uA not set: {e:?}\n");
        }
    }
    Ok(supply)
}

/// Resets the radio and sets up its crystal, through the accessors of `PMU_CFG`.
fn configure_iris(write: impl Fn(u32), read: impl Fn() -> u32) -> Result {
    let wait = |busy: u32| {
        read_poll_timeout(
            || Ok(read()),
            |cfg| cfg & busy == 0,
            Delta::from_micros(10),
            PMU_TIMEOUT,
        )
    };
    let cfg = CFG_GC_BUS_MUX_SEL_TOP | CFG_IRIS_XO_EN;

    write(0);
    write(cfg);

    write(cfg | CFG_IRIS_RESET);
    wait(CFG_IRIS_RESET_STS)?;
    write(cfg);

    write(cfg | CFG_IRIS_XO_CFG);
    wait(CFG_IRIS_XO_CFG_STS)?;
    write(CFG_IRIS_XO_EN);
    Ok(())
}

/// Returns the address and size of the segments of a 32-bit ELF image to dump after a crash: those
/// that are loaded, other than the hashes of the others.
fn dump_segments(image: &[u8]) -> Result<impl Iterator<Item = (u32, u32)> + '_> {
    const PHDR_SIZE: usize = 32;
    const FLAGS_TYPE: u32 = 7 << 24;
    const FLAGS_TYPE_HASH: u32 = 2 << 24;

    fn word(bytes: &[u8], at: usize) -> Option<u32> {
        let bytes = bytes.get(at..at + 4)?;
        Some(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    if !image.starts_with(b"\x7fELF") {
        return Err(EINVAL);
    }
    let offset = word(image, 28).ok_or(EINVAL)? as usize;
    let sizes = word(image, 42).ok_or(EINVAL)?;
    let (entry, count) = ((sizes & 0xffff) as usize, (sizes >> 16) as usize);
    if entry != PHDR_SIZE {
        return Err(EINVAL);
    }
    let headers = image
        .get(offset..)
        .and_then(|rest| rest.get(..count * PHDR_SIZE))
        .ok_or(EINVAL)?;

    Ok(headers.chunks_exact(PHDR_SIZE).filter_map(|header| {
        let (kind, flags) = (word(header, 0)?, word(header, 24)?);
        let (address, size) = (word(header, 12)?, word(header, 20)?);
        (kind == bindings::PT_LOAD && flags & FLAGS_TYPE != FLAGS_TYPE_HASH && size != 0)
            .then_some((address, size))
    }))
}

/// The remote processor's private data.
#[pin_data]
struct Wcnss<'bound> {
    dev: &'bound Device<Bound>,
    pas: qcom::Pas,
    pmu: IoMem<'bound, PMU_SIZE>,
    mem: ReservedMem<'bound>,
    /// The address at which the firmware believes the start of `mem` to be.
    reloc: Atomic<u64>,
    stop: qcom::SmemState<'bound>,
    #[pin]
    resources: Mutex<Resources<'bound>>,
    #[pin]
    phase: Mutex<Phase>,
    /// Completed, with `phase` locked, when a signal ends [`Phase::Booting`] or
    /// [`Phase::Stopping`].
    #[pin]
    answered: Completion,
}

impl Wcnss<'_> {
    /// Enters a phase that waits for the core's answer.
    fn expect_answer(&self, waiting: Phase) {
        let mut phase = self.phase.lock();
        self.answered.reinit();
        *phase = waiting;
    }

    /// Handles a signal from the core.
    fn signal(&self, rproc: &RemoteProc<'_>, signal: Signal) {
        let mut phase = self.phase.lock();
        let Some(next) = phase.after(signal) else {
            dev_dbg!(self.dev, "{signal:?} while {:?}\n", *phase);
            return;
        };
        let was = core::mem::replace(&mut *phase, next);
        if let Signal::Crash(crash) = signal {
            self.log_crash(crash);
            if was == Phase::Running {
                rproc.report_crash(crash);
                return;
            }
        }
        self.answered.complete_all();
    }

    /// Logs a crash, with the reason that the firmware left in shared memory.
    fn log_crash(&self, crash: CrashType) {
        let mut buf = [0; 128];
        match qcom::smem_string(CRASH_REASON_SMEM, &mut buf) {
            Ok(reason) if crash == CrashType::FatalError && !reason.is_empty() => {
                dev_err!(self.dev, "fatal error: {}\n", BStr::from_bytes(reason));
            }
            _ => dev_err!(self.dev, "crashed: {crash:?}\n"),
        }
    }

    /// Boots the firmware and waits until it is ready.
    fn boot(&self) -> Result {
        self.expect_answer(Phase::Booting);
        if let Err(e) = self.pas.auth_and_reset() {
            dev_err!(self.dev, "failed to authenticate the firmware: {e:?}\n");
            *self.phase.lock() = Phase::Off;
            return Err(e);
        }
        let answered = self.answered.wait_for_completion_timeout(FIRMWARE_TIMEOUT);

        let mut phase = self.phase.lock();
        if *phase == Phase::Running {
            return Ok(());
        }
        *phase = Phase::Halted;
        drop(phase);

        let _ = self.reset();
        if answered {
            return Err(EIO);
        }
        dev_err!(self.dev, "the firmware did not get ready in time\n");
        Err(ETIMEDOUT)
    }

    /// Asks the firmware to stop and waits until it did.
    fn request_stop(&self) {
        self.expect_answer(Phase::Stopping);
        match self.stop.set(true) {
            Ok(()) => {
                if !self.answered.wait_for_completion_timeout(FIRMWARE_TIMEOUT) {
                    dev_err!(self.dev, "the firmware did not stop in time\n");
                }
            }
            Err(e) => dev_err!(self.dev, "failed to ask the firmware to stop: {e:?}\n"),
        }
        *self.phase.lock() = Phase::Halted;
        let _ = self.stop.set(false);
    }

    /// Puts the core into reset.
    fn reset(&self) -> Result {
        self.pas
            .shutdown()
            .inspect_err(|e| dev_err!(self.dev, "failed to shut down: {e:?}\n"))?;
        *self.phase.lock() = Phase::Off;
        Ok(())
    }
}

impl Operations for Wcnss<'_> {
    fn load(&self, rproc: &Locked, fw: &Firmware) -> Result {
        let reloc = self
            .pas
            .load(self.dev, fw, rproc.firmware_name(), &self.mem)?;
        self.reloc.store(reloc, Relaxed);
        qcom::store_image_info(c"wcnss", &self.mem);
        Ok(())
    }

    fn register_dump_segments(&self, rproc: &Locked, fw: &Firmware) -> Result {
        for (address, size) in dump_segments(fw.data())? {
            rproc.add_dump_segment(address.into(), size as usize)?;
        }
        Ok(())
    }

    fn start(&self, _rproc: &Locked) -> Result {
        let dev = self.dev;
        let mut resources = self.resources.lock();
        let Resources {
            bus,
            mx,
            cx,
            vddpx,
            iris: [vddxo, vddrfa, vddpa, vdddig],
            xo,
        } = &mut *resources;

        let failed = |what: &'static str| {
            move |e: &Error| dev_err!(dev, "failed to turn on {what}: {e:?}\n")
        };
        // All of these are given up, the last one first, when this function returns.
        let _bus = bus
            .as_mut()
            .map(|bus| bus.vote(0, i32::MAX as u32))
            .transpose()
            .inspect_err(failed("the bus"))?;
        let _mx = mx.power_on(i32::MAX as u32).inspect_err(failed("mx"))?;
        let _cx = cx.power_on(i32::MAX as u32).inspect_err(failed("cx"))?;
        let _vddpx = vddpx.enable_scoped().inspect_err(failed("vddpx"))?;
        let _vddxo = vddxo.enable_scoped().inspect_err(failed("vddxo"))?;
        let _vddrfa = vddrfa.enable_scoped().inspect_err(failed("vddrfa"))?;
        let _vddpa = vddpa.enable_scoped().inspect_err(failed("vddpa"))?;
        let _vdddig = vdddig.enable_scoped().inspect_err(failed("vdddig"))?;
        let _xo = xo.enable_scoped().inspect_err(failed("the crystal"))?;

        let spare = self.pmu.read32(PMU_SPARE);
        self.pmu.write32(spare | SPARE_NVBIN_DLND, PMU_SPARE);
        configure_iris(
            |cfg| self.pmu.write32(cfg, PMU_CFG),
            || self.pmu.read32(PMU_CFG),
        )
        .inspect_err(|e| dev_err!(dev, "failed to set up the radio: {e:?}\n"))?;
        // Let the crystal settle.
        fsleep(Delta::from_millis(20));

        self.boot()
    }

    fn stop(&self, _rproc: &Locked) -> Result {
        let phase = *self.phase.lock();
        match phase {
            Phase::Off => return Ok(()),
            Phase::Running => self.request_stop(),
            // Crashed, or an earlier attempt got no further.
            Phase::Booting | Phase::Stopping | Phase::Halted => {}
        }
        self.reset()
    }

    fn da_to_va(&self, da: u64, len: usize) -> Option<reserved_mem::Slice<'_>> {
        let offset = da.checked_sub(self.reloc.load(Relaxed))?;
        self.mem.slice(offset.try_into().ok()?, len)
    }
}

/// The handler of one of the core's interrupts.
struct Irq<'bound> {
    wcnss: Arc<Wcnss<'bound>>,
    rproc: RemoteProc<'bound>,
    signal: Signal,
}

impl irq::ThreadedHandler for Irq<'_> {
    fn handle_threaded(&self) -> IrqReturn {
        self.wcnss.signal(&self.rproc, self.signal);
        IrqReturn::Handled
    }
}

type Subdevs<'bound> = (qcom::SysmonSubdev<'bound>, qcom::SmdSubdev<'bound>);

/// The driver's data. The interrupts are needed until the core is stopped, so they go last.
#[pin_data]
struct Driver<'bound> {
    _registration: remoteproc::Registration<'bound, Wcnss<'bound>, Subdevs<'bound>>,
    #[pin]
    _wdog: ThreadedRegistration<'bound, Irq<'bound>>,
    #[pin]
    _fatal: ThreadedRegistration<'bound, Irq<'bound>>,
    #[pin]
    _ready: ThreadedRegistration<'bound, Irq<'bound>>,
    #[pin]
    _handover: ThreadedRegistration<'bound, Irq<'bound>>,
    #[pin]
    _stop_ack: ThreadedRegistration<'bound, Irq<'bound>>,
}

struct WcnssDriver;

kernel::of_device_table!(
    OF_TABLE,
    <WcnssDriver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c"qcom,pronto-v3-pil"), ())]
);

impl platform::Driver for WcnssDriver {
    type IdInfo = ();
    type Data<'bound> = Driver<'bound>;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pin_init::pin_init_scope(move || {
            let pdev: &'bound platform::Device<Bound> = pdev;
            let dev: &'bound Device<Bound> = pdev.as_ref();
            let pas = qcom::Pas::get(dev, PAS_ID)?;
            let firmware = dev
                .fwnode()
                .ok_or(ENODEV)?
                .property_read::<CString>(c"firmware-name")
                .optional();

            let mut rproc = Unregistered::<Wcnss<'bound>>::new(
                dev,
                dev.name(),
                firmware.as_deref().unwrap_or(DEFAULT_FIRMWARE),
            )?;
            rproc.set_elf_info(ElfClass::Elf32, bindings::EM_NONE as u16)?;

            let mem = ReservedMem::map(dev, 0)?;
            let wcnss = Arc::pin_init(
                try_pin_init!(Wcnss {
                    dev,
                    pas,
                    pmu: pdev.io_request_by_name(c"pmu").ok_or(ENODEV)?.iomap_sized()?,
                    reloc: Atomic::new(mem.phys()),
                    mem,
                    stop: qcom::SmemState::get(dev, c"stop")?,
                    resources <- new_mutex!(Resources::get(dev)?),
                    phase <- new_mutex!(Phase::Off),
                    answered <- Completion::new(),
                }),
                GFP_KERNEL,
            )?;

            // SAFETY: Both are dropped on an error below, and by the registration otherwise.
            let subdevs = unsafe {
                let smd = qcom::SmdSubdev::add(&mut rproc)?;
                (
                    qcom::SysmonSubdev::add(&mut rproc, c"wcnss", SSCTL_ID)?,
                    smd,
                )
            };

            let irq = {
                let (wcnss, rproc) = (wcnss.clone(), rproc.get());
                move |name: &'static CStr, signal| {
                    let handler = Irq {
                        wcnss: wcnss.clone(),
                        rproc: rproc.clone(),
                        signal,
                    };
                    // SAFETY: The registration is stored in the driver's data, which is dropped
                    // when the driver is unbound.
                    unsafe {
                        pdev.request_threaded_irq_by_name(
                            irq::Flags::TRIGGER_RISING | irq::Flags::ONESHOT,
                            name,
                            c"wcnss",
                            Ok(handler),
                        )
                    }
                }
            };

            Ok(try_pin_init!(Driver {
                _wdog <- irq(c"wdog", Signal::Crash(CrashType::Watchdog)),
                _fatal <- irq(c"fatal", Signal::Crash(CrashType::FatalError)),
                _ready <- irq(c"ready", Signal::Ready),
                _handover <- irq(c"handover", Signal::Handover),
                _stop_ack <- irq(c"stop-ack", Signal::StopAck),
                // SAFETY: The registration is stored in the driver's data, which is dropped when
                // the driver is unbound.
                _registration: unsafe {
                    remoteproc::Registration::new(rproc, subdevs, wcnss)
                }?,
            }))
        })
    }
}

kernel::module_platform_driver! {
    type: WcnssDriver,
    name: "qcom-wcnss-pil",
    authors: ["Zac"],
    description: "Qualcomm peripheral image loader for the wireless subsystem",
    license: "GPL",
}

#[kunit_tests(qcom_wcnss_pil)]
mod tests {
    use super::*;
    use core::cell::{
        Cell,
        RefCell, //
    };

    const CRASHES: [Signal; 2] = [
        Signal::Crash(CrashType::Watchdog),
        Signal::Crash(CrashType::FatalError),
    ];

    #[test]
    fn signals_only_count_when_expected() {
        assert_eq!(Phase::Booting.after(Signal::Ready), Some(Phase::Running));
        assert_eq!(Phase::Stopping.after(Signal::StopAck), Some(Phase::Halted));
        for phase in [Phase::Off, Phase::Running, Phase::Stopping, Phase::Halted] {
            assert_eq!(phase.after(Signal::Ready), None);
        }
        for phase in [Phase::Off, Phase::Booting, Phase::Running, Phase::Halted] {
            assert_eq!(phase.after(Signal::StopAck), None);
        }
        for phase in [Phase::Off, Phase::Booting, Phase::Running, Phase::Stopping] {
            assert_eq!(phase.after(Signal::Handover), None);
        }
    }

    #[test]
    fn crashes_count_once_and_only_out_of_reset() {
        for crash in CRASHES {
            for phase in [Phase::Booting, Phase::Running, Phase::Stopping] {
                assert_eq!(phase.after(crash), Some(Phase::Halted));
            }
            assert_eq!(Phase::Halted.after(crash), None);
            assert_eq!(Phase::Off.after(crash), None);
        }
    }

    /// Runs [`configure_iris`] on a PMU that reports `stuck` for ever and everything else as busy
    /// for three reads. Returns the result and the values written.
    fn run_iris(stuck: u32) -> (Result, KVec<u32>) {
        let written = RefCell::new(KVec::new());
        let last = Cell::new(0);
        let reads = Cell::new(0);
        let result = configure_iris(
            |cfg| {
                last.set(cfg);
                reads.set(0);
                let _ = written.borrow_mut().push(cfg, GFP_KERNEL);
            },
            || {
                reads.set(reads.get() + 1);
                let mut cfg = last.get();
                for (request, busy) in [
                    (CFG_IRIS_RESET, CFG_IRIS_RESET_STS),
                    (CFG_IRIS_XO_CFG, CFG_IRIS_XO_CFG_STS),
                ] {
                    if cfg & request != 0 && (reads.get() <= 3 || stuck == busy) {
                        cfg |= busy;
                    }
                }
                cfg
            },
        );
        (result, written.into_inner())
    }

    #[test]
    fn iris_setup_waits_for_each_step() {
        let (result, written) = run_iris(0);
        assert!(result.is_ok());
        assert_eq!(&written[..], &[0, 0x30, 0xb0, 0x30, 0x38, 0x10]);
    }

    #[test]
    fn iris_setup_gives_up() {
        let (result, written) = run_iris(CFG_IRIS_RESET_STS);
        assert_eq!(result, Err(ETIMEDOUT));
        assert_eq!(&written[..], &[0, 0x30, 0xb0]);
        let (result, written) = run_iris(CFG_IRIS_XO_CFG_STS);
        assert_eq!(result, Err(ETIMEDOUT));
        assert_eq!(&written[..], &[0, 0x30, 0xb0, 0x30, 0x38]);
    }

    /// Builds an ELF file with the given type, address, size and flags for each segment.
    fn elf(segments: &[[u32; 4]]) -> Result<KVec<u8>> {
        let mut image = KVec::from_elem(0u8, 52, GFP_KERNEL)?;
        image[..4].copy_from_slice(b"\x7fELF");
        image[28] = 52;
        image[42] = 32;
        image[44] = segments.len() as u8;
        for [kind, address, size, flags] in segments {
            for word in [*kind, 0, 0, *address, 0, *size, *flags, 0] {
                image.extend_from_slice(&word.to_le_bytes(), GFP_KERNEL)?;
            }
        }
        Ok(image)
    }

    #[test]
    fn dumps_loaded_segments_but_not_hashes() -> Result {
        let image = elf(&[
            [0, 0, 468, 0],
            [0, 0x8dbf_1000, 0x2000, 2 << 24],
            [1, 0x8d60_0000, 0x3510, 7],
            [1, 0x8d70_0000, 0, 7],
            [1, 0x8d80_0000, 0x1000, 2 << 24],
            [1, 0x8d90_0000, 0x10, 1 << 27],
        ])?;
        let mut segments = dump_segments(&image)?;
        assert_eq!(segments.next(), Some((0x8d60_0000, 0x3510)));
        assert_eq!(segments.next(), Some((0x8d90_0000, 0x10)));
        assert_eq!(segments.next(), None);
        Ok(())
    }

    #[test]
    fn refuses_images_with_headers_outside() -> Result {
        let image = elf(&[[1, 0, 16, 0], [1, 16, 16, 0]])?;
        for len in 0..image.len() {
            assert!(dump_segments(&image[..len]).is_err());
        }
        assert!(dump_segments(&image).is_ok());

        let mut many = elf(&[[1, 0, 16, 0]])?;
        many[44..46].fill(0xff);
        assert!(dump_segments(&many).is_err());
        let mut far = elf(&[[1, 0, 16, 0]])?;
        far[28..32].fill(0xff);
        assert!(dump_segments(&far).is_err());
        let mut wide = elf(&[[1, 0, 16, 0]])?;
        wide[42] = 56;
        assert!(dump_segments(&wide).is_err());
        Ok(())
    }
}
