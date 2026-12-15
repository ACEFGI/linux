// SPDX-License-Identifier: GPL-2.0-only

//! Vibration motor (ERM) driver for the haptics block of Qualcomm PMICs of the PMI8998 and PM660
//! generation.
//!
//! The motor is an input device with force feedback rumble effects. The block drives it with a
//! constant voltage, VMAX, from the moment an effect starts until it ends:
//!
//! - The magnitude sets the voltage. `qcom,vmax-millivolt` is the motor's rated voltage; the
//!   voltage never exceeds it, whatever the magnitude.
//! - The block's overdrive (twice VMAX) and reverse braking are off. The vendor's documents
//!   disagree on whether its strongest brake is VMAX or twice that.
//! - An effect ends on time, when it is stopped, when the device is closed, and when the driver is
//!   unbound, the system sleeps or it shuts down. The motor also stops if it runs for
//!   [`LONGEST_RUN`], and then stays off until the effects playing have ended.
//! - A short circuit that persists turns the motor off until the driver is bound again.
//!
//! The registers are accessed in atomic context, so that stopping the motor depends on nothing but
//! the timer that ends the effect.
//!
//! Register layout and sequences from drivers/input/misc/qti-haptics.c and
//! drivers/leds/leds-qpnp-haptics.c of Qualcomm's msm-4.14 kernel:
//! Copyright (c) 2014-2021, The Linux Foundation. All rights reserved.
//!
//! Replaces qcom-spmi-haptics.c, which is where the input device and the scale of the magnitudes
//! come from:
//! Copyright (c) 2021, Caleb Connolly <caleb@connolly.tech>

use kernel::{
    bits::{
        bit_u8,
        genmask_u8, //
    },
    device::{
        Bound,
        Core,
        Device, //
    },
    impl_has_hr_timer,
    input::{
        Rumble,
        RumbleDevice, //
    },
    irq::{
        self,
        IrqReturn, //
    },
    new_spinlock_irq,
    of,
    platform,
    prelude::*,
    regmap::Regmap,
    sync::{
        aref::ARef,
        lock::spinlock::SpinLockIrq,
        Arc,
        ArcBorrow, //
    },
    time::{
        hrtimer::{
            ArcHrTimerHandle,
            HrTimer,
            HrTimerCallback,
            HrTimerCallbackContext,
            HrTimerPointer,
            HrTimerRestart,
            RelativeMode, //
        },
        Delta,
        Instant,
        Monotonic, //
    }, //
};

const STATUS1: u8 = 0x0a;
const STATUS1_SHORT: u8 = bit_u8(3);
const EN_CTL1: u8 = 0x46;
const EN_CTL1_ENABLE: u8 = bit_u8(7);
const EN_CTL2: u8 = 0x48;
const EN_CTL2_BRAKE: u8 = bit_u8(0);
const EN_CTL3: u8 = 0x4a;
/// The H-bridge, the PWM and the DAC that feed it, and the current limit. All but the zero crossing
/// hysteresis, as the vendor's driver sets it for every actuator.
const EN_CTL3_DRIVE: u8 = 0xfd;
const AUTO_RES_CTRL: u8 = 0x4b;
const AUTO_RES_CTRL_ENABLE: u8 = bit_u8(7);
const CFG1: u8 = 0x4c;
const CFG1_ERM: u8 = bit_u8(0);
const SEL: u8 = 0x4e;
/// The drive source, 0 for VMAX, and whether the external pin triggers it.
const SEL_SOURCE: u8 = genmask_u8(4..=5) | bit_u8(0);
const VMAX: u8 = 0x51;
const VMAX_OVERDRIVE: u8 = bit_u8(6);
const VMAX_VOLTAGE: u8 = genmask_u8(1..=5);
const VMAX_SHIFT: u32 = 1;
const ILIM: u8 = 0x52;
/// The current limit: 400 mA if neither bit is set; bit 0 is 800 mA, bit 1 is 1 A.
const ILIM_SELECT: u8 = genmask_u8(0..=1);
const SHORT_DEBOUNCE: u8 = 0x53;
const SHORT_DEBOUNCE_CYCLES: u8 = genmask_u8(0..=2);
const SHORT_DEBOUNCE_8_CYCLES: u8 = 1;
const RATE_LOW: u8 = 0x54;
const RATE_HIGH: u8 = 0x55;
const RATE_STEP_US: u32 = 5;
const RATE_MAX: u32 = 0xfff;
const SHORT_CLEAR: u8 = 0x59;
const PLAY: u8 = 0x70;
const PLAY_START: u8 = bit_u8(7);

/// The unit of the voltage in [`VMAX`], and its largest value.
const VOLTAGE_STEP_MV: u32 = 116;
const VOLTAGE_MAX: u32 = 31;

/// The strong magnitude that drives the motor with its rated voltage; more has no effect. Userspace
/// relies on this scale.
const FULL_MAGNITUDE: u32 = 100 << 8;

/// The motor never runs longer than this at once.
const LONGEST_RUN: Delta = Delta::from_secs(15);
/// When to try again if stopping the motor failed.
const STOP_RETRY: Delta = Delta::from_millis(20);

/// A short circuit persists if it is detected more often than this, each time within
/// [`SHORT_WINDOW_MS`] of the last.
const SHORTS_TOLERATED: u32 = 5;
const SHORT_WINDOW_MS: i64 = 1000;

/// The value of the voltage field for a magnitude: 0 to stop, otherwise the step closest to the
/// voltage asked for, but never above `rated_mv`.
fn voltage_for(rated_mv: u32, strong: u16, weak: u16) -> u8 {
    let magnitude = match strong {
        0 => u32::from(weak) / 4,
        _ => u32::from(strong),
    };
    if magnitude == 0 {
        return 0;
    }
    let rated_mv = rated_mv.min(VOLTAGE_MAX * VOLTAGE_STEP_MV);
    let range = rated_mv.saturating_sub(VOLTAGE_STEP_MV);
    let mv = VOLTAGE_STEP_MV + range * magnitude.min(FULL_MAGNITUDE) / FULL_MAGNITUDE;
    let closest = (mv + VOLTAGE_STEP_MV / 2) / VOLTAGE_STEP_MV;
    closest.min(rated_mv / VOLTAGE_STEP_MV) as u8
}

/// The registers of the haptics block, by their offset in it.
trait Registers {
    fn read(&self, offset: u8) -> Result<u8>;
    fn write(&self, offset: u8, value: u8) -> Result;

    /// Sets the bits in `mask` to those of `value`.
    fn update(&self, offset: u8, mask: u8, value: u8) -> Result {
        let old = self.read(offset)?;
        self.write(offset, old & !mask | value & mask)
    }
}

/// The haptics block at `base` in the PMIC.
struct Block {
    map: Regmap,
    base: u32,
}

impl Registers for Block {
    fn read(&self, offset: u8) -> Result<u8> {
        self.map
            .read(self.base + u32::from(offset))
            .map(|v| v as u8)
    }

    fn write(&self, offset: u8, value: u8) -> Result {
        self.map.write(self.base + u32::from(offset), value.into())
    }
}

/// The motor, and whether it may run.
struct Motor<R: Registers> {
    registers: R,
    rated_mv: u32,
    /// The voltage field the motor is driven with, 0 if it is off.
    voltage: u8,
    /// Effects are playing.
    wanted: bool,
    /// It was stopped early and stays off until the effects playing have ended.
    held: bool,
    /// The system sleeps or the driver goes away.
    asleep: bool,
    /// A short circuit persisted.
    shorted: bool,
    shorts: u32,
    last_short_ms: Option<i64>,
}

impl<R: Registers> Motor<R> {
    /// Stops the motor and sets the block up to drive an ERM with a constant voltage.
    fn new(registers: R, rated_mv: u32, rate_us: u32) -> Result<Self> {
        if rated_mv < VOLTAGE_STEP_MV {
            return Err(EINVAL);
        }
        let rate = (rate_us / RATE_STEP_US).min(RATE_MAX);
        let r = &registers;
        r.write(PLAY, 0)?;
        r.write(EN_CTL1, 0)?;
        r.update(CFG1, CFG1_ERM, CFG1_ERM)?;
        r.update(ILIM, ILIM_SELECT, 0)?;
        r.update(
            SHORT_DEBOUNCE,
            SHORT_DEBOUNCE_CYCLES,
            SHORT_DEBOUNCE_8_CYCLES,
        )?;
        r.write(EN_CTL3, EN_CTL3_DRIVE)?;
        r.write(RATE_LOW, rate as u8)?;
        r.write(RATE_HIGH, (rate >> 8) as u8)?;
        r.update(AUTO_RES_CTRL, AUTO_RES_CTRL_ENABLE, 0)?;
        r.update(EN_CTL2, EN_CTL2_BRAKE, 0)?;
        r.update(SEL, SEL_SOURCE, 0)?;
        r.update(VMAX, VMAX_OVERDRIVE | VMAX_VOLTAGE, 1 << VMAX_SHIFT)?;
        Ok(Self {
            registers,
            rated_mv,
            voltage: 0,
            wanted: false,
            held: false,
            asleep: false,
            shorted: false,
            shorts: 0,
            last_short_ms: None,
        })
    }

    fn running(&self) -> bool {
        self.voltage != 0
    }

    /// Drives the motor as effects ask for, if it may run.
    fn play(&mut self, strong: u16, weak: u16) -> Result {
        let voltage = voltage_for(self.rated_mv, strong, weak);
        self.wanted = voltage != 0;
        if !self.wanted {
            self.held = false;
            return self.stop();
        }
        if self.asleep {
            self.held = true;
        }
        if self.held || self.shorted || voltage == self.voltage {
            return Ok(());
        }
        self.drive(voltage).inspect_err(|_| {
            let _ = self.halt();
        })
    }

    fn drive(&mut self, voltage: u8) -> Result {
        let started = self.running();
        self.voltage = voltage;
        self.registers.update(
            VMAX,
            VMAX_OVERDRIVE | VMAX_VOLTAGE,
            voltage << VMAX_SHIFT & VMAX_VOLTAGE,
        )?;
        if !started {
            self.registers.write(EN_CTL1, EN_CTL1_ENABLE)?;
            self.registers.write(PLAY, PLAY_START)?;
        }
        Ok(())
    }

    /// Stops the motor, by both of the ways there are in case one fails.
    fn stop(&mut self) -> Result {
        if !self.running() {
            return Ok(());
        }
        let play = self.registers.write(PLAY, 0);
        let enable = self.registers.write(EN_CTL1, 0);
        play.and(enable)?;
        self.voltage = 0;
        Ok(())
    }

    /// Stops the motor, also if effects are still playing.
    fn halt(&mut self) -> Result {
        self.held = self.wanted;
        self.stop()
    }

    /// Stops the motor for system sleep.
    fn sleep(&mut self) -> Result {
        self.asleep = true;
        self.halt()
    }

    fn wake(&mut self) {
        self.asleep = false;
    }

    /// Handles the short circuit interrupt at time `now_ms`. Returns whether it turned the motor
    /// off for good.
    fn short(&mut self, now_ms: i64) -> Result<bool> {
        let status = self.registers.read(STATUS1).inspect_err(|_| {
            let _ = self.halt();
        })?;
        // The interrupt also reports the end of a short circuit.
        if status & STATUS1_SHORT == 0 || self.shorted {
            return Ok(false);
        }
        self.shorts = match self.last_short_ms {
            Some(last) if now_ms - last <= SHORT_WINDOW_MS => self.shorts + 1,
            _ => 0,
        };
        self.last_short_ms = Some(now_ms);
        if self.shorts > SHORTS_TOLERATED {
            self.shorted = true;
            self.halt()?;
            return Ok(true);
        }
        self.registers.write(SHORT_CLEAR, 1)?;
        Ok(false)
    }
}

/// What the effects, the interrupt and the timer share.
#[pin_data]
struct Haptics {
    dev: ARef<Device>,
    bound_at: Instant<Monotonic>,
    #[pin]
    motor: SpinLockIrq<Motor<Block>>,
    /// Stops the motor after [`LONGEST_RUN`].
    #[pin]
    limit: HrTimer<Self>,
}

impl_has_hr_timer! {
    impl HasHrTimer<Self> for Haptics {
        mode: RelativeMode<Monotonic>, field: self.limit
    }
}

impl Haptics {
    /// Stops the motor with `stop`, and tries again if that fails.
    fn insist(&self, stop: fn(&mut Motor<Block>) -> Result) -> Result {
        let mut motor = self.motor.lock();
        stop(&mut motor)
            .or_else(|_| stop(&mut motor))
            .or_else(|_| stop(&mut motor))
            .inspect_err(|e| dev_err!(self.dev, "cannot stop the motor: {:?}\n", e))
    }
}

impl HrTimerCallback for Haptics {
    type Pointer<'a> = Arc<Self>;

    fn run(
        this: ArcBorrow<'_, Self>,
        mut timer: HrTimerCallbackContext<'_, Self>,
    ) -> HrTimerRestart {
        match this.motor.lock().halt() {
            Ok(()) => HrTimerRestart::NoRestart,
            Err(_) => {
                timer.forward_now(STOP_RETRY);
                HrTimerRestart::Restart
            }
        }
    }
}

/// Plays the effects of the input device.
#[pin_data]
struct Effects {
    haptics: Arc<Haptics>,
    /// The running [`Haptics::limit`]. The timer takes only the motor's lock, so dropping this,
    /// which waits for it, is allowed with this lock held.
    #[pin]
    limit: SpinLockIrq<Option<ArcHrTimerHandle<Haptics>>>,
}

impl Rumble for Effects {
    fn play(&self, strong: u16, weak: u16) {
        let mut motor = self.haptics.motor.lock();
        let before = motor.running();
        let result = motor.play(strong, weak);
        let after = motor.running();
        drop(motor);

        let mut limit = self.limit.lock();
        let next = match (before, after) {
            _ if result.is_err() && after => STOP_RETRY,
            (false, true) => LONGEST_RUN,
            (_, false) => {
                *limit = None;
                return;
            }
            (true, true) => return,
        };
        *limit = None;
        *limit = Some(self.haptics.clone().start(next));
    }

    fn close(&self) {
        let _ = self.haptics.insist(Motor::halt);
    }
}

/// The short circuit interrupt.
struct Short {
    haptics: Arc<Haptics>,
}

impl irq::ThreadedHandler for Short {
    fn handle_threaded(&self) -> IrqReturn {
        let haptics = &self.haptics;
        let now_ms = haptics.bound_at.elapsed().as_millis();
        let result = haptics.motor.lock().short(now_ms);
        match result {
            Ok(false) => {}
            Ok(true) => dev_crit!(haptics.dev, "short circuit persists, motor turned off\n"),
            Err(e) => dev_err!(haptics.dev, "short circuit interrupt: {:?}\n", e),
        }
        IrqReturn::Handled
    }
}

/// The driver data. The input device goes first, so that the interrupt is there while it plays.
#[pin_data]
struct Bindings<'bound> {
    haptics: Arc<Haptics>,
    #[pin]
    input: RumbleDevice<'bound, Effects>,
    #[pin]
    short: irq::ThreadedRegistration<'bound, Short>,
}

struct HapticsDriver;

kernel::of_device_table!(
    OF_TABLE,
    <HapticsDriver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c"qcom,pmi8998-haptics"), ())]
);

/// Reads the properties of `dev` and sets the block up.
fn set_up(dev: &Device<Bound>) -> Result<Motor<Block>> {
    const ACTUATOR_ERM: u32 = 1;
    const PLAY_MODE_BUFFER: u32 = 1;

    let node = dev.fwnode().ok_or(ENODEV)?;
    let base: u32 = node.property_read(c"reg").required_by(dev)?;
    // Without the motor's rating there is no safe voltage.
    let rated_mv: u32 = node
        .property_read(c"qcom,vmax-millivolt")
        .required_by(dev)?;
    let rate_us: u32 = node
        .property_read(c"qcom,wave-play-rate-us")
        .required_by(dev)?;
    if node.property_read::<u32>(c"qcom,actuator-type").or(0) != ACTUATOR_ERM {
        dev_err!(dev, "only ERM motors are supported\n");
        return Err(EINVAL);
    }
    // Either of these modes plays a rumble effect as a constant voltage.
    if node
        .property_read::<u32>(c"qcom,play-mode")
        .or(PLAY_MODE_BUFFER)
        > PLAY_MODE_BUFFER
    {
        dev_err!(dev, "external waveforms are not supported\n");
        return Err(EINVAL);
    }

    // SAFETY: The parent is the PMIC, whose driver creates its register map with devres and then
    // populates its children with devres, so it removes them before the map. The driver data holds
    // the only references to the map and is dropped when the driver is unbound.
    let map = unsafe { Regmap::of_parent(dev)? };
    if map.might_sleep() {
        dev_err!(dev, "the register map must work in atomic context\n");
        return Err(EINVAL);
    }
    Motor::new(Block { map, base }, rated_mv, rate_us)
}

impl platform::Driver for HapticsDriver {
    type IdInfo = ();
    type Data<'bound> = Bindings<'bound>;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pin_init::pin_init_scope(move || {
            let dev: &'bound Device<Bound> = pdev.as_ref();
            let motor = set_up(dev)?;
            let haptics = Arc::pin_init(
                pin_init!(Haptics {
                    dev: dev.into(),
                    bound_at: Instant::now(),
                    motor <- new_spinlock_irq!(motor),
                    limit <- HrTimer::new(),
                }),
                GFP_KERNEL,
            )?;
            let for_short = haptics.clone();
            let for_effects = haptics.clone();
            Ok(try_pin_init!(Bindings {
                haptics,
                // SAFETY: `short` is stored in the driver data and dropped when the driver is
                // unbound; it is never forgotten.
                short <- unsafe {
                    pdev.request_threaded_irq_by_name(
                        irq::Flags::ONESHOT,
                        c"short",
                        c"haptics-short",
                        Ok(Short { haptics: for_short }),
                    )
                },
                // SAFETY: `input` is stored in the driver data and dropped when the driver is
                // unbound; it is never forgotten.
                input <- unsafe {
                    RumbleDevice::register(
                        dev,
                        c"spmi_haptics",
                        pin_init!(Effects {
                            haptics: for_effects,
                            limit <- new_spinlock_irq!(None),
                        }),
                    )
                },
            }))
        })
    }

    fn unbind<'bound>(_pdev: &'bound platform::Device<Core<'_>>, this: Pin<&Bindings<'bound>>) {
        let _ = this.haptics.insist(Motor::sleep);
    }

    fn shutdown<'bound>(_pdev: &'bound platform::Device<Core<'_>>, this: Pin<&Bindings<'bound>>) {
        let _ = this.haptics.insist(Motor::sleep);
    }

    fn suspend<'bound>(
        _pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Bindings<'bound>>,
    ) -> Result {
        this.haptics.insist(Motor::sleep).inspect_err(|_| {
            this.haptics.motor.lock().wake();
        })
    }

    fn resume<'bound>(
        _pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Bindings<'bound>>,
    ) -> Result {
        this.haptics.motor.lock().wake();
        Ok(())
    }
}

kernel::module_platform_driver! {
    type: HapticsDriver,
    name: "qcom_spmi_haptics",
    authors: ["Zac"],
    description: "Vibration motor driver for the haptics block of Qualcomm PMICs",
    license: "GPL",
}

#[kunit_tests(qcom_spmi_haptics)]
mod tests {
    use super::*;
    use core::cell::{
        Cell,
        RefCell, //
    };

    const RATED_MV: u32 = 3200;
    const RATE_US: u32 = 10_000;
    /// 27 steps of 116 mV are 3132 mV, the most that is not above 3200 mV.
    const RATED_VOLTAGE: u8 = 27;

    /// Registers in memory that record the writes and can fail.
    struct Fake {
        values: RefCell<[u8; 256]>,
        writes: RefCell<KVec<(u8, u8)>>,
        fail_at: Cell<Option<u8>>,
    }

    impl Registers for &Fake {
        fn read(&self, offset: u8) -> Result<u8> {
            Ok(self.values.borrow()[usize::from(offset)])
        }

        fn write(&self, offset: u8, value: u8) -> Result {
            self.writes.borrow_mut().push((offset, value), GFP_KERNEL)?;
            if self.fail_at.get() == Some(offset) {
                return Err(EIO);
            }
            self.values.borrow_mut()[usize::from(offset)] = value;
            Ok(())
        }
    }

    impl Fake {
        /// Registers that all read `value`.
        fn new(value: u8) -> Self {
            Self {
                values: RefCell::new([value; 256]),
                writes: RefCell::new(KVec::new()),
                fail_at: Cell::new(None),
            }
        }

        fn motor(&self) -> Result<Motor<&Self>> {
            let motor = Motor::new(self, RATED_MV, RATE_US)?;
            self.writes.borrow_mut().clear();
            Ok(motor)
        }

        fn get(&self, offset: u8) -> u8 {
            self.values.borrow()[usize::from(offset)]
        }

        /// Whether the registers say that the motor is off.
        fn off(&self) -> bool {
            self.get(PLAY) == 0 && self.get(EN_CTL1) == 0
        }

        /// Takes the writes recorded and returns whether they are `expected`.
        fn wrote(&self, expected: &[(u8, u8)]) -> bool {
            let mut writes = self.writes.borrow_mut();
            let same = writes[..] == *expected;
            writes.clear();
            same
        }
    }

    #[test]
    fn voltage_is_never_above_the_rating() {
        for rated_mv in [116, 231, 232, 1800, 3131, 3132, 3200, 3596, 5000, u32::MAX] {
            for magnitude in 0..=u16::MAX {
                for voltage in [
                    voltage_for(rated_mv, magnitude, 0),
                    voltage_for(rated_mv, 0, magnitude),
                ] {
                    assert!(u32::from(voltage) * VOLTAGE_STEP_MV <= rated_mv);
                    assert!(u32::from(voltage) <= VOLTAGE_MAX);
                }
            }
        }
    }

    #[test]
    fn voltage_follows_the_magnitude() {
        assert_eq!(voltage_for(RATED_MV, 0, 0), 0);
        assert_eq!(voltage_for(RATED_MV, 1, 0), 1);
        assert_eq!(voltage_for(RATED_MV, 50 << 8, 0), 14);
        assert_eq!(voltage_for(RATED_MV, 100 << 8, 0), RATED_VOLTAGE);
        assert_eq!(voltage_for(RATED_MV, u16::MAX, u16::MAX), RATED_VOLTAGE);
        assert_eq!(voltage_for(RATED_MV, 0, 3), 0);
        assert_eq!(voltage_for(RATED_MV, 0, u16::MAX), 18);
        let mut last = 0;
        for magnitude in 0..=u16::MAX {
            let voltage = voltage_for(RATED_MV, magnitude, 0);
            assert!(voltage >= last);
            last = voltage;
        }
    }

    #[test]
    fn set_up_stops_first_and_keeps_other_bits() -> Result {
        let fake = Fake::new(0xff);
        Motor::new(&fake, RATED_MV, RATE_US)?;
        assert!(fake.wrote(&[
            (PLAY, 0),
            (EN_CTL1, 0),
            (CFG1, 0xff),
            (ILIM, 0xfc),
            (SHORT_DEBOUNCE, 0xf9),
            (EN_CTL3, 0xfd),
            (RATE_LOW, 0xd0),
            (RATE_HIGH, 0x07),
            (AUTO_RES_CTRL, 0x7f),
            (EN_CTL2, 0xfe),
            (SEL, 0xce),
            (VMAX, 0x83),
        ]));
        assert!(Motor::new(&fake, VOLTAGE_STEP_MV - 1, RATE_US).is_err());
        Ok(())
    }

    #[test]
    fn an_effect_starts_changes_and_stops() -> Result {
        let fake = Fake::new(0);
        let mut motor = fake.motor()?;
        motor.play(0x100, 0)?;
        assert!(fake.wrote(&[(VMAX, 1 << 1), (EN_CTL1, 0x80), (PLAY, 0x80)]));
        motor.play(0x100, 0)?;
        assert!(fake.wrote(&[]));
        motor.play(u16::MAX, 0)?;
        assert!(fake.wrote(&[(VMAX, RATED_VOLTAGE << 1)]));
        motor.play(0, 0)?;
        assert!(fake.wrote(&[(PLAY, 0), (EN_CTL1, 0)]));
        motor.play(0, 0)?;
        assert!(fake.wrote(&[]));
        Ok(())
    }

    #[test]
    fn halted_motor_waits_for_the_effects_to_end() -> Result {
        let fake = Fake::new(0);
        let mut motor = fake.motor()?;
        motor.play(u16::MAX, 0)?;
        motor.halt()?;
        assert!(fake.off());
        motor.play(0x1000, 0)?;
        assert!(fake.off());
        motor.play(0, 0)?;
        motor.play(0x1000, 0)?;
        assert!(!fake.off());
        motor.play(0, 0)?;
        motor.halt()?;
        motor.play(0x1000, 0)?;
        assert!(!fake.off());
        Ok(())
    }

    #[test]
    fn sleeping_motor_does_not_start() -> Result {
        let fake = Fake::new(0);
        let mut motor = fake.motor()?;
        motor.play(u16::MAX, 0)?;
        motor.sleep()?;
        assert!(fake.off());
        motor.play(0, 0)?;
        motor.play(u16::MAX, 0)?;
        assert!(fake.off());
        motor.wake();
        motor.play(0x1000, 0)?;
        assert!(fake.off());
        motor.play(0, 0)?;
        motor.play(0x1000, 0)?;
        assert!(!fake.off());
        Ok(())
    }

    #[test]
    fn a_failed_start_stops() -> Result {
        let fake = Fake::new(0);
        for offset in [VMAX, EN_CTL1, PLAY] {
            let mut motor = fake.motor()?;
            fake.fail_at.set(Some(offset));
            assert!(motor.play(u16::MAX, 0).is_err());
            fake.fail_at.set(None);
            motor.halt()?;
            assert!(fake.off() && !motor.running());
        }
        Ok(())
    }

    #[test]
    fn a_failed_stop_does_both_and_can_be_repeated() -> Result {
        for offset in [PLAY, EN_CTL1] {
            let fake = Fake::new(0);
            let mut motor = fake.motor()?;
            motor.play(u16::MAX, 0)?;
            fake.wrote(&[]);
            fake.fail_at.set(Some(offset));
            assert!(motor.play(0, 0).is_err());
            assert!(fake.wrote(&[(PLAY, 0), (EN_CTL1, 0)]));
            assert!(motor.running());
            fake.fail_at.set(None);
            motor.halt()?;
            assert!(fake.off() && !motor.running());
            motor.play(u16::MAX, 0)?;
            assert!(!fake.off());
        }
        Ok(())
    }

    #[test]
    fn a_persistent_short_turns_the_motor_off() -> Result {
        let fake = Fake::new(0);
        let mut motor = fake.motor()?;
        motor.play(u16::MAX, 0)?;
        fake.wrote(&[]);
        for n in 0..=SHORTS_TOLERATED {
            fake.values.borrow_mut()[usize::from(STATUS1)] = STATUS1_SHORT;
            assert!(!motor.short(i64::from(n) * 100)?);
            assert!(fake.wrote(&[(SHORT_CLEAR, 1)]));
            fake.values.borrow_mut()[usize::from(STATUS1)] = 0;
            assert!(!motor.short(i64::from(n) * 100 + 1)?);
            assert!(fake.wrote(&[]));
            assert!(!fake.off());
        }
        fake.values.borrow_mut()[usize::from(STATUS1)] = STATUS1_SHORT;
        assert!(motor.short(600)?);
        assert!(fake.off());
        motor.play(0, 0)?;
        motor.play(u16::MAX, 0)?;
        assert!(fake.off());
        Ok(())
    }

    #[test]
    fn rare_shorts_are_tolerated() -> Result {
        let fake = Fake::new(0);
        let mut motor = fake.motor()?;
        motor.play(u16::MAX, 0)?;
        fake.values.borrow_mut()[usize::from(STATUS1)] = STATUS1_SHORT;
        for n in 0..20 {
            assert!(!motor.short(n * (SHORT_WINDOW_MS + 1))?);
        }
        assert!(!fake.off());
        Ok(())
    }
}
