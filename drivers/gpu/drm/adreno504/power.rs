// SPDX-License-Identifier: GPL-2.0

//! The order in which the GPU gets its power, and gives it up.

/// What the GPU needs to run, in the order in which it is switched on.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Part {
    /// The voltage of the rail that the GPU shares with the rest of the chip.
    Voltage,
    /// The bandwidth to memory.
    Memory,
    /// The switch of the GPU's core.
    Core,
    /// The clocks, at the one speed that the GPU has.
    Clocks,
}

const PARTS: [Part; 4] = [Part::Voltage, Part::Memory, Part::Core, Part::Clocks];

/// The parts, and the GPU itself.
pub(crate) trait Hardware {
    type Error;

    fn switch_on(&mut self, part: Part) -> Result<(), Self::Error>;
    fn switch_off(&mut self, part: Part);

    /// Makes sure that the GPU does nothing and that its traffic to memory has ended.
    fn quiesce(&mut self) -> Result<(), Self::Error>;
}

/// Switches everything on, or nothing if a part fails.
pub(crate) fn wake<H: Hardware>(hardware: &mut H) -> Result<(), H::Error> {
    for (on, &part) in PARTS.iter().enumerate() {
        if let Err(e) = hardware.switch_on(part) {
            switch_off(hardware, &PARTS[..on]);
            return Err(e);
        }
    }
    Ok(())
}

/// Switches everything off, the last first. Everything stays on if the GPU does not come to rest:
/// losing power with traffic under way can stop the bus for the whole chip.
pub(crate) fn sleep<H: Hardware>(hardware: &mut H) -> Result<(), H::Error> {
    hardware.quiesce()?;
    switch_off(hardware, &PARTS);
    Ok(())
}

fn switch_off<H: Hardware>(hardware: &mut H, parts: &[Part]) {
    for &part in parts.iter().rev() {
        hardware.switch_off(part);
    }
}
