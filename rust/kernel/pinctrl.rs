// SPDX-License-Identifier: GPL-2.0

//! Pin control consumer interface: the pin states the driver core holds for a device.
//!
//! C header: [`include/linux/pinctrl/consumer.h`](srctree/include/linux/pinctrl/consumer.h)

use crate::{
    bindings,
    device::{
        Bound,
        Device, //
    },
    error::to_result,
    prelude::*,
};

/// Selects the "default" pin state of `dev`, the one the driver core sets up before probe.
///
/// Does nothing if `dev` has no pin states.
pub fn select_default_state(dev: &Device<Bound>) -> Result {
    // SAFETY: `dev.as_raw()` is a valid `struct device`; it is bound, so the pin states the driver
    // core attached to it stay valid for the call.
    to_result(unsafe { bindings::pinctrl_pm_select_default_state(dev.as_raw()) })
}

/// Selects the "sleep" pin state of `dev`.
///
/// Does nothing if `dev` has no "sleep" state.
pub fn select_sleep_state(dev: &Device<Bound>) -> Result {
    // SAFETY: `dev.as_raw()` is a valid `struct device`; it is bound, so the pin states the driver
    // core attached to it stay valid for the call.
    to_result(unsafe { bindings::pinctrl_pm_select_sleep_state(dev.as_raw()) })
}
