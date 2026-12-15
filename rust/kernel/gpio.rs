// SPDX-License-Identifier: GPL-2.0

//! GPIO consumer interface.
//!
//! C header: [`include/linux/gpio/consumer.h`](srctree/include/linux/gpio/consumer.h)

use crate::{
    bindings,
    device::Device,
    error::{
        from_err_ptr,
        to_result, //
    },
    prelude::*,
};
use core::ptr::NonNull;

/// The direction and initial value a GPIO line is requested with.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flags {
    /// Leave the line as it is.
    AsIs = bindings::gpiod_flags_GPIOD_ASIS,
    /// An input.
    In = bindings::gpiod_flags_GPIOD_IN,
    /// An output, initially inactive.
    OutLow = bindings::gpiod_flags_GPIOD_OUT_LOW,
    /// An output, initially active.
    OutHigh = bindings::gpiod_flags_GPIOD_OUT_HIGH,
}

/// A GPIO line held by a consumer.
///
/// Values are logical: an active-low line is driven low when set to `true`.
///
/// # Invariants
///
/// `self.0` is a valid descriptor returned by `gpiod_get()`, held until [`Drop`] gives it back with
/// `gpiod_put()`.
pub struct Desc(NonNull<bindings::gpio_desc>);

impl Desc {
    /// Gets the GPIO line `con_id` of `dev` (for instance `c"enable"` for an `enable-gpios` property)
    /// and configures it as `flags` says.
    pub fn get(dev: &Device, con_id: &CStr, flags: Flags) -> Result<Self> {
        // SAFETY: `dev.as_raw()` is a valid device and `con_id` a NUL-terminated string, both valid for
        // the duration of the call.
        let desc = from_err_ptr(unsafe {
            bindings::gpiod_get(dev.as_raw(), con_id.as_char_ptr(), flags as u32)
        })?;
        // INVARIANT: `gpiod_get()` returned a descriptor, not an error; it never returns NULL.
        NonNull::new(desc).map(Self).ok_or(ENOENT)
    }

    /// Sets the logical value of an output line; may sleep.
    pub fn set_value_cansleep(&self, value: bool) -> Result {
        // SAFETY: `self.0` is a valid descriptor by the type invariant.
        to_result(unsafe { bindings::gpiod_set_value_cansleep(self.0.as_ptr(), value.into()) })
    }
}

impl Drop for Desc {
    fn drop(&mut self) {
        // SAFETY: `self.0` is a valid descriptor by the type invariant, and is not used after this.
        unsafe { bindings::gpiod_put(self.0.as_ptr()) };
    }
}

// SAFETY: A GPIO descriptor may be used and released from any thread.
unsafe impl Send for Desc {}

// SAFETY: The `&self` methods only call `gpiod_*()` functions, which gpiolib serializes internally.
unsafe impl Sync for Desc {}
