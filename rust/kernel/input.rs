// SPDX-License-Identifier: GPL-2.0

//! Input devices.
//!
//! Only what a vibration motor needs: an input device that offers force feedback rumble effects
//! through the helper for devices that keep no effects themselves (ff-memless).
//!
//! C headers: [`include/linux/input.h`](srctree/include/linux/input.h)

use crate::{
    bindings,
    device::{
        Bound,
        Device, //
    },
    error::to_result,
    ffi::{
        c_int,
        c_void, //
    },
    prelude::*,
    str::CStrExt as _,
    types::ScopeGuard, //
};
use core::{
    marker::{
        PhantomData,
        PhantomPinned, //
    },
    ptr::NonNull, //
};

/// The operations of a vibration motor.
pub trait Rumble: Send + Sync {
    /// Drives the motor with the given magnitudes until the next call; both 0 stop it.
    ///
    /// Called with the sum of all effects playing whenever it changes, one call at a time. Runs
    /// with a spinlock held and interrupts disabled, so it must not sleep.
    fn play(&self, strong: u16, weak: u16);

    /// The last user closed the device, or it was inhibited.
    ///
    /// Runs in process context. May run at the same time as [`Rumble::play`].
    fn close(&self);
}

/// The registration of an input device that plays rumble effects on a [`Rumble`].
///
/// Dropping it unregisters the device. No callback runs after that, whether or not userspace still
/// holds the device open.
///
/// # Invariants
///
/// `self.dev` is a registered input device whose driver data points to `self.motor`.
#[pin_data(PinnedDrop)]
pub struct RumbleDevice<'a, T: Rumble> {
    #[pin]
    motor: T,
    dev: NonNull<bindings::input_dev>,
    _parent: PhantomData<&'a Device<Bound>>,
    #[pin]
    _pin: PhantomPinned,
}

impl<'a, T: Rumble + 'a> RumbleDevice<'a, T> {
    /// Registers an input device called `name` below `parent`.
    ///
    /// # Safety
    ///
    /// Callers must not `mem::forget()` the returned [`RumbleDevice`] or otherwise prevent its
    /// [`Drop`] implementation from running.
    pub unsafe fn register<E>(
        parent: &'a Device<Bound>,
        name: &'static CStr,
        motor: impl PinInit<T, E> + 'a,
    ) -> impl PinInit<Self, Error> + 'a
    where
        E: 'a,
        Error: From<E>,
    {
        // INVARIANT: If the initialization completes, `dev` is registered with `motor` as its
        // driver data.
        try_pin_init!(&this in Self {
            motor <- motor,
            // SAFETY: `input_allocate_device()` can be called from any context that may sleep.
            dev: NonNull::new(unsafe { bindings::input_allocate_device() }).ok_or(ENOMEM)?,
            _parent: PhantomData,
            _pin: PhantomPinned,
            _: {
                // SAFETY: All fields are initialized; `this` is valid for reads.
                let dev = unsafe { (*this.as_ptr()).dev.as_ptr() };
                let unregistered = ScopeGuard::new_with_data(dev, |dev| {
                    // SAFETY: `dev` was allocated above and, if this runs, never registered.
                    unsafe { bindings::input_free_device(dev) }
                });
                // SAFETY: `dev` is a valid input device that nothing else uses yet. The driver data
                // outlives its registration, which ends when `Self` is dropped. The callbacks match
                // the type of the driver data.
                unsafe {
                    (*dev).name = name.as_char_ptr();
                    (*dev).id.version = 1;
                    (*dev).dev.parent = parent.as_raw();
                    (*dev).close = Some(Self::close_callback);
                    bindings::dev_set_drvdata(
                        &raw mut (*dev).dev,
                        (&raw mut (*this.as_ptr()).motor).cast::<c_void>(),
                    );
                    bindings::input_set_capability(dev, bindings::EV_FF, bindings::FF_RUMBLE);
                    to_result(bindings::input_ff_create_memless(
                        dev,
                        core::ptr::null_mut(),
                        Some(Self::play_callback),
                    ))?;
                    to_result(bindings::input_register_device(dev))?;
                }
                unregistered.dismiss();
            },
        }? Error)
    }

    /// # Safety
    ///
    /// `dev` must be the input device of a [`RumbleDevice<T>`] that is not yet dropped.
    unsafe fn motor<'b>(dev: *mut bindings::input_dev) -> &'b T {
        // SAFETY: By the safety requirement, the driver data is a pointer to the pinned `motor`.
        unsafe { &*bindings::dev_get_drvdata(&raw const (*dev).dev).cast::<T>() }
    }

    /// # Safety
    ///
    /// Only for ff-memless to call, for a device of [`RumbleDevice::register`].
    unsafe extern "C" fn play_callback(
        dev: *mut bindings::input_dev,
        _data: *mut c_void,
        effect: *mut bindings::ff_effect,
    ) -> c_int {
        // SAFETY: ff-memless only plays effects until the device is unregistered.
        let motor = unsafe { Self::motor(dev) };
        // SAFETY: `effect` is valid, and ff-memless only passes effects of a type the device
        // supports, which is `FF_RUMBLE` alone.
        let rumble = unsafe { (*effect).u.rumble };
        motor.play(rumble.strong_magnitude, rumble.weak_magnitude);
        0
    }

    /// # Safety
    ///
    /// Only for the input core to call, for a device of [`RumbleDevice::register`].
    unsafe extern "C" fn close_callback(dev: *mut bindings::input_dev) {
        // SAFETY: The input core only closes the device until it is unregistered.
        unsafe { Self::motor(dev) }.close();
    }
}

#[pinned_drop]
impl<T: Rumble> PinnedDrop for RumbleDevice<'_, T> {
    fn drop(self: Pin<&mut Self>) {
        // SAFETY: `self.dev` is a registered input device by the type invariant. This stops its
        // effects, waits for callbacks to return and gives up the reference.
        unsafe { bindings::input_unregister_device(self.dev.as_ptr()) };
    }
}

// SAFETY: The device can be unregistered from any thread, and `T` is `Send`.
unsafe impl<T: Rumble> Send for RumbleDevice<'_, T> {}

// SAFETY: There are no `&self` methods, and `T` is `Sync`.
unsafe impl<T: Rumble> Sync for RumbleDevice<'_, T> {}
