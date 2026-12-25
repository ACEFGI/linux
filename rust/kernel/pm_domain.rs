// SPDX-License-Identifier: GPL-2.0

//! Power domains of devices that have more than one.
//!
//! C header: [`include/linux/pm_domain.h`](srctree/include/linux/pm_domain.h)

use crate::{
    bindings,
    device::{
        Bound,
        Device, //
    },
    error::{
        from_err_ptr,
        to_result, //
    },
    prelude::*,
};

use core::{
    marker::PhantomData,
    ptr::NonNull, //
};

/// One of the power domains of a device, attached by name.
///
/// # Invariants
///
/// `dev` is the virtual device that `dev_pm_domain_attach_by_name()` returned. It stays attached to
/// its domain for as long as this object exists.
pub struct PmDomain<'a> {
    dev: NonNull<bindings::device>,
    _dev: PhantomData<&'a Device<Bound>>,
}

impl<'a> PmDomain<'a> {
    /// Attaches the power domain that `dev`'s firmware node names `name`.
    pub fn attach_by_name(dev: &'a Device<Bound>, name: &CStr) -> Result<Self> {
        // SAFETY: `dev` is a valid device and `name` is a valid C string.
        let pd = from_err_ptr(unsafe {
            bindings::dev_pm_domain_attach_by_name(dev.as_raw(), name.as_char_ptr())
        })?;

        // INVARIANT: `pd` is a virtual device that was just attached.
        Ok(Self {
            dev: NonNull::new(pd).ok_or(ENODATA)?,
            _dev: PhantomData,
        })
    }

    /// Powers the domain on, at performance state `state` or the highest one below it that the
    /// domain has, until the returned [`Vote`] is dropped.
    pub fn power_on(&mut self, state: u32) -> Result<Vote<'_>> {
        let dev = self.dev.as_ptr();
        // SAFETY: `dev` is a valid device, with runtime PM enabled when it was attached.
        to_result(unsafe { bindings::pm_runtime_resume_and_get(dev) })?;
        let vote = Vote(self.dev, PhantomData);
        // This comes second because the core does not report an error, nor takes the state back, if
        // it has to apply a state while it powers the domain on.
        // SAFETY: `dev` is attached to a power domain by the type invariants.
        to_result(unsafe { bindings::dev_pm_genpd_set_performance_state(dev, state) })?;
        Ok(vote)
    }

    /// Powers the domain on as [`Self::power_on`] does, until [`Self::release`].
    pub fn hold(&mut self, state: u32) -> Result {
        core::mem::forget(self.power_on(state)?);
        Ok(())
    }

    /// Gives up what [`Self::hold`] holds. To be called once for each success of that.
    pub fn release(&mut self) {
        drop(Vote(self.dev, PhantomData));
    }
}

impl Drop for PmDomain<'_> {
    fn drop(&mut self) {
        // SAFETY: By the type invariants `self.dev` is attached, and no `Vote` borrows it any more.
        unsafe { bindings::dev_pm_domain_detach(self.dev.as_ptr(), false) };
    }
}

// SAFETY: The PM core does its own locking, and an attached domain is not tied to a thread.
unsafe impl Send for PmDomain<'_> {}

// SAFETY: A shared reference to this gives access to nothing.
unsafe impl Sync for PmDomain<'_> {}

/// A [`PmDomain`] that is powered on, given up on drop.
pub struct Vote<'a>(NonNull<bindings::device>, PhantomData<&'a mut ()>);

impl Drop for Vote<'_> {
    fn drop(&mut self) {
        // SAFETY: This object borrows the `PmDomain` that keeps the device attached, and owns one
        // count of its runtime PM usage.
        unsafe {
            bindings::dev_pm_genpd_set_performance_state(self.0.as_ptr(), 0);
            bindings::pm_runtime_put_sync(self.0.as_ptr());
        }
    }
}
