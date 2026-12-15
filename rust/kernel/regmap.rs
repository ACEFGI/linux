// SPDX-License-Identifier: GPL-2.0

//! Register map access.
//!
//! C header: [`include/linux/regmap.h`](srctree/include/linux/regmap.h)

use crate::{
    bindings,
    device::{
        Bound,
        Device, //
    },
    error::to_result,
    ffi::c_uint,
    prelude::*,
};
use core::ptr::NonNull;

/// The register map of a device's parent, as functions of a multi-function device use it.
///
/// # Invariants
///
/// `self.0` is a valid `struct regmap` for as long as the [`Regmap`] exists.
pub struct Regmap(NonNull<bindings::regmap>);

impl Regmap {
    /// Returns the unnamed register map of `dev`'s parent.
    ///
    /// # Safety
    ///
    /// The register map must outlive the returned value. If the parent removes its children before
    /// it frees its register map, as it does when it populates them with devres after creating the
    /// map, it is enough that a driver bound to `dev` drops the value when it is unbound.
    pub unsafe fn of_parent(dev: &Device<Bound>) -> Result<Self> {
        let parent = dev.parent().ok_or(ENODEV)?;
        // SAFETY: `parent.as_raw()` is a valid device; a NULL name asks for the unnamed map.
        let map = unsafe { bindings::dev_get_regmap(parent.as_raw(), core::ptr::null()) };
        // INVARIANT: The register map was just found, and the caller guarantees that it outlives
        // `Self`.
        NonNull::new(map).map(Self).ok_or(ENODEV)
    }

    /// Returns whether accesses may sleep. If not, they are allowed in atomic context.
    pub fn might_sleep(&self) -> bool {
        // SAFETY: `self.0` is a valid register map by the type invariant.
        unsafe { bindings::regmap_might_sleep(self.0.as_ptr()) }
    }

    /// Reads the register at `reg`.
    pub fn read(&self, reg: u32) -> Result<u32> {
        let mut value: c_uint = 0;
        // SAFETY: `self.0` is a valid register map by the type invariant and `value` is valid for
        // writes.
        to_result(unsafe { bindings::regmap_read(self.0.as_ptr(), reg, &mut value) })?;
        Ok(value)
    }

    /// Writes `value` to the register at `reg`.
    pub fn write(&self, reg: u32, value: u32) -> Result {
        // SAFETY: `self.0` is a valid register map by the type invariant.
        to_result(unsafe { bindings::regmap_write(self.0.as_ptr(), reg, value) })
    }
}

// SAFETY: A register map may be used from any thread.
unsafe impl Send for Regmap {}

// SAFETY: The `&self` methods only call `regmap_*()` functions, which the register map's own lock
// serializes.
unsafe impl Sync for Regmap {}
