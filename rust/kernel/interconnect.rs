// SPDX-License-Identifier: GPL-2.0

//! On-chip interconnect consumer interface.
//!
//! C header: [`include/linux/interconnect.h`](srctree/include/linux/interconnect.h)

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
    ptr::{
        self,
        NonNull, //
    },
};

/// A path between two endpoints of the interconnect, on which a device can request bandwidth.
///
/// # Invariants
///
/// `path` was returned by `of_icc_get()` and is owned by this object.
pub struct Path<'a> {
    path: NonNull<bindings::icc_path>,
    _dev: PhantomData<&'a Device<Bound>>,
}

impl<'a> Path<'a> {
    /// Gets the path that `dev`'s firmware node names `name`, or its only one if `name` is `None`.
    ///
    /// Returns `None` if the node describes no path.
    pub fn get(dev: &'a Device<Bound>, name: Option<&CStr>) -> Result<Option<Self>> {
        let name = name.map_or(ptr::null(), |name| name.as_char_ptr());
        // SAFETY: `dev` is a valid device and `name` is either null or a valid C string.
        let path = from_err_ptr(unsafe { bindings::of_icc_get(dev.as_raw(), name) })?;

        // INVARIANT: `of_icc_get()` returned a path that the caller has to put.
        Ok(NonNull::new(path).map(|path| Self {
            path,
            _dev: PhantomData,
        }))
    }

    /// Requests `avg` and `peak` bandwidth, in kB/s, until the returned [`Vote`] is dropped.
    pub fn vote(&mut self, avg: u32, peak: u32) -> Result<Vote<'_>> {
        // SAFETY: `self.path` is valid by the type invariants.
        to_result(unsafe { bindings::icc_set_bw(self.path.as_ptr(), avg, peak) })?;
        Ok(Vote(self.path, PhantomData))
    }

    /// Requests bandwidth as [`Self::vote`] does, until [`Self::release`].
    pub fn hold(&mut self, avg: u32, peak: u32) -> Result {
        core::mem::forget(self.vote(avg, peak)?);
        Ok(())
    }

    /// Gives up the bandwidth that [`Self::hold`] requested.
    pub fn release(&mut self) {
        drop(Vote(self.path, PhantomData));
    }
}

impl Drop for Path<'_> {
    fn drop(&mut self) {
        // SAFETY: By the type invariants this object owns `self.path`.
        unsafe { bindings::icc_put(self.path.as_ptr()) };
    }
}

// SAFETY: The interconnect core does its own locking, and a path is not tied to a thread.
unsafe impl Send for Path<'_> {}

/// Bandwidth requested on a [`Path`], given up on drop.
pub struct Vote<'a>(NonNull<bindings::icc_path>, PhantomData<&'a mut ()>);

impl Drop for Vote<'_> {
    fn drop(&mut self) {
        // SAFETY: This object borrows the `Path` that owns the pointer.
        unsafe { bindings::icc_set_bw(self.0.as_ptr(), 0, 0) };
    }
}
