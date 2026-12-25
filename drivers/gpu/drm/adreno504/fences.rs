// SPDX-License-Identifier: GPL-2.0

//! Waiting for the GPU and for other devices, and having them wait for the GPU.

use core::ptr;

use kernel::{
    bindings,
    dma_buf::{Fence, FenceContext, FenceContextOps},
    drm::gem::IntoGEMObject,
    error::{code::ERESTARTSYS, to_result},
    ffi::c_long,
    fs::File,
    prelude::*,
    sync::aref::ARef,
};

use crate::buffer::Object;

/// The fences of the GPU's jobs.
pub(crate) struct Jobs;

impl FenceContextOps for Jobs {
    type FenceDataType = ();
}

pub(crate) type Context = FenceContext<Jobs>;

/// For how long to wait.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct Patience(c_long);

impl Patience {
    pub(crate) const NONE: Self = Self(0);
    const ENDLESS: Self = Self(c_long::MAX);

    /// Until a time of the monotonic clock.
    pub(crate) fn until(seconds: i64, nanoseconds: i64) -> Self {
        let end = seconds
            .saturating_mul(1_000_000_000)
            .saturating_add(nanoseconds);
        // SAFETY: This may be called from process context.
        let now = unsafe { bindings::ktime_get() };
        if end <= now {
            return Self::NONE;
        }
        // SAFETY: This only calculates.
        let jiffies = unsafe { bindings::nsecs_to_jiffies((end - now) as u64) };
        Self(jiffies.clamp(1, i32::MAX as usize) as c_long)
    }
}

/// Turns what the wait functions return into whether the wait ended before the patience did.
fn waited(left: c_long) -> Result<bool> {
    if left < 0 {
        return Err(Error::from_errno(left as i32));
    }
    Ok(left != 0)
}

fn raw(fence: &Fence) -> *mut bindings::dma_fence {
    // CAST: `Fence` is a transparent wrapper.
    ptr::from_ref(fence).cast_mut().cast()
}

/// Waits for `fence`, and returns whether it was signalled in time.
pub(crate) fn wait(fence: &Fence, patience: Patience) -> Result<bool> {
    // SAFETY: The fence is valid.
    waited(unsafe { bindings::dma_fence_wait_timeout(raw(fence), true, patience.0) })
}

/// Waits for all that a file descriptor of a fence stands for.
pub(crate) fn wait_for_file(fd: i32) -> Result {
    // SAFETY: Any number may be passed.
    let fence = unsafe { bindings::sync_file_get_fence(fd) };
    let fence = ptr::NonNull::new(fence).ok_or(EINVAL)?;
    // SAFETY: The reference to the fence is now ours.
    let fence = unsafe { ARef::<Fence>::from_raw(fence.cast()) };
    wait(&fence, Patience::ENDLESS).map(|_| ())
}

/// Makes a file that stands for `fence`.
pub(crate) fn file(fence: &Fence) -> Result<ARef<File>> {
    // SAFETY: The fence is valid.
    let sync = unsafe { bindings::sync_file_create(raw(fence)) };
    let sync = ptr::NonNull::new(sync).ok_or(ENOMEM)?;
    // SAFETY: A sync file has a file, and the reference to it is now ours.
    let file = unsafe { ptr::NonNull::new_unchecked((*sync.as_ptr()).file) };
    // SAFETY: As above. `File` is a transparent wrapper.
    Ok(unsafe { ARef::from_raw(file.cast()) })
}

fn reservation(object: &Object) -> *mut bindings::dma_resv {
    // SAFETY: The object is valid, and has a reservation for as long as it exists.
    unsafe { (*object.as_raw()).resv }
}

/// What an access has to wait for: a read for the writes, and a write for everything.
fn usage(write: bool) -> bindings::dma_resv_usage {
    if write {
        bindings::dma_resv_usage_DMA_RESV_USAGE_READ
    } else {
        bindings::dma_resv_usage_DMA_RESV_USAGE_WRITE
    }
}

/// Waits until `object` can be read or written, and returns whether that was in time.
pub(crate) fn wait_for(object: &Object, write: bool, patience: Patience) -> Result<bool> {
    // SAFETY: The reservation is that of a valid object.
    waited(unsafe {
        bindings::dma_resv_wait_timeout(
            reservation(object),
            usage(write),
            true,
            patience.0 as usize,
        )
    })
}

/// Waits until no other device keeps the GPU from reading or writing `object`. The GPU itself does
/// not have to be waited for, as it runs its jobs in order.
pub(crate) fn wait_for_others(object: &Object, write: bool, own: &Context) -> Result {
    // SAFETY: The object is valid. Without a `dma_buf` no other device has seen it.
    if unsafe { ptr::read_volatile(&raw const (*object.as_raw()).dma_buf) }.is_null() {
        return Ok(());
    }
    let mut count = 0;
    let mut fences = ptr::null_mut();
    // SAFETY: The reservation is that of a valid object, and the other pointers are to locals.
    to_result(unsafe {
        bindings::dma_resv_get_fences(reservation(object), usage(write), &mut count, &mut fences)
    })?;
    let mut result = Ok(());
    for i in 0..count as usize {
        // SAFETY: There are `count` fences, and the reference to each is now ours.
        let fence =
            unsafe { ARef::<Fence>::from_raw(ptr::NonNull::new_unchecked(*fences.add(i)).cast()) };
        // SAFETY: The fence is valid.
        let context = unsafe { (*raw(&fence)).context };
        if result.is_ok() && context != own.number() {
            result = wait(&fence, Patience::ENDLESS).map(|_| ());
        }
    }
    // SAFETY: The array was allocated for this function, and nothing refers to it any more.
    unsafe { bindings::kfree(fences.cast()) };
    result
}

/// The lock of an object's reservation.
struct Reserved<'a>(&'a Object);

impl<'a> Reserved<'a> {
    fn lock(object: &'a Object) -> Self {
        // SAFETY: The reservation is that of a valid object. Without a context this cannot fail.
        unsafe { bindings::dma_resv_lock(reservation(object), ptr::null_mut()) };
        Self(object)
    }

    /// Makes room for a fence, which lasts at least as long as the lock.
    fn make_room(&self) -> Result {
        // SAFETY: The reservation is locked.
        to_result(unsafe { bindings::dma_resv_reserve_fences(reservation(self.0), 1) })
    }
}

impl Drop for Reserved<'_> {
    fn drop(&mut self) {
        // SAFETY: `Self::lock` locked it.
        unsafe { bindings::dma_resv_unlock(reservation(self.0)) };
    }
}

/// Makes room for a fence at `object`, so that [`attach`] does not have to allocate memory unless
/// somebody else takes it.
pub(crate) fn prepare(object: &Object) -> Result {
    Reserved::lock(object).make_room()
}

/// Has all that use `object` after this wait for `fence`.
pub(crate) fn attach(object: &Object, fence: &Fence, write: bool) -> Result {
    let reserved = Reserved::lock(object);
    reserved.make_room()?;
    let usage = if write {
        bindings::dma_resv_usage_DMA_RESV_USAGE_WRITE
    } else {
        bindings::dma_resv_usage_DMA_RESV_USAGE_READ
    };
    // SAFETY: The reservation is locked and has room, and the fence is valid.
    unsafe { bindings::dma_resv_add_fence(reservation(object), raw(fence), usage) };
    Ok(())
}

/// What a wait returns that a signal ended.
pub(crate) const INTERRUPTED: Error = ERESTARTSYS;
