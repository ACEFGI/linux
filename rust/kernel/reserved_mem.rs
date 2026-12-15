// SPDX-License-Identifier: GPL-2.0

//! Reserved memory regions that a device's firmware node refers to.
//!
//! C header: [`include/linux/of_reserved_mem.h`](srctree/include/linux/of_reserved_mem.h)

use crate::{
    bindings,
    device::{
        Bound,
        Device, //
    },
    error::to_result,
    io::PhysAddr,
    prelude::*,
};

use core::{
    marker::PhantomData,
    ptr::NonNull, //
};

/// A reserved memory region, mapped write-combined.
///
/// The memory is usually shared with another processor, so it is only ever accessed through raw
/// pointers.
///
/// # Invariants
///
/// `base` is a mapping of the `size` bytes at `phys`, owned by this object.
pub struct ReservedMem<'a> {
    base: NonNull<c_void>,
    phys: PhysAddr,
    size: usize,
    _dev: PhantomData<&'a Device<Bound>>,
}

impl<'a> ReservedMem<'a> {
    /// Maps entry `index` of the `memory-region` property of `dev`'s firmware node.
    pub fn map(dev: &'a Device<Bound>, index: u32) -> Result<Self> {
        let mut res: bindings::resource = pin_init::zeroed();
        // SAFETY: `dev` is a valid device, whose node is null or valid, and `res` can be written.
        to_result(unsafe {
            bindings::of_reserved_mem_region_to_resource((*dev.as_raw()).of_node, index, &mut res)
        })?;

        let phys = res.start;
        // SAFETY: `res` was just initialized.
        let size = unsafe { bindings::resource_size(&mut res) }.try_into()?;
        // SAFETY: The region is reserved memory, outside of the kernel's own mapping or at least
        // not used for anything else.
        let base = unsafe { bindings::ioremap_wc(phys, size) };

        // INVARIANT: `base` maps the whole region and is unmapped on drop.
        Ok(Self {
            base: NonNull::new(base).ok_or(ENOMEM)?,
            phys,
            size,
            _dev: PhantomData,
        })
    }

    /// Returns the physical address of the region.
    pub fn phys(&self) -> PhysAddr {
        self.phys
    }

    /// Returns the size of the region in bytes.
    pub fn size(&self) -> usize {
        self.size
    }

    /// Returns the address at which the region is mapped, valid for [`Self::size`] bytes.
    pub fn as_ptr(&self) -> *mut c_void {
        self.base.as_ptr()
    }

    /// Returns the `len` bytes at `offset`, or `None` if they are not all within the region.
    pub fn slice(&self, offset: usize, len: usize) -> Option<Slice<'_>> {
        if offset.checked_add(len)? > self.size {
            return None;
        }
        // SAFETY: `offset` is within the mapping.
        let ptr = unsafe { self.base.byte_add(offset) };
        // INVARIANT: `offset + len` is within the mapping, which `self` keeps.
        Some(Slice {
            ptr,
            len,
            _mem: PhantomData,
        })
    }
}

impl Drop for ReservedMem<'_> {
    fn drop(&mut self) {
        // SAFETY: By the type invariants this object owns the mapping.
        unsafe { bindings::iounmap(self.base.as_ptr()) };
    }
}

// SAFETY: The mapping is not tied to a thread.
unsafe impl Send for ReservedMem<'_> {}

// SAFETY: A shared reference only gives out addresses.
unsafe impl Sync for ReservedMem<'_> {}

/// Part of a [`ReservedMem`].
///
/// # Invariants
///
/// `ptr` is valid for `len` bytes for `'a`.
pub struct Slice<'a> {
    ptr: NonNull<c_void>,
    len: usize,
    _mem: PhantomData<&'a ()>,
}

impl Slice<'_> {
    /// Returns the address, valid for [`Self::len`] bytes.
    pub fn as_ptr(&self) -> *mut c_void {
        self.ptr.as_ptr()
    }

    /// Returns the length in bytes.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Returns whether the slice has no bytes.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}
