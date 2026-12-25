// SPDX-License-Identifier: GPL-2.0

//! The buffers of user space.

use kernel::{
    drm::gem,
    new_mutex,
    page::PAGE_SIZE,
    prelude::*,
    sync::{aref::ARef, Mutex},
    uapi::{MSM_BO_CACHED, MSM_BO_CACHE_MASK, MSM_BO_FLAGS, MSM_BO_GPU_READONLY, MSM_BO_WC},
};

use gem::{shmem, BaseObject};

use crate::{
    driver::{Adreno, Device},
    gpu::Gpu,
    space::{READ, READ_WRITE},
};

pub(crate) type Object = shmem::Object<Buffer>;

/// Where a buffer is in the GPU's address space.
#[derive(Default)]
struct Place {
    address: Option<u32>,
    mapped: bool,
}

/// What user space notes down about a buffer.
#[derive(Default)]
pub(crate) struct Notes {
    pub(crate) name: KVec<u8>,
    pub(crate) metadata: KVec<u8>,
}

/// The driver's part of a buffer object.
#[pin_data]
pub(crate) struct Buffer {
    gpu: &'static Gpu,
    size: usize,
    pub(crate) flags: u32,
    #[pin]
    place: Mutex<Place>,
    #[pin]
    pub(crate) notes: Mutex<Notes>,
}

impl gem::DriverObject for Buffer {
    type Driver = Adreno;
    type Args = u32;

    fn new(dev: &Device, size: usize, flags: u32) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            gpu: dev.gpu,
            size,
            flags,
            place <- new_mutex!(Place::default()),
            notes <- new_mutex!(Notes::default()),
        })
    }

    fn import_args() -> Option<u32> {
        Some(MSM_BO_WC)
    }

    fn release(&self) {
        let place = core::mem::take(&mut *self.place.lock());
        let Some(address) = place.address else { return };
        if place.mapped {
            self.gpu.space().unmap(address, self.size);
        }
        self.gpu.space().release(address);
    }
}

impl Buffer {
    /// Where the GPU sees the buffer once it is mapped.
    pub(crate) fn address(&self) -> Result<u32> {
        self.place.lock().find(self)
    }
}

impl Place {
    fn find(&mut self, buffer: &Buffer) -> Result<u32> {
        if let Some(address) = self.address {
            return Ok(address);
        }
        let address = buffer.gpu.space().reserve(buffer.size)?;
        self.address = Some(address);
        Ok(address)
    }
}

/// Creates a buffer of at least `size` bytes.
pub(crate) fn create(dev: &Device, size: u64, flags: u32) -> Result<ARef<Object>> {
    let kind = flags & MSM_BO_CACHE_MASK;
    if flags & !MSM_BO_FLAGS != 0 || !matches!(kind, MSM_BO_CACHED | MSM_BO_WC) {
        return Err(EINVAL);
    }
    let size = usize::try_from(size)?
        .checked_next_multiple_of(PAGE_SIZE)
        .filter(|&size| size != 0)
        .ok_or(EINVAL)?;
    let config = shmem::ObjectConfig {
        map_wc: kind == MSM_BO_WC,
        parent_resv_obj: None,
    };
    let object = shmem::Object::<Buffer>::new(dev, size, config, flags)?;
    // This writes the zeros that the memory was filled with back from the CPU's caches, which must
    // come before anything that user space writes past the caches.
    object.sg_table(dev.gpu.dev())?;
    Ok(object)
}

/// Gives `object` its memory if it has none yet, and maps it for the GPU, for as long as it exists.
pub(crate) fn map(object: &Object) -> Result<u32> {
    let mut place = object.place.lock();
    let address = place.find(object)?;
    if !place.mapped {
        let gpu = object.gpu;
        let parts = object.sg_table(gpu.dev())?.iter();
        let protection = if object.flags & MSM_BO_GPU_READONLY != 0 {
            READ
        } else {
            READ_WRITE
        };
        gpu.space().map(
            address,
            object.size(),
            parts.map(|part| (part.dma_address(), part.dma_len() as usize)),
            protection,
        )?;
        place.mapped = true;
    }
    Ok(address)
}
