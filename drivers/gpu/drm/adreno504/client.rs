// SPDX-License-Identifier: GPL-2.0

//! What each process that opens the GPU has, and what it can ask for.

use kernel::{
    drm::{self, gem::BaseObject},
    error::code::{
        EBUSY,
        EINVAL,
        ENOENT,
        EOPNOTSUPP,
        EOVERFLOW,
        ETIMEDOUT,
        ETOOSMALL, //
    },
    new_mutex,
    page::PAGE_SIZE,
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{Atomic, Relaxed},
        Arc, Mutex,
    },
    uaccess::{UserPtr, UserSlice},
    uapi::*,
};

use crate::{
    buffer::{self, Object},
    driver::{Adreno, Device},
    fences::{self, Patience},
    gpu::Gpu,
    hardware::SPEED,
    init::{GMEM_BASE, GMEM_SIZE, TRAP_BASE},
};

const GPU_ID: u64 = 504;
const CHIP_ID: u64 = 0x0500_0400;
/// Priorities that a queue can have. They make no difference, as there is one ring.
const PRIORITIES: u32 = 3;
/// The longest name of a buffer, with a byte to spare.
const NAME_SIZE: u32 = 32;
const MOST_METADATA: u32 = 128;

/// A queue, which only counts what fails: all jobs run in the order of their submission.
struct Queue {
    id: u32,
    failures: Arc<Atomic<u32>>,
}

impl Queue {
    fn new(id: u32) -> Result<Self> {
        let failures = Arc::new(Atomic::new(0), GFP_KERNEL)?;
        Ok(Self { id, failures })
    }
}

struct Queues {
    open: KVec<Queue>,
    next: u32,
}

/// An open file.
#[pin_data]
pub(crate) struct Client {
    pub(crate) gpu: &'static Gpu,
    #[pin]
    queues: Mutex<Queues>,
}

pub(crate) type File = drm::File<Client>;

impl drm::file::DriverFile for Client {
    type Driver = Adreno;

    fn open(dev: &Device) -> Result<Pin<KBox<Self>>> {
        dev.gpu.load()?;
        let mut open = KVec::new();
        open.push(Queue::new(0)?, GFP_KERNEL)?;
        KBox::pin_init(
            pin_init!(Self {
                gpu: dev.gpu,
                queues <- new_mutex!(Queues { open, next: 1 }),
            }),
            GFP_KERNEL,
        )
    }
}

fn user(address: u64, size: u32) -> UserSlice {
    UserSlice::new(UserPtr::from_addr(address as usize), size as usize)
}

fn read(address: u64, size: u32) -> Result<KVec<u8>> {
    let mut bytes = KVec::new();
    user(address, size).read_all(&mut bytes, GFP_KERNEL)?;
    Ok(bytes)
}

impl Client {
    /// What counts the failed jobs of the queue with this number, if there is one.
    pub(crate) fn failures(&self, id: u32) -> Result<Arc<Atomic<u32>>> {
        let queues = self.queues.lock();
        let queue = queues.open.iter().find(|queue| queue.id == id);
        queue.map(|queue| queue.failures.clone()).ok_or(ENOENT)
    }

    pub(crate) fn get_param(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_param,
        file: &File,
    ) -> Result<u32> {
        let gpu = file.inner().gpu;
        if args.pipe != MSM_PIPE_3D0 || args.pad != 0 || args.len != 0 {
            return Err(EINVAL);
        }
        args.value = match args.param {
            MSM_PARAM_GPU_ID => GPU_ID,
            MSM_PARAM_CHIP_ID => CHIP_ID,
            MSM_PARAM_GMEM_SIZE => GMEM_SIZE,
            MSM_PARAM_GMEM_BASE => GMEM_BASE,
            MSM_PARAM_MAX_FREQ => SPEED.0 as u64,
            MSM_PARAM_TIMESTAMP => gpu.timestamp()?,
            MSM_PARAM_PRIORITIES => PRIORITIES.into(),
            MSM_PARAM_FAULTS => gpu.faults().into(),
            MSM_PARAM_SUSPENDS => gpu.sleeps().into(),
            MSM_PARAM_UCHE_TRAP_BASE => TRAP_BASE,
            MSM_PARAM_PP_PGTABLE | MSM_PARAM_RAYTRACING | MSM_PARAM_HAS_PRR | MSM_PARAM_AQE => 0,
            MSM_PARAM_HIGHEST_BANK_BIT | MSM_PARAM_UBWC_SWIZZLE | MSM_PARAM_MACROTILE_MODE => {
                return Err(ENOENT)
            }
            _ => return Err(EINVAL),
        };
        Ok(0)
    }

    /// Takes the names that a process gives itself, which the driver has no use for.
    pub(crate) fn set_param(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_param,
        _: &File,
    ) -> Result<u32> {
        let named = matches!(args.param, MSM_PARAM_COMM | MSM_PARAM_CMDLINE);
        if args.pipe != MSM_PIPE_3D0 || args.pad != 0 || !named || args.len as usize > PAGE_SIZE {
            return Err(EINVAL);
        }
        Ok(0)
    }

    pub(crate) fn gem_new(
        dev: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_gem_new,
        file: &File,
    ) -> Result<u32> {
        let object = buffer::create(dev, args.size, args.flags)?;
        args.handle = object.create_handle(file)?;
        Ok(0)
    }

    pub(crate) fn gem_info(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_gem_info,
        file: &File,
    ) -> Result<u32> {
        let immediate = matches!(
            args.info,
            MSM_INFO_GET_OFFSET | MSM_INFO_GET_IOVA | MSM_INFO_SET_IOVA | MSM_INFO_GET_FLAGS
        );
        if args.pad != 0 || immediate && args.len != 0 {
            return Err(EINVAL);
        }
        let object: ARef<Object> = Object::lookup_handle(file, args.handle)?;
        match args.info {
            MSM_INFO_GET_OFFSET => args.value = object.create_mmap_offset()?,
            MSM_INFO_GET_IOVA => args.value = object.address()?.into(),
            // This is for GPUs that have an address space for each process.
            MSM_INFO_SET_IOVA => return Err(EOPNOTSUPP),
            MSM_INFO_GET_FLAGS if object.is_imported() => return Err(EINVAL),
            MSM_INFO_GET_FLAGS => args.value = object.flags.into(),
            MSM_INFO_SET_NAME => {
                if args.len >= NAME_SIZE {
                    return Err(EINVAL);
                }
                let mut name = read(args.value, args.len)?;
                let end = name.iter().position(|c| !matches!(c, b' '..=b'~'));
                name.truncate(end.unwrap_or(name.len()));
                object.notes.lock().name = name;
            }
            MSM_INFO_GET_NAME => {
                let notes = object.notes.lock();
                args.len = give(args.value, args.len, &notes.name)?;
            }
            MSM_INFO_SET_METADATA => {
                if args.len > MOST_METADATA {
                    return Err(EOVERFLOW);
                }
                let metadata = read(args.value, args.len)?;
                object.notes.lock().metadata = metadata;
            }
            MSM_INFO_GET_METADATA => {
                let notes = object.notes.lock();
                args.len = give(args.value, args.len, &notes.metadata)?;
            }
            _ => return Err(EINVAL),
        }
        Ok(0)
    }

    pub(crate) fn gem_cpu_prep(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_gem_cpu_prep,
        file: &File,
    ) -> Result<u32> {
        if args.op & !MSM_PREP_FLAGS != 0 {
            return Err(EINVAL);
        }
        let object: ARef<Object> = Object::lookup_handle(file, args.handle)?;
        let patience = if args.op & MSM_PREP_NOSYNC != 0 {
            Patience::NONE
        } else {
            Patience::until(args.timeout.tv_sec, args.timeout.tv_nsec)
        };
        if fences::wait_for(&object, args.op & MSM_PREP_WRITE != 0, patience)? {
            Ok(0)
        } else if patience == Patience::NONE {
            Err(EBUSY)
        } else {
            Err(ETIMEDOUT)
        }
    }

    pub(crate) fn gem_cpu_fini(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_gem_cpu_fini,
        file: &File,
    ) -> Result<u32> {
        let _: ARef<Object> = Object::lookup_handle(file, args.handle)?;
        Ok(0)
    }

    pub(crate) fn wait_fence(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_wait_fence,
        file: &File,
    ) -> Result<u32> {
        if args.flags & !MSM_WAIT_FENCE_FLAGS != 0 {
            return Err(EINVAL);
        }
        let client = file.inner();
        client.failures(args.queueid)?;
        let Some(fence) = client.gpu.job(args.fence)? else {
            return Ok(0);
        };
        let patience = Patience::until(args.timeout.tv_sec, args.timeout.tv_nsec);
        if fences::wait(&fence, patience)? {
            Ok(0)
        } else {
            Err(ETIMEDOUT)
        }
    }

    /// Notes whether a buffer's contents are needed. They are always kept.
    pub(crate) fn gem_madvise(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_gem_madvise,
        file: &File,
    ) -> Result<u32> {
        if !matches!(args.madv, MSM_MADV_WILLNEED | MSM_MADV_DONTNEED) {
            return Err(EINVAL);
        }
        let _: ARef<Object> = Object::lookup_handle(file, args.handle)?;
        args.retained = 1;
        Ok(0)
    }

    pub(crate) fn submitqueue_new(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_submitqueue,
        file: &File,
    ) -> Result<u32> {
        if args.flags != 0 || args.prio >= PRIORITIES {
            return Err(EINVAL);
        }
        let client = file.inner();
        let mut queues = client.queues.lock();
        let id = queues.next;
        queues.open.push(Queue::new(id)?, GFP_KERNEL)?;
        queues.next = id.wrapping_add(1);
        args.id = id;
        Ok(0)
    }

    pub(crate) fn submitqueue_close(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        id: &mut u32,
        file: &File,
    ) -> Result<u32> {
        let client = file.inner();
        let mut queues = client.queues.lock();
        let place = queues.open.iter().position(|queue| queue.id == *id);
        // The first queue is there for as long as the file is open.
        let place = place.filter(|_| *id != 0).ok_or(ENOENT)?;
        queues.open.remove(place)?;
        Ok(0)
    }

    pub(crate) fn submitqueue_query(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_submitqueue_query,
        file: &File,
    ) -> Result<u32> {
        if args.pad != 0 {
            return Err(EINVAL);
        }
        let failures = file.inner().failures(args.id)?;
        if args.param != MSM_SUBMITQUEUE_PARAM_FAULTS {
            return Err(EINVAL);
        }
        let failures = failures.load(Relaxed).to_ne_bytes();
        if args.len == 0 {
            args.len = failures.len() as u32;
            return Ok(0);
        }
        args.len = args.len.min(failures.len() as u32);
        user(args.data, args.len)
            .writer()
            .write_slice(&failures[..args.len as usize])?;
        Ok(0)
    }
}

/// Writes `bytes` to user space, which has room for `room`, and returns how many they are. With no
/// address, it only returns that.
fn give(address: u64, room: u32, bytes: &[u8]) -> Result<u32> {
    let size = bytes.len() as u32;
    if address != 0 {
        if room < size {
            return Err(ETOOSMALL);
        }
        user(address, size).writer().write_slice(bytes)?;
    }
    Ok(size)
}
