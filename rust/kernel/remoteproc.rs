// SPDX-License-Identifier: GPL-2.0

//! Remote processors: drivers that load and boot the firmware of another core.
//!
//! C header: [`include/linux/remoteproc.h`](srctree/include/linux/remoteproc.h)

use crate::{
    bindings,
    device::{
        Bound,
        Device, //
    },
    error::{
        from_result,
        to_result, //
    },
    prelude::*,
    reserved_mem,
    sync::Arc,
    types::Opaque,
};

use core::{
    marker::PhantomData,
    mem::ManuallyDrop,
    ptr::{
        self,
        NonNull, //
    },
};

/// The class of the ELF core dump that describes a crashed remote processor's memory.
#[repr(u8)]
pub enum ElfClass {
    /// A 32-bit ELF file.
    Elf32 = bindings::ELFCLASS32 as u8,
    /// A 64-bit ELF file.
    Elf64 = bindings::ELFCLASS64 as u8,
}

/// Why a remote processor is reported as crashed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CrashType {
    /// Its watchdog expired.
    Watchdog,
    /// It reported a fatal error.
    FatalError,
}

/// The operations of a remote processor.
///
/// The remoteproc core calls them one at a time, with the remote processor's lock held.
pub trait Operations: Send + Sync + Sized {
    /// Loads the firmware into the remote processor's memory.
    fn load(&self, rproc: &Locked, fw: &Firmware) -> Result;

    /// Registers the memory to dump after a crash, with [`Locked::add_dump_segment`].
    ///
    /// Called ahead of [`Operations::load`], so `fw` was not checked in any way.
    fn register_dump_segments(&self, rproc: &Locked, fw: &Firmware) -> Result;

    /// Boots the remote processor. If this fails it must not be left running.
    fn start(&self, rproc: &Locked) -> Result;

    /// Stops the remote processor, which may have crashed.
    ///
    /// Called again for one that is stopped already, if it could not be recovered from a crash.
    fn stop(&self, rproc: &Locked) -> Result;

    /// Returns where `len` bytes at the remote processor's address `da` are mapped.
    fn da_to_va(&self, da: u64, len: usize) -> Option<reserved_mem::Slice<'_>>;
}

/// A firmware image, as passed to [`Operations`].
///
/// # Invariants
///
/// The pointer is valid, and so is its data, which nobody modifies.
#[repr(transparent)]
pub struct Firmware(Opaque<bindings::firmware>);

impl Firmware {
    /// Returns a pointer to the C object.
    pub fn as_raw(&self) -> *const bindings::firmware {
        self.0.get()
    }

    /// Returns the image.
    pub fn data(&self) -> &[u8] {
        // SAFETY: `self` is valid by the type invariants.
        let fw = unsafe { &*self.as_raw() };
        if fw.data.is_null() {
            return &[];
        }
        // SAFETY: `data` is valid for `size` bytes and nobody modifies it.
        unsafe { core::slice::from_raw_parts(fw.data, fw.size) }
    }
}

/// A remote processor whose lock is held, as passed to [`Operations`].
///
/// # Invariants
///
/// The pointer is valid and the remote processor's lock is held.
#[repr(transparent)]
pub struct Locked(Opaque<bindings::rproc>);

impl Locked {
    /// Returns the name of the firmware, which userspace can change while the lock is not held.
    pub fn firmware_name(&self) -> &CStr {
        // SAFETY: By the type invariants the lock that protects the name is held.
        unsafe { CStr::from_char_ptr((*self.0.get()).firmware) }
    }

    /// Adds `size` bytes at the remote processor's address `da` to its core dump.
    pub fn add_dump_segment(&self, da: bindings::dma_addr_t, size: usize) -> Result {
        // SAFETY: By the type invariants the lock that protects the list of segments is held.
        to_result(unsafe { bindings::rproc_coredump_add_segment(self.0.get(), da, size) })
    }
}

/// A reference to a remote processor.
///
/// # Invariants
///
/// `rproc` is valid and this object owns a reference to it. Its parent device is valid for `'a`.
pub struct RemoteProc<'a> {
    rproc: NonNull<bindings::rproc>,
    _parent: PhantomData<&'a Device<Bound>>,
}

impl RemoteProc<'_> {
    /// Returns a pointer to the C object.
    pub fn as_raw(&self) -> *mut bindings::rproc {
        self.rproc.as_ptr()
    }

    /// Reports that the remote processor crashed, for the core to recover it.
    ///
    /// This does nothing unless the remote processor is registered and runs. It can be called from
    /// any context.
    pub fn report_crash(&self, crash: CrashType) {
        let crash = match crash {
            CrashType::Watchdog => bindings::rproc_crash_type_RPROC_WATCHDOG,
            CrashType::FatalError => bindings::rproc_crash_type_RPROC_FATAL_ERROR,
        };
        // SAFETY: The remote processor and its parent are valid by the type invariants. The core
        // ignores the report from the moment the remote processor is being deleted.
        unsafe { bindings::rproc_report_crash(self.as_raw(), crash) };
    }
}

impl Clone for RemoteProc<'_> {
    fn clone(&self) -> Self {
        // SAFETY: `self` owns a reference, so the device is valid.
        unsafe { bindings::get_device(&raw mut (*self.as_raw()).dev) };
        // INVARIANT: The new object owns the reference just taken.
        Self {
            rproc: self.rproc,
            _parent: PhantomData,
        }
    }
}

impl Drop for RemoteProc<'_> {
    fn drop(&mut self) {
        // SAFETY: This object owns a reference by the type invariants.
        unsafe { bindings::put_device(&raw mut (*self.as_raw()).dev) };
    }
}

// SAFETY: The reference count is atomic and `report_crash()` can be called from any thread.
unsafe impl Send for RemoteProc<'_> {}

// SAFETY: As above.
unsafe impl Sync for RemoteProc<'_> {}

/// A remote processor that was allocated, but not registered yet.
///
/// # Invariants
///
/// `rproc` was allocated with the operations of `T` and nobody else registers it.
pub struct Unregistered<'a, T: Operations> {
    rproc: RemoteProc<'a>,
    _ops: PhantomData<fn(T)>,
}

impl<'a, T: Operations + 'a> Unregistered<'a, T> {
    const OPS: bindings::rproc_ops = bindings::rproc_ops {
        load: Some(Self::load),
        parse_fw: Some(Self::parse_fw),
        start: Some(Self::start),
        stop: Some(Self::stop),
        da_to_va: Some(Self::da_to_va),
        coredump: Some(Self::coredump),
        ..pin_init::zeroed()
    };

    /// Allocates a remote processor with the parent device `dev`.
    ///
    /// `name` is what userspace sees as its name, `firmware` the file it boots.
    pub fn new(dev: &'a Device<Bound>, name: &CStr, firmware: &CStr) -> Result<Self> {
        // SAFETY: `dev` is a valid device, and the core copies the strings and the operations.
        let rproc = unsafe {
            bindings::rproc_alloc(
                dev.as_raw(),
                name.as_char_ptr(),
                &Self::OPS,
                firmware.as_char_ptr(),
                0,
            )
        };

        // INVARIANT: `rproc_alloc()` returned the only reference, and `dev` is bound for `'a`.
        Ok(Self {
            rproc: RemoteProc {
                rproc: NonNull::new(rproc).ok_or(ENOMEM)?,
                _parent: PhantomData,
            },
            _ops: PhantomData,
        })
    }

    /// Returns a reference to the remote processor.
    pub fn get(&self) -> RemoteProc<'a> {
        self.rproc.clone()
    }

    /// Returns a pointer to the C object.
    pub fn as_raw(&self) -> *mut bindings::rproc {
        self.rproc.as_raw()
    }

    /// Sets what kind of ELF file the core dumps are, `machine` being an `EM_*` constant.
    pub fn set_elf_info(&mut self, class: ElfClass, machine: u16) -> Result {
        // SAFETY: The remote processor is valid and not registered yet, so nobody else uses it.
        to_result(unsafe {
            bindings::rproc_coredump_set_elf_info(self.as_raw(), class as u8, machine)
        })
    }

    /// Returns the private data of a registered remote processor.
    ///
    /// # Safety
    ///
    /// The core must be calling one of `Self::OPS` with `rproc`.
    unsafe fn data<'b>(rproc: *mut bindings::rproc) -> &'b T {
        // SAFETY: `Registration::new()` stored a pointer to a `T` before it registered the remote
        // processor, and `Registration` keeps it until the core calls no more operations.
        unsafe { &*(*rproc).priv_.cast::<T>() }
    }

    /// # Safety
    ///
    /// Only for the remoteproc core, as one of `Self::OPS`.
    unsafe extern "C" fn load(rproc: *mut bindings::rproc, fw: *const bindings::firmware) -> c_int {
        // SAFETY: The core passes valid pointers, with the lock held.
        let (data, rproc, fw) = unsafe { (Self::data(rproc), &*rproc.cast(), &*fw.cast()) };
        from_result(|| data.load(rproc, fw).map(|()| 0))
    }

    /// # Safety
    ///
    /// Only for the remoteproc core, as one of `Self::OPS`.
    unsafe extern "C" fn parse_fw(
        rproc: *mut bindings::rproc,
        fw: *const bindings::firmware,
    ) -> c_int {
        // SAFETY: The core passes valid pointers, with the lock held.
        let (data, rproc, fw) = unsafe { (Self::data(rproc), &*rproc.cast(), &*fw.cast()) };
        from_result(|| data.register_dump_segments(rproc, fw).map(|()| 0))
    }

    /// # Safety
    ///
    /// Only for the remoteproc core, as one of `Self::OPS`.
    unsafe extern "C" fn start(rproc: *mut bindings::rproc) -> c_int {
        // SAFETY: The core passes a valid pointer, with the lock held.
        let (data, rproc) = unsafe { (Self::data(rproc), &*rproc.cast()) };
        from_result(|| data.start(rproc).map(|()| 0))
    }

    /// # Safety
    ///
    /// Only for the remoteproc core, as one of `Self::OPS`.
    unsafe extern "C" fn stop(rproc: *mut bindings::rproc) -> c_int {
        // SAFETY: The core passes a valid pointer, with the lock held.
        let (data, rproc) = unsafe { (Self::data(rproc), &*rproc.cast()) };
        from_result(|| data.stop(rproc).map(|()| 0))
    }

    /// # Safety
    ///
    /// Only for the remoteproc core, as one of `Self::OPS`.
    unsafe extern "C" fn da_to_va(
        rproc: *mut bindings::rproc,
        da: u64,
        len: usize,
        is_iomem: *mut bool,
    ) -> *mut c_void {
        // SAFETY: The core calls this with a valid pointer.
        let data = unsafe { Self::data(rproc) };
        let Some(mem) = data.da_to_va(da, len) else {
            return ptr::null_mut();
        };
        if !is_iomem.is_null() {
            // SAFETY: The core passes null or a valid pointer.
            unsafe { *is_iomem = true };
        }
        mem.as_ptr()
    }

    /// Dumps the memory of a crashed remote processor that was just stopped to recover it.
    ///
    /// # Safety
    ///
    /// Only for the remoteproc core, as one of `Self::OPS`.
    unsafe extern "C" fn coredump(rproc: *mut bindings::rproc) {
        // SAFETY: The core passes a valid pointer, with the lock held.
        unsafe { bindings::rproc_coredump(rproc) };

        // By now the state is offline, and it would stay so if booting again failed. The start
        // that userspace asked for still counts, though: the core would refuse to stop the remote
        // processor, and take a new start for one of a remote processor that runs already. While
        // it is crashed, it can be stopped, or recovered again.
        // SAFETY: As above; the lock protects the state.
        unsafe { (*rproc).state = bindings::rproc_state_RPROC_CRASHED };
    }
}

/// The registration of a remote processor, with its subdevices `S`.
///
/// Dropping it stops the remote processor and unregisters it, and then drops the subdevices.
pub struct Registration<'a, T: Operations + 'a, S> {
    rproc: ManuallyDrop<RemoteProc<'a>>,
    subdevs: ManuallyDrop<S>,
    data: ManuallyDrop<Arc<T>>,
}

impl<'a, T: Operations + 'a, S> Registration<'a, T, S> {
    /// Registers a remote processor. The core then boots it, without waiting for that.
    ///
    /// `subdevs` are what the driver added to the remote processor's list of subdevices; dropping
    /// them has to remove them from it.
    ///
    /// # Safety
    ///
    /// The returned object must be dropped before `'a` ends; it must not be leaked.
    pub unsafe fn new(rproc: Unregistered<'a, T>, subdevs: S, data: Arc<T>) -> Result<Self> {
        let this = Self {
            rproc: ManuallyDrop::new(rproc.rproc),
            subdevs: ManuallyDrop::new(subdevs),
            data: ManuallyDrop::new(data),
        };
        let raw = this.rproc.as_raw();

        // If `device_add()` fails within `rproc_add()`, that drops a reference of the caller's.
        // Nothing tells this from its other failures, after which the extra reference is leaked.
        let extra = ManuallyDrop::new(RemoteProc::clone(&this.rproc));

        // SAFETY: The remote processor is valid and not registered, its operations are those of `T`
        // and `this.data` keeps its private data until `Drop` has unregistered it.
        let ret = to_result(unsafe {
            (*raw).priv_ = Arc::as_ptr(&this.data).cast_mut().cast();
            bindings::rproc_add(raw)
        });
        match ret {
            Ok(()) => {
                drop(ManuallyDrop::into_inner(extra));
                Ok(this)
            }
            Err(e) => {
                let mut this = ManuallyDrop::new(this);
                // SAFETY: `this` is not used again and its own `Drop` does not run.
                unsafe { this.release() };
                Err(e)
            }
        }
    }

    /// Drops the fields in the order their teardown needs.
    ///
    /// # Safety
    ///
    /// The remote processor must not be registered, and `self` must not be used again.
    unsafe fn release(&mut self) {
        // SAFETY: The caller does not use the fields again. The subdevices go first, as they are
        // in the remote processor's list.
        unsafe {
            ManuallyDrop::drop(&mut self.subdevs);
            ManuallyDrop::drop(&mut self.rproc);
            ManuallyDrop::drop(&mut self.data);
        }
    }
}

impl<'a, T: Operations + 'a, S> Drop for Registration<'a, T, S> {
    fn drop(&mut self) {
        let raw = self.rproc.as_raw();

        // SAFETY: The remote processor is registered.
        unsafe { bindings::rproc_del(raw) };

        // `rproc_del()` does not stop a remote processor whose lock it had to wait for if a signal
        // arrives meanwhile. Now that nothing can start it again there is nobody to wait for.
        loop {
            // SAFETY: The remote processor is valid, and its lock protects the state.
            let state = unsafe {
                bindings::mutex_lock(&raw mut (*raw).lock);
                let state = (*raw).state;
                bindings::mutex_unlock(&raw mut (*raw).lock);
                state
            };
            if state == bindings::rproc_state_RPROC_OFFLINE {
                break;
            }
            // SAFETY: The remote processor is valid.
            if unsafe { bindings::rproc_shutdown(raw) } != 0 {
                break;
            }
        }

        // If it could not be stopped, holders of a reference could try that again later.
        // SAFETY: The operations are the remote processor's own copy, protected by its lock.
        unsafe {
            bindings::mutex_lock(&raw mut (*raw).lock);
            (*(*raw).ops).stop = None;
            (*(*raw).ops).da_to_va = None;
            (*raw).priv_ = ptr::null_mut();
            bindings::mutex_unlock(&raw mut (*raw).lock);
        }

        // SAFETY: The remote processor is not registered any more and `self` is going away.
        unsafe { self.release() };
    }
}

// SAFETY: Unregistering can happen on any thread, `T` is `Send` and `Sync`, and `S` is `Send`.
unsafe impl<'a, T: Operations + 'a, S: Send> Send for Registration<'a, T, S> {}

// SAFETY: A shared reference gives access to nothing.
unsafe impl<'a, T: Operations + 'a, S> Sync for Registration<'a, T, S> {}
