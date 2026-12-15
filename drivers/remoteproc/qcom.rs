// SPDX-License-Identifier: GPL-2.0

//! The Qualcomm services that booting a remote processor takes: firmware loading and
//! authentication, shared memory, and the subdevices that track the remote processor's state.

use core::{
    marker::PhantomData,
    ptr::NonNull, //
};
use kernel::{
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
    remoteproc::{
        Firmware,
        Operations,
        RemoteProc,
        Unregistered, //
    },
    reserved_mem::ReservedMem,
    types::Opaque,
};

/// An image that the Peripheral Authentication Service verifies, and the core that it boots.
#[derive(Clone, Copy)]
pub(crate) struct Pas(u32);

impl Pas {
    /// Gets the service for image `id`.
    pub(crate) fn get(dev: &Device, id: u32) -> Result<Self> {
        // SAFETY: This can be called at any time.
        if !unsafe { bindings::qcom_pas_is_available() } {
            return Err(EPROBE_DEFER);
        }
        // SAFETY: The service is available.
        if !unsafe { bindings::qcom_pas_supported(id) } {
            dev_err!(dev, "PAS does not support image {id}\n");
            return Err(ENXIO);
        }
        Ok(Self(id))
    }

    /// Loads the image `fw`, whose segments may be in separate files named after `name`, into
    /// `mem`.
    ///
    /// Returns the address at which the image believes the start of `mem` to be.
    pub(crate) fn load(
        self,
        dev: &Device<Bound>,
        fw: &Firmware,
        name: &CStr,
        mem: &ReservedMem<'_>,
    ) -> Result<u64> {
        let mut reloc = 0;
        // SAFETY: All pointers are valid, and `mem` is mapped for its whole size.
        to_result(unsafe {
            bindings::qcom_mdt_load(
                dev.as_raw(),
                fw.as_raw(),
                name.as_char_ptr(),
                self.0 as c_int,
                mem.as_ptr(),
                mem.phys(),
                mem.size(),
                &mut reloc,
            )
        })?;
        Ok(reloc)
    }

    /// Authenticates the loaded image and releases the core from reset.
    pub(crate) fn auth_and_reset(self) -> Result {
        // SAFETY: The service was available when `self` was made, and checks whether it still is.
        to_result(unsafe { bindings::qcom_pas_auth_and_reset(self.0) })
    }

    /// Puts the core back into reset.
    pub(crate) fn shutdown(self) -> Result {
        // SAFETY: As above.
        to_result(unsafe { bindings::qcom_pas_shutdown(self.0) })
    }
}

/// Records where an image was loaded, for tools that look at a dump of the whole memory.
pub(crate) fn store_image_info(name: &CStr, mem: &ReservedMem<'_>) {
    // SAFETY: `name` is a valid C string. This fails on systems without the table, which is fine.
    unsafe { bindings::qcom_pil_info_store(name.as_char_ptr(), mem.phys(), mem.size()) };
}

/// Copies the string in the shared memory item `item` into `buf`, as far as it fits.
pub(crate) fn smem_string(item: u32, buf: &mut [u8]) -> Result<&[u8]> {
    let mut size = 0;
    // SAFETY: `size` can be written. The result is an error or valid for `size` bytes.
    let src = from_err_ptr(unsafe {
        bindings::qcom_smem_get(bindings::QCOM_SMEM_HOST_ANY as u32, item, &mut size)
    })?
    .cast::<u8>();

    let mut len = 0;
    for (i, dst) in buf.iter_mut().take(size).enumerate() {
        // SAFETY: `i` is less than `size`. The remote processor may write to the item, so it is
        // read only once.
        *dst = unsafe { src.add(i).read_volatile() };
        if *dst == 0 {
            break;
        }
        len = i + 1;
    }
    Ok(&buf[..len])
}

/// One bit of state that the remote processor watches.
///
/// # Invariants
///
/// `state` was returned by `qcom_smem_state_get()` and is owned by this object.
pub(crate) struct SmemState<'a> {
    state: NonNull<bindings::qcom_smem_state>,
    mask: u32,
    _dev: PhantomData<&'a Device<Bound>>,
}

impl<'a> SmemState<'a> {
    /// Gets the state that `dev`'s firmware node names `name`.
    pub(crate) fn get(dev: &'a Device<Bound>, name: &CStr) -> Result<Self> {
        let mut bit = 0;
        // SAFETY: `dev` and `name` are valid and `bit` can be written.
        let state = from_err_ptr(unsafe {
            bindings::qcom_smem_state_get(dev.as_raw(), name.as_char_ptr(), &mut bit)
        })?;

        // INVARIANT: `qcom_smem_state_get()` returned a state that the caller has to put.
        Ok(Self {
            state: NonNull::new(state).ok_or(ENODEV)?,
            mask: 1u32.checked_shl(bit).ok_or(EINVAL)?,
            _dev: PhantomData,
        })
    }

    /// Sets or clears the bit.
    pub(crate) fn set(&self, on: bool) -> Result {
        let value = if on { self.mask } else { 0 };
        // SAFETY: `self.state` is valid by the type invariants.
        to_result(unsafe {
            bindings::qcom_smem_state_update_bits(self.state.as_ptr(), self.mask, value)
        })
    }
}

impl Drop for SmemState<'_> {
    fn drop(&mut self) {
        // SAFETY: By the type invariants this object owns the state.
        unsafe { bindings::qcom_smem_state_put(self.state.as_ptr()) };
    }
}

// SAFETY: A state is reference counted and not tied to a thread.
unsafe impl Send for SmemState<'_> {}

// SAFETY: The providers of states do their own locking.
unsafe impl Sync for SmemState<'_> {}

/// The shared memory driver (SMD) link to a remote processor, present while that runs.
///
/// # Invariants
///
/// `subdev` is in the list of subdevices of `rproc`, and was initialized.
pub(crate) struct SmdSubdev<'a> {
    subdev: KBox<Opaque<bindings::qcom_rproc_subdev>>,
    rproc: RemoteProc<'a>,
}

impl<'a> SmdSubdev<'a> {
    /// Adds the link that the parent device's node describes, if it does.
    ///
    /// # Safety
    ///
    /// The returned object must be dropped before the remote processor is registered, or else by
    /// its `Registration`.
    pub(crate) unsafe fn add<T: Operations + 'a>(rproc: &mut Unregistered<'a, T>) -> Result<Self> {
        let subdev = KBox::new(Opaque::new(pin_init::zeroed()), GFP_KERNEL)?;
        // SAFETY: The remote processor is not registered, so that its list does not change
        // meanwhile. `subdev` was zeroed, and stays in place until `Drop` removes it.
        unsafe { bindings::qcom_add_smd_subdev(rproc.as_raw(), subdev.get()) };
        Ok(Self {
            subdev,
            rproc: rproc.get(),
        })
    }
}

impl Drop for SmdSubdev<'_> {
    fn drop(&mut self) {
        // SAFETY: By the type invariants the subdevice is in the list, which nobody uses now as
        // promised to `add()`.
        unsafe { bindings::qcom_remove_smd_subdev(self.rproc.as_raw(), self.subdev.get()) };
    }
}

// SAFETY: Subdevices are not tied to a thread.
unsafe impl Send for SmdSubdev<'_> {}

/// The system monitor's entry for a remote processor, which tells the others about its state.
///
/// # Invariants
///
/// `sysmon` was returned by `qcom_add_sysmon_subdev()` and is in the list of subdevices of
/// `_rproc`.
pub(crate) struct SysmonSubdev<'a> {
    sysmon: *mut bindings::qcom_sysmon,
    _rproc: RemoteProc<'a>,
}

impl<'a> SysmonSubdev<'a> {
    /// Adds an entry named `name` with the service instance `ssctl`.
    ///
    /// # Safety
    ///
    /// The returned object must be dropped before the remote processor is registered, or else by
    /// its `Registration`.
    pub(crate) unsafe fn add<T: Operations + 'a>(
        rproc: &mut Unregistered<'a, T>,
        name: &'static CStr,
        ssctl: c_int,
    ) -> Result<Self> {
        // SAFETY: The remote processor is not registered, so that its list does not change
        // meanwhile. `name` is valid for ever.
        let sysmon = from_err_ptr(unsafe {
            bindings::qcom_add_sysmon_subdev(rproc.as_raw(), name.as_char_ptr(), ssctl)
        })?;
        Ok(Self {
            sysmon,
            _rproc: rproc.get(),
        })
    }
}

impl Drop for SysmonSubdev<'_> {
    fn drop(&mut self) {
        // SAFETY: By the type invariants the entry is in the list, which nobody uses now as
        // promised to `add()`.
        unsafe { bindings::qcom_remove_sysmon_subdev(self.sysmon) };
    }
}

// SAFETY: Subdevices are not tied to a thread.
unsafe impl Send for SysmonSubdev<'_> {}
