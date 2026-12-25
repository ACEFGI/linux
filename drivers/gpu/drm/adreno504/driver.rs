// SPDX-License-Identifier: GPL-2.0

//! What binds the driver to the GPU, and offers it to user space.

use kernel::{
    device::{self, Bound, Core},
    dma::{Device as _, DmaMask},
    drm::{self, gem::shmem, ioctl},
    ioctl::{_IOW, _IOWR},
    irq::{self, Flags, ThreadedRegistration},
    of, platform,
    prelude::*,
    sync::Arc,
    uapi::*,
};

use crate::{
    buffer::Buffer,
    client::Client,
    gpu::Gpu,
    hardware::Machine,
    space::{Faults, Space},
};

/// The DRM device.
pub(crate) struct Adreno;

pub(crate) type Device = drm::Device<Adreno>;

/// What the DRM device holds.
pub(crate) struct Data {
    pub(crate) gpu: &'static Gpu,
}

/// The number of a call that only passes a `T` to the driver.
const fn takes<T>(command: u32) -> u32 {
    _IOW::<T>(DRM_IOCTL_BASE as u32, DRM_COMMAND_BASE + command)
}

/// The number of a call that gives a `T` back too.
const fn returns<T>(command: u32) -> u32 {
    _IOWR::<T>(DRM_IOCTL_BASE as u32, DRM_COMMAND_BASE + command)
}

const DRM_IOCTL_MSM_GET_PARAM: u32 = returns::<drm_msm_param>(DRM_MSM_GET_PARAM);
const DRM_IOCTL_MSM_SET_PARAM: u32 = takes::<drm_msm_param>(DRM_MSM_SET_PARAM);
const DRM_IOCTL_MSM_GEM_NEW: u32 = returns::<drm_msm_gem_new>(DRM_MSM_GEM_NEW);
const DRM_IOCTL_MSM_GEM_INFO: u32 = returns::<drm_msm_gem_info>(DRM_MSM_GEM_INFO);
const DRM_IOCTL_MSM_GEM_CPU_PREP: u32 = takes::<drm_msm_gem_cpu_prep>(DRM_MSM_GEM_CPU_PREP);
const DRM_IOCTL_MSM_GEM_CPU_FINI: u32 = takes::<drm_msm_gem_cpu_fini>(DRM_MSM_GEM_CPU_FINI);
const DRM_IOCTL_MSM_GEM_SUBMIT: u32 = returns::<drm_msm_gem_submit>(DRM_MSM_GEM_SUBMIT);
const DRM_IOCTL_MSM_WAIT_FENCE: u32 = takes::<drm_msm_wait_fence>(DRM_MSM_WAIT_FENCE);
const DRM_IOCTL_MSM_GEM_MADVISE: u32 = returns::<drm_msm_gem_madvise>(DRM_MSM_GEM_MADVISE);
const DRM_IOCTL_MSM_SUBMITQUEUE_NEW: u32 = returns::<drm_msm_submitqueue>(DRM_MSM_SUBMITQUEUE_NEW);
const DRM_IOCTL_MSM_SUBMITQUEUE_CLOSE: u32 = takes::<__u32>(DRM_MSM_SUBMITQUEUE_CLOSE);
const DRM_IOCTL_MSM_SUBMITQUEUE_QUERY: u32 =
    takes::<drm_msm_submitqueue_query>(DRM_MSM_SUBMITQUEUE_QUERY);

#[vtable]
impl drm::Driver for Adreno {
    type Data = Data;
    type RegistrationData<'a> = ();
    type File = Client;
    type Object = shmem::Object<Buffer>;
    type ParentDevice<Ctx: device::DeviceContext> = platform::Device<Ctx>;

    /// The name and the version by which Mesa knows what it can ask for.
    const INFO: drm::DriverInfo = drm::DriverInfo {
        major: 1,
        minor: 13,
        patchlevel: 0,
        name: c"msm",
        desc: c"Adreno 504",
    };
    const FEAT_RENDER: bool = true;

    kernel::declare_drm_ioctls! {
        (MSM_GET_PARAM, drm_msm_param, ioctl::RENDER_ALLOW, Client::get_param),
        (MSM_SET_PARAM, drm_msm_param, ioctl::RENDER_ALLOW, Client::set_param),
        (MSM_GEM_NEW, drm_msm_gem_new, ioctl::RENDER_ALLOW, Client::gem_new),
        (MSM_GEM_INFO, drm_msm_gem_info, ioctl::RENDER_ALLOW, Client::gem_info),
        (MSM_GEM_CPU_PREP, drm_msm_gem_cpu_prep, ioctl::RENDER_ALLOW, Client::gem_cpu_prep),
        (MSM_GEM_CPU_FINI, drm_msm_gem_cpu_fini, ioctl::RENDER_ALLOW, Client::gem_cpu_fini),
        (MSM_GEM_SUBMIT, drm_msm_gem_submit, ioctl::RENDER_ALLOW, Client::gem_submit),
        (MSM_WAIT_FENCE, drm_msm_wait_fence, ioctl::RENDER_ALLOW, Client::wait_fence),
        (MSM_GEM_MADVISE, drm_msm_gem_madvise, ioctl::RENDER_ALLOW, Client::gem_madvise),
        (MSM_SUBMITQUEUE_NEW, drm_msm_submitqueue, ioctl::RENDER_ALLOW, Client::submitqueue_new),
        (MSM_SUBMITQUEUE_CLOSE, __u32, ioctl::RENDER_ALLOW, Client::submitqueue_close),
        (MSM_SUBMITQUEUE_QUERY, drm_msm_submitqueue_query, ioctl::RENDER_ALLOW, Client::submitqueue_query),
    }
}

/// The platform driver.
pub(crate) struct Driver;

/// What the driver holds while it is bound, which is for as long as the system runs.
#[pin_data]
pub(crate) struct Bond<'bound> {
    gpu: &'static Gpu,
    space: Arc<Space>,
    #[pin]
    _registration: drm::Registration<'bound, Adreno>,
}

kernel::of_device_table!(
    OF_TABLE,
    <Driver as platform::Driver>::IdInfo,
    [(of::DeviceId::new(c"qcom,adreno-504.0"), ())]
);

impl platform::Driver for Driver {
    type IdInfo = ();
    type Data<'bound> = Bond<'bound>;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);
    const SUPPRESS_BIND_ATTRS: bool = true;

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        pin_init::pin_init_scope(move || {
            // SAFETY: Nothing uses the device for DMA yet.
            unsafe { pdev.dma_set_mask_and_coherent(DmaMask::new::<32>())? };

            let gpu = {
                let bound: &platform::Device<Bound> = pdev;
                // SAFETY: The device is part of the chip, the driver is built in, and
                // `SUPPRESS_BIND_ATTRS` keeps user space from unbinding it, so that the device
                // stays bound once this function succeeds. If it fails, what refers to the device
                // is dropped before it returns, or is never used again.
                let forever = unsafe {
                    core::mem::transmute::<&platform::Device<Bound>, &'static platform::Device<Bound>>(
                        bound,
                    )
                };
                start(forever)?
            };
            let (gpu, space) = gpu;
            let drm = drm::UnregisteredDevice::<Adreno>::new(pdev, Ok(Data { gpu }))?;

            Ok(try_pin_init!(Bond {
                gpu,
                space,
                // SAFETY: This is dropped when the driver is unbound.
                _registration <- unsafe { drm::Registration::new(pdev.as_ref(), drm, ()) },
            }))
        })
    }

    fn shutdown<'bound>(dev: &'bound platform::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        if let Err(e) = this.gpu.rest(true) {
            dev_err!(dev, "the GPU is still on: {e:?}\n");
        }
    }

    fn suspend<'bound>(
        _: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        this.gpu.rest(false)?;
        this.space.stop();
        Ok(())
    }

    fn resume<'bound>(
        _: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        this.space.start()
    }
}

/// Makes the GPU and its address space, and starts to handle their interrupts.
fn start(pdev: &'static platform::Device<Bound>) -> Result<(&'static Gpu, Arc<Space>)> {
    let dev = pdev.as_ref();
    let machine = Machine::get(pdev)?;
    let space = Space::new(pdev)?;
    let faults = {
        let request = pdev.irq_by_index(1)?;
        let handler = Ok::<_, Error>(Faults(space.clone()));
        // SAFETY: If this is not dropped, the device stays bound, and the handler is built in.
        let registration = unsafe {
            irq::Registration::new(request, Flags::TRIGGER_NONE, c"adreno504-mmu", handler)
        };
        KBox::pin_init(registration, GFP_KERNEL)?
    };
    let registration = {
        let request = pdev.irq_by_index(0)?;
        let gpu = Gpu::new(dev, machine, space.clone())?;
        // SAFETY: As above.
        let registration =
            unsafe { ThreadedRegistration::new(request, Flags::TRIGGER_NONE, c"adreno504", gpu) };
        KBox::pin_init(registration, GFP_KERNEL)?
    };
    registration.handler().set_thread(registration.waker())?;

    // SAFETY: Neither is moved, as nothing gets at the boxes any more.
    let registration = unsafe {
        KBox::leak(Pin::into_inner_unchecked(faults));
        KBox::leak(Pin::into_inner_unchecked(registration))
    };
    Ok((registration.handler(), space))
}
