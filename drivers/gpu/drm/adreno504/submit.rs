// SPDX-License-Identifier: GPL-2.0

//! Taking a job from user space.

use kernel::{
    bindings,
    drm::{self, gem::BaseObject},
    error::code::EINVAL,
    fs::file::FileDescriptorReservation,
    prelude::*,
    uaccess::{UserPtr, UserSlice, UserSliceReader},
    uapi::*,
};

use crate::{
    buffer::{self, Object},
    client::{Client, File},
    commands::{self, Command},
    driver::Adreno,
    fences,
    gpu::Use,
    ring,
};

/// The most buffers, and commands, that a job can have.
const MOST: u32 = 1 << 15;

const FLAGS: u32 = MSM_SUBMIT_NO_IMPLICIT | MSM_SUBMIT_FENCE_FD_IN | MSM_SUBMIT_FENCE_FD_OUT;

const BUFFER_WORDS: usize = size_of::<drm_msm_gem_submit_bo>() / 4;
const COMMAND_WORDS: usize = size_of::<drm_msm_gem_submit_cmd>() / 4;

/// Reads `count` entries of `N` words from user space.
fn entries<const N: usize>(
    address: u64,
    count: u32,
) -> Result<(UserSliceReader, core::ops::Range<u32>)> {
    if count > MOST {
        return Err(EINVAL);
    }
    let address = UserPtr::from_addr(address as usize);
    let slice = UserSlice::new(address, count as usize * N * 4);
    Ok((slice.reader(), 0..count))
}

/// Looks up the buffers of a job, and waits for other devices that use them unless told not to.
fn read_uses(args: &drm_msm_gem_submit, file: &File) -> Result<KVec<Use>> {
    let (mut reader, count) = entries::<BUFFER_WORDS>(args.bos, args.nr_bos)?;
    let own = file.inner().gpu.fences();
    let mut uses = KVec::with_capacity(count.len(), GFP_KERNEL)?;
    for _ in count {
        let [flags, handle, _, _] = reader.read::<[u32; BUFFER_WORDS]>()?;
        let write = flags & MSM_SUBMIT_BO_WRITE != 0;
        if flags & !MSM_SUBMIT_BO_FLAGS != 0 || !write && flags & MSM_SUBMIT_BO_READ == 0 {
            return Err(EINVAL);
        }
        let object = Object::lookup_handle(file, handle).map_err(|_| EINVAL)?;
        if args.flags & MSM_SUBMIT_NO_IMPLICIT == 0 && flags & MSM_SUBMIT_BO_NO_IMPLICIT == 0 {
            fences::wait_for_others(&object, write, own)?;
        }
        uses.push(Use { object, write }, GFP_KERNEL)?;
    }
    Ok(uses)
}

/// Reads the commands of a job, and finds them in its buffers.
fn read_commands(args: &drm_msm_gem_submit, uses: &[Use]) -> Result<KVec<ring::Buffer>> {
    let (mut reader, count) = entries::<COMMAND_WORDS>(args.cmds, args.nr_cmds)?;
    let mut found = KVec::with_capacity(count.len(), GFP_KERNEL)?;
    for _ in count {
        let [kind, buffer, offset, size, _, relocations, _, _] =
            reader.read::<[u32; COMMAND_WORDS]>()?;
        let command = Command {
            kind,
            buffer,
            offset,
            size,
            relocations,
        };
        let object = &uses.get(command.buffer as usize).ok_or(EINVAL)?.object;
        let address = object.address()?.into();
        if let Some(buffer) = commands::locate(&command, address, object.size()).ok_or(EINVAL)? {
            found.push(buffer, GFP_KERNEL)?;
        }
    }
    Ok(found)
}

impl Client {
    pub(crate) fn gem_submit(
        _: &drm::Device<Adreno, drm::Registered>,
        (): &(),
        args: &mut drm_msm_gem_submit,
        file: &File,
    ) -> Result<u32> {
        let known = args.flags & !(MSM_PIPE_ID_MASK | FLAGS) == 0;
        if args.pad != 0 || args.flags & MSM_PIPE_ID_MASK != MSM_PIPE_3D0 || !known {
            return Err(EINVAL);
        }
        let client = file.inner();
        let failures = client.failures(args.queueid)?;

        let out = if args.flags & MSM_SUBMIT_FENCE_FD_OUT != 0 {
            let fd = FileDescriptorReservation::get_unused_fd_flags(bindings::O_CLOEXEC)?;
            Some(fd)
        } else {
            None
        };
        if args.flags & MSM_SUBMIT_FENCE_FD_IN != 0 {
            fences::wait_for_file(args.fence_fd)?;
        }

        let uses = read_uses(args, file)?;
        let commands = read_commands(args, &uses)?;
        for used in &uses {
            buffer::map(&used.object)?;
        }

        let (seqno, end) = client.gpu.submit(commands, uses, failures, out.is_some())?;
        args.fence = seqno;
        if let (Some(fd), Some(end)) = (out, end) {
            args.fence_fd = fd.reserved_fd() as i32;
            fd.fd_install(end);
        }
        Ok(0)
    }
}
