// SPDX-License-Identifier: GPL-2.0

//! The commands of a job, as user space describes them.

use super::ring::Buffer;

const RUN: u32 = 1;
/// Commands that others jump to, and that the ring therefore does not.
const TARGET: u32 = 2;
/// Commands that bring the state of a context back, which are run like any others.
const RESTORE: u32 = 3;

/// The most words that the packet for a buffer has room for.
const LONGEST: u32 = 0xf_ffff;

/// A part of a buffer object, in bytes.
pub(crate) struct Command {
    pub(crate) kind: u32,
    /// Which of the job's buffer objects.
    pub(crate) buffer: u32,
    pub(crate) offset: u32,
    pub(crate) size: u32,
    /// How many addresses the kernel should fill in, which it does not.
    pub(crate) relocations: u32,
}

/// Finds `command` in its buffer object, which has `size` bytes from `address` on. Returns `None` if
/// it is not valid, and `Some(None)` if it is but the ring has nothing to run for it.
pub(crate) fn locate(command: &Command, address: u64, size: usize) -> Option<Option<Buffer>> {
    let end = command.offset.checked_add(command.size)?;
    let words = command.size / 4;
    let valid = (command.offset | command.size) % 4 == 0
        && (1..=LONGEST).contains(&words)
        && end as usize <= size
        && command.relocations == 0;
    let buffer = Buffer {
        address: address + u64::from(command.offset),
        words,
    };
    match command.kind {
        RUN | RESTORE if valid => Some(Some(buffer)),
        TARGET if valid => Some(None),
        _ => None,
    }
}
