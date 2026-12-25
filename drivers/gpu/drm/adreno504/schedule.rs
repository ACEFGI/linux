// SPDX-License-Identifier: GPL-2.0

//! When to switch the GPU off, and when to give up on what it does.

/// How long the GPU has nothing to do before it is switched off.
pub(crate) const IDLE_NS: i64 = 2_000_000;
/// How long the GPU may take for a job. User space that loses patience with a frame has to find the
/// GPU recovered when it starts again, as every context that is open then is lost.
pub(crate) const HANG_NS: i64 = 500_000_000;

/// What to do with a GPU that is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Next {
    /// Nothing, until so many nanoseconds have passed.
    Look(i64),
    Sleep,
    Recover,
}

/// Decides for a GPU that has been `quiet` for so many nanoseconds: since it last finished a job,
/// or got one when it had none. `stuck` is whether the GPU itself reports that it hangs.
pub(crate) fn next(busy: bool, stuck: bool, quiet: i64) -> Next {
    let quiet = quiet.max(0);
    let (limit, end) = if busy {
        (HANG_NS, Next::Recover)
    } else {
        (IDLE_NS, Next::Sleep)
    };
    if busy && stuck || quiet >= limit {
        end
    } else {
        Next::Look(limit - quiet)
    }
}
