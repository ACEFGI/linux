// SPDX-License-Identifier: GPL-2.0

//! The jobs that are in the command ring.
//!
//! The GPU runs them in order, and reports the last one that it finished by its sequence number.

use super::ring;

/// A job, with where its commands end in the ring.
struct Entry<J> {
    end: u32,
    job: J,
}

/// Up to `N` jobs in the ring, oldest first.
///
/// The sequence number of the newest is `last`, and those before it have the numbers before it.
pub(crate) struct Queue<J, const N: usize> {
    entries: [Option<Entry<J>>; N],
    first: usize,
    count: usize,
    last: u32,
    /// Where the commands of the newest finished job end: the GPU needs nothing before this.
    done: u32,
}

impl<J, const N: usize> Queue<J, N> {
    /// An empty queue, whose first job follows `last`.
    pub(crate) fn new(last: u32) -> Self {
        Self {
            entries: [const { None }; N],
            first: 0,
            count: 0,
            last,
            done: 0,
        }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Whether a job of `words` can be written to the ring from `position` on, even if the ring has
    /// to start again before that.
    pub(crate) fn has_room(&self, position: u32, words: u32) -> bool {
        let used = (position + ring::WORDS - self.done) % ring::WORDS;
        self.count < N && used + words + ring::START_WORDS < ring::WORDS
    }

    /// The sequence number that the next job gets.
    pub(crate) fn next_seqno(&self) -> u32 {
        self.last.wrapping_add(1)
    }

    /// Adds a job whose commands end at `end`, and returns its sequence number. There must be room.
    pub(crate) fn push(&mut self, end: u32, job: J) -> u32 {
        self.entries[(self.first + self.count) % N] = Some(Entry { end, job });
        self.count += 1;
        self.last = self.next_seqno();
        self.last
    }

    /// The sequence number of the oldest job.
    fn oldest(&self) -> u32 {
        self.last.wrapping_sub(self.count as u32).wrapping_add(1)
    }

    /// Whether a job has been given the number `seqno`, unless that is very long ago.
    pub(crate) fn issued(&self, seqno: u32) -> bool {
        self.last.wrapping_sub(seqno) <= u32::MAX / 2
    }

    /// The job with the number `seqno`, if it is in the ring.
    pub(crate) fn find(&self, seqno: u32) -> Option<&J> {
        let place = seqno.wrapping_sub(self.oldest()) as usize;
        if place >= self.count {
            return None;
        }
        let entry = &self.entries[(self.first + place) % N];
        entry.as_ref().map(|entry| &entry.job)
    }

    /// Takes the oldest job if the GPU, which reports `seen`, has finished it. A number that no job
    /// in the ring has finishes nothing.
    pub(crate) fn finish(&mut self, seen: u32) -> Option<J> {
        if seen.wrapping_sub(self.oldest()) >= self.count as u32 {
            return None;
        }
        self.fail_oldest()
    }

    /// Takes the oldest job, finished or not.
    pub(crate) fn fail_oldest(&mut self) -> Option<J> {
        let entry = self.entries[self.first].take()?;
        self.first = (self.first + 1) % N;
        self.count -= 1;
        self.done = entry.end;
        Some(entry.job)
    }

    /// Has `write` write every job, by its sequence number, to a ring that starts again at its
    /// first word. It returns where the job ends.
    pub(crate) fn restart(&mut self, mut write: impl FnMut(u32, &J) -> u32) {
        self.done = 0;
        let mut seqno = self.oldest();
        for i in 0..self.count {
            if let Some(entry) = &mut self.entries[(self.first + i) % N] {
                entry.end = write(seqno, &entry.job);
            }
            seqno = seqno.wrapping_add(1);
        }
    }
}
