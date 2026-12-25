// SPDX-License-Identifier: GPL-2.0

//! The command ring, and the packets that the command processor reads from it.

use super::regs::CP_SCRATCH_2;

/// The words that the ring holds.
pub(crate) const WORDS: u32 = 8192;

/// The words that [`Ring::start`] writes.
pub(crate) const START_WORDS: u32 = 9;

const INDIRECT_BUFFER: u32 = 0x3f;
const EVENT_WRITE: u32 = 0x46;
const ME_INIT: u32 = 0x48;
/// The event that writes a value to memory once all caches are flushed.
const CACHE_FLUSH_TS: u32 = 4;
/// Makes an event raise an interrupt too.
const EVENT_INTERRUPT: u32 = 1 << 31;

/// 1 if `value` has an even number of bits set, so that the two together have an odd one.
const fn odd_parity(value: u32) -> u32 {
    (value.count_ones() + 1) & 1
}

/// The header of a packet that writes `count` registers from `reg` on.
pub(crate) const fn type4(reg: u32, count: u32) -> u32 {
    4 << 28 | odd_parity(reg) << 27 | (reg & 0x3ffff) << 8 | odd_parity(count) << 7 | count
}

/// The header of the packet of command `opcode` with `count` words of arguments.
pub(crate) const fn type7(opcode: u32, count: u32) -> u32 {
    7 << 28 | odd_parity(opcode) << 23 | (opcode & 0x7f) << 16 | odd_parity(count) << 15 | count
}

/// The memory of the ring.
pub(crate) trait Memory {
    /// Writes the word at `index`, which is less than [`WORDS`].
    fn write(&mut self, index: usize, word: u32);
}

/// Commands that the GPU runs, by where they are in its address space.
#[derive(Clone, Copy)]
pub(crate) struct Buffer {
    pub(crate) address: u64,
    pub(crate) words: u32,
}

/// The words that [`Ring::submit`] writes for so many buffers.
pub(crate) const fn submission_words(buffers: usize) -> u32 {
    buffers as u32 * 4 + 7
}

/// The writing end of the ring. What it writes over is for the caller to know.
pub(crate) struct Ring<M> {
    memory: M,
    next: u32,
}

impl<M: Memory> Ring<M> {
    pub(crate) const fn new(memory: M) -> Self {
        Self { memory, next: 0 }
    }

    /// Where the next word goes, which is what the GPU is told to read up to.
    pub(crate) fn position(&self) -> u32 {
        self.next
    }

    /// Starts again at the first word, as the GPU does after a reset.
    pub(crate) fn reset(&mut self) {
        self.next = 0;
    }

    fn words(&mut self, words: &[u32]) {
        for &word in words {
            self.memory.write(self.next as usize, word);
            self.next = (self.next + 1) % WORDS;
        }
    }

    /// Writes the first packet after a reset, which sets the command processor up.
    pub(crate) fn start(&mut self) {
        /// Uses several hardware contexts, reports errors, and waits for idle after each draw that
        /// needs it on this GPU.
        const SETUP: [u32; 8] = [0x2f, 3, 0x2000_0000, 0, 0, 0xb, 0, 0];
        self.words(&[type7(ME_INIT, 8)]);
        self.words(&SETUP);
    }

    /// Writes a job: its `buffers` in order, and then `seqno` to `fence` with an interrupt.
    pub(crate) fn submit(&mut self, buffers: &[Buffer], seqno: u32, fence: u64) {
        for buffer in buffers {
            let [low, high] = split(buffer.address);
            self.words(&[type7(INDIRECT_BUFFER, 3), low, high, buffer.words]);
        }
        self.words(&[type4(CP_SCRATCH_2, 1), seqno]);
        let [low, high] = split(fence);
        let event = CACHE_FLUSH_TS | EVENT_INTERRUPT;
        self.words(&[type7(EVENT_WRITE, 4), event, low, high, seqno]);
    }
}

/// The low and the high word of an address.
pub(crate) const fn split(address: u64) -> [u32; 2] {
    [address as u32, (address >> 32) as u32]
}
