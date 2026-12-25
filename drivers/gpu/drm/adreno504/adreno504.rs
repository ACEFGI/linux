// SPDX-License-Identifier: GPL-2.0

//! Driver for the Adreno 504 GPU, with the translation unit through which it reaches memory.
//!
//! It is for the Mesa driver `freedreno`, which knows it by the interface of the driver `msm`. The
//! GPU has one ring, one speed and one address space, and is switched off whenever it has had
//! nothing to do for a while.

mod buffer;
mod client;
mod commands;
mod driver;
mod fences;
mod gpu;
mod hardware;
mod init;
mod power;
mod queue;
mod regs;
mod ring;
mod schedule;
mod smmu;
mod space;
mod submit;

kernel::module_platform_driver! {
    type: driver::Driver,
    name: "adreno504",
    authors: ["Zac"],
    description: "Adreno 504 GPU",
    license: "GPL v2",
}
