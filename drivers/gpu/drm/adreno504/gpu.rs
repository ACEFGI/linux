// SPDX-License-Identifier: GPL-2.0

//! The GPU: its jobs, and when it is on.

use kernel::{
    device::{Bound, Device},
    dma::Coherent,
    dma_buf::{DriverFence, Fence},
    firmware::Firmware,
    fs::File,
    impl_has_hr_timer,
    io::{io_read, io_write},
    irq::{IrqReturn, ThreadWaker, ThreadedHandler, ThreadedIrqReturn},
    new_condvar, new_mutex,
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{Atomic, Relaxed},
        Arc, ArcBorrow, CondVar, Mutex,
    },
    time::{
        delay::fsleep,
        hrtimer::{
            ArcHrTimerHandle, HrTimer, HrTimerCallback, HrTimerCallbackContext, HrTimerPointer,
            HrTimerRestart, RelativeMode,
        },
        Delta, Instant, Monotonic,
    },
};

use crate::{
    buffer::Object,
    fences::{self, Context},
    hardware::{Machine, Registers},
    init::{self, Addresses, Registers as _},
    power,
    queue::Queue,
    regs::{interrupt, CP_RB_WPTR},
    ring::{self, submission_words, Ring},
    schedule::{self, Next, HANG_NS, IDLE_NS},
    space::{Space, READ, READ_WRITE},
};

/// How many jobs can be in the ring.
const JOBS: usize = 16;
/// How long the system waits for the GPU's jobs before it sleeps or ends.
const LAST_JOBS: Delta = Delta::from_secs(3);

const RING_BYTES: usize = ring::WORDS as usize * 4;

/// The microcode files start with a word that the engines do not run.
const MICROCODE_HEADER: usize = 4;

struct RingMemory(Coherent<'static, [u32; ring::WORDS as usize]>);

impl ring::Memory for RingMemory {
    fn write(&mut self, index: usize, word: u32) {
        io_write!(&self.0, [panic: index], word);
    }
}

/// A buffer that a job uses.
pub(crate) struct Use {
    pub(crate) object: ARef<Object>,
    pub(crate) write: bool,
}

/// Commands in the ring, with what must stay until the GPU has run them.
struct Job {
    fence: DriverFence<'static, fences::Jobs>,
    commands: KVec<ring::Buffer>,
    /// Counts the failed jobs of the queue that this is from.
    failures: Arc<Atomic<u32>>,
    uses: KVec<Use>,
}

/// Has the interrupt thread look at the GPU at some time, without an interrupt.
#[pin_data]
struct Alarm {
    #[pin]
    timer: HrTimer<Self>,
    thread: ThreadWaker,
}

impl_has_hr_timer! {
    impl HasHrTimer<Self> for Alarm {
        mode: RelativeMode<Monotonic>, field: self.timer
    }
}

impl HrTimerCallback for Alarm {
    type Pointer<'a> = Arc<Self>;

    fn run(this: ArcBorrow<'_, Self>, _: HrTimerCallbackContext<'_, Self>) -> HrTimerRestart {
        this.thread.wake();
        HrTimerRestart::NoRestart
    }
}

/// The microcode of the GPU's two engines, and where they and the ring are.
struct Code {
    addresses: Addresses,
    _me: Coherent<'static, [u8]>,
    _pfp: Coherent<'static, [u8]>,
}

struct State {
    machine: Machine,
    ring: Ring<RingMemory>,
    jobs: Queue<Job, JOBS>,
    code: Option<Code>,
    /// Whether the GPU has its power.
    on: bool,
    /// Whether the GPU, which is on, is set up to run the ring.
    ready: bool,
    /// Whether the GPU stays off from now on.
    ended: bool,
    /// When the GPU last finished a job, or got one when it had none.
    since: Instant<Monotonic>,
    alarm: Option<Arc<Alarm>>,
    /// The running alarm. There is one whenever the GPU is on. It takes no lock, so that dropping
    /// this, which waits for it, is allowed here.
    armed: Option<ArcHrTimerHandle<Alarm>>,
}

/// The GPU.
#[pin_data]
pub(crate) struct Gpu {
    dev: &'static Device<Bound>,
    registers: Arc<Registers>,
    space: Arc<Space>,
    /// The GPU writes the number of each job that it finishes here.
    finished: Coherent<'static, [u32; 1]>,
    finished_address: u64,
    ring_address: u64,
    #[pin]
    state: Mutex<State>,
    /// Notified when jobs leave the ring.
    #[pin]
    room: CondVar,
    /// Held while a job is submitted, so that the fences are in the order of the jobs.
    #[pin]
    submitting: Mutex<()>,
    #[pin]
    loading: Mutex<()>,
    #[pin]
    fences: Context,
    failures: Atomic<u32>,
    sleeps: Atomic<u32>,
}

impl State {
    /// Has the interrupt thread look at the GPU in so many nanoseconds, and not before unless there
    /// is an interrupt.
    fn arm(&mut self, nanoseconds: i64) {
        self.armed = None;
        self.armed = self
            .alarm
            .clone()
            .map(|alarm| alarm.start(Delta::from_nanos(nanoseconds)));
    }

    /// Has the GPU on and ready to run the ring.
    fn wake(&mut self, gpu: &Gpu) -> Result {
        if self.ended {
            return Err(ENODEV);
        }
        if !self.on {
            power::wake(&mut self.machine)?;
            self.on = true;
            self.ready = false;
            self.since = Instant::now();
        }
        if self.armed.is_none() {
            self.arm(IDLE_NS);
        }
        if !self.ready {
            self.start(gpu)
                .inspect_err(|e| dev_err!(gpu.dev, "the GPU does not start: {e:?}\n"))?;
        }
        Ok(())
    }

    /// Resets the GPU, and has it run the jobs that are in the queue.
    fn start(&mut self, gpu: &Gpu) -> Result {
        self.ready = false;
        let registers = &*gpu.registers;
        let ring = &mut self.ring;
        let code = self.code.as_ref().ok_or(ENODEV)?;

        init::reset(registers);
        init::configure(registers, &code.addresses);
        ring.reset();
        ring.start();
        registers.write(CP_RB_WPTR, ring.position());
        let started = registers.wait_idle(ring.position());
        self.jobs.restart(|seqno, job| {
            ring.submit(&job.commands, seqno, gpu.finished_address);
            ring.position()
        });
        started?;
        init::leave_secure_mode(registers);
        registers.write(CP_RB_WPTR, ring.position());
        self.ready = true;
        Ok(())
    }

    /// Has the GPU off. It must have finished its jobs.
    fn sleep(&mut self, gpu: &Gpu) -> Result {
        if self.on {
            power::sleep(&mut self.machine)?;
            self.on = false;
            self.armed = None;
            gpu.sleeps.add(1, Relaxed);
        }
        Ok(())
    }

    /// Does what is due, after `raised` interrupts. Returns the job that has to be given up, if any.
    fn act(&mut self, gpu: &Gpu, raised: u32) -> Option<Job> {
        if !self.on {
            return None;
        }
        gpu.registers.log_errors(raised);
        let busy = !self.jobs.is_empty();
        let stuck = raised & interrupt::HANG != 0 && !gpu.registers.is_stalled_on_fault();
        match schedule::next(busy, stuck, self.since.elapsed().as_nanos()) {
            Next::Look(nanoseconds) => self.arm(nanoseconds),
            Next::Sleep => {
                if self.sleep(gpu).is_err() {
                    pr_err_ratelimited!("adreno504: the GPU does not come to rest\n");
                    self.arm(IDLE_NS);
                }
            }
            Next::Recover => {
                gpu.registers.log(gpu.dev, "the GPU hangs");
                let failed = self.jobs.fail_oldest();
                self.since = Instant::now();
                if let Err(e) = self.start(gpu) {
                    dev_err!(gpu.dev, "the GPU does not start again: {e:?}\n");
                }
                self.arm(HANG_NS);
                return failed;
            }
        }
        None
    }
}

impl Gpu {
    /// Sets up all but the microcode, with the GPU off.
    pub(crate) fn new(
        dev: &'static Device<Bound>,
        machine: Machine,
        space: Arc<Space>,
    ) -> Result<impl PinInit<Self, Error> + 'static> {
        let ring = Coherent::<[u32; ring::WORDS as usize]>::zeroed(dev, GFP_KERNEL)?;
        let finished = Coherent::<[u32; 1]>::zeroed(dev, GFP_KERNEL)?;
        let ring_address = space.map_own(ring.dma_address(), RING_BYTES, READ)?;
        let finished_address = space.map_own(finished.dma_address(), 4, READ_WRITE)?;

        Ok(try_pin_init!(Self {
            dev,
            registers: machine.registers(),
            space,
            finished,
            finished_address,
            ring_address,
            state <- new_mutex!(State {
                machine,
                ring: Ring::new(RingMemory(ring)),
                jobs: Queue::new(0),
                code: None,
                on: false,
                ready: false,
                ended: false,
                since: Instant::now(),
                alarm: None,
                armed: None,
            }),
            room <- new_condvar!(),
            submitting <- new_mutex!(()),
            loading <- new_mutex!(()),
            fences <- Context::new(1, c"adreno504", c"ring", Ok::<_, Error>(fences::Jobs)),
            failures: Atomic::new(0),
            sleeps: Atomic::new(0),
        }? Error))
    }

    /// Tells the GPU how to wake its interrupt thread. No job may be submitted before this.
    pub(crate) fn set_thread(&self, thread: ThreadWaker) -> Result {
        let alarm = Arc::pin_init(
            pin_init!(Alarm {
                timer <- HrTimer::new(),
                thread,
            }),
            GFP_KERNEL,
        )?;
        self.state.lock().alarm = Some(alarm);
        Ok(())
    }

    pub(crate) fn dev(&self) -> &'static Device<Bound> {
        self.dev
    }

    pub(crate) fn space(&self) -> &Space {
        &self.space
    }

    pub(crate) fn fences(&self) -> &Context {
        &self.fences
    }

    /// How many jobs have failed. User space takes every new one for the loss of all contexts, so that
    /// accesses to memory that failed do not count.
    pub(crate) fn faults(&self) -> u32 {
        self.failures.load(Relaxed)
    }

    /// How often the GPU has been switched off.
    pub(crate) fn sleeps(&self) -> u32 {
        self.sleeps.load(Relaxed)
    }

    /// Loads the microcode, unless that is done.
    pub(crate) fn load(&self) -> Result {
        let _alone = self.loading.lock();
        if self.state.lock().code.is_some() {
            return Ok(());
        }
        let (_me, me) = self.load_microcode(c"qcom/a530_pm4.fw")?;
        let (_pfp, pfp) = self.load_microcode(c"qcom/a530_pfp.fw")?;
        let addresses = Addresses {
            ring: self.ring_address,
            me,
            pfp,
        };
        self.state.lock().code = Some(Code {
            addresses,
            _me,
            _pfp,
        });
        Ok(())
    }

    fn load_microcode(&self, name: &CStr) -> Result<(Coherent<'static, [u8]>, u64)> {
        let file = Firmware::request(name, self.dev)?;
        let code = file.data().get(MICROCODE_HEADER..).ok_or(EINVAL)?;
        let memory = Coherent::from_slice(self.dev, code, GFP_KERNEL)?;
        let address = self
            .space
            .map_own(memory.dma_address(), memory.size(), READ)?;
        Ok((memory, address))
    }

    /// The time that the GPU counts.
    pub(crate) fn timestamp(&self) -> Result<u64> {
        let mut state = self.state.lock();
        state.wake(self)?;
        Ok(self.registers.timestamp())
    }

    /// Returns the fence of the job with the number `seqno`, or `None` if the job is over.
    pub(crate) fn job(&self, seqno: u32) -> Result<Option<ARef<Fence>>> {
        let state = self.state.lock();
        if !state.jobs.issued(seqno) {
            return Err(EINVAL);
        }
        let job = state.jobs.find(seqno);
        Ok(job.map(|job| ARef::from(job.fence.as_fence())))
    }

    /// Has the GPU run `commands`, which may use only `uses`. Returns the number of the job, and a
    /// file that stands for its end if `export` is set.
    pub(crate) fn submit(
        &'static self,
        commands: KVec<ring::Buffer>,
        uses: KVec<Use>,
        failures: Arc<Atomic<u32>>,
        export: bool,
    ) -> Result<(u32, Option<ARef<File>>)> {
        let words = submission_words(commands.len());
        if words > ring::WORDS / 2 {
            return Err(EINVAL);
        }
        let fence = self.fences.new_fence_allocation(())?;

        let _alone = self.submitting.lock();
        self.wait_for_room(words)?;
        for used in &uses {
            fences::prepare(&used.object)?;
        }

        let fence = fence.new_fence();
        let file = match self.publish(fence.as_fence(), &uses, export) {
            Ok(file) => file,
            Err(e) => {
                fence.signal(Err(e));
                return Err(e);
            }
        };

        let mut state = self.state.lock();
        if let Err(e) = state.wake(self) {
            drop(state);
            fence.signal(Err(e));
            return Err(e);
        }
        if state.jobs.is_empty() {
            state.since = Instant::now();
            state.arm(HANG_NS);
        }
        let State { ring, jobs, .. } = &mut *state;
        ring.submit(&commands, jobs.next_seqno(), self.finished_address);
        let seqno = jobs.push(
            ring.position(),
            Job {
                fence,
                commands,
                failures,
                uses,
            },
        );
        self.registers.write(CP_RB_WPTR, ring.position());
        Ok((seqno, file))
    }

    fn wait_for_room(&self, words: u32) -> Result {
        let mut state = self.state.lock();
        while !state.jobs.has_room(state.ring.position(), words) {
            if self.room.wait_interruptible(&mut state) {
                return Err(fences::INTERRUPTED);
            }
        }
        Ok(())
    }

    /// Has the users of `uses` wait for `fence`.
    fn publish(&self, fence: &Fence, uses: &[Use], export: bool) -> Result<Option<ARef<File>>> {
        let file = export.then(|| fences::file(fence)).transpose()?;
        for used in uses {
            fences::attach(&used.object, fence, used.write)?;
        }
        Ok(file)
    }

    /// Switches the GPU off once it has finished its jobs, for good if `ended`.
    pub(crate) fn rest(&self, ended: bool) -> Result {
        let start = Instant::<Monotonic>::now();
        loop {
            let mut state = self.state.lock();
            state.ended |= ended;
            if state.jobs.is_empty() {
                return state.sleep(self);
            }
            drop(state);
            if start.elapsed() > LAST_JOBS {
                return Err(EBUSY);
            }
            fsleep(Delta::from_millis(1));
        }
    }
}

impl ThreadedHandler for Gpu {
    fn handle(&self) -> ThreadedIrqReturn {
        if self.registers.acknowledge() {
            ThreadedIrqReturn::WakeThread
        } else {
            ThreadedIrqReturn::None
        }
    }

    /// Ends the jobs that the GPU has finished, and does what else is due.
    fn handle_threaded(&self) -> IrqReturn {
        let raised = self.registers.take_raised();
        let mut finished = [const { None }; JOBS];

        let mut state = self.state.lock();
        let seqno = io_read!(&self.finished, [build: 0]);
        for place in &mut finished {
            *place = state.jobs.finish(seqno);
            if place.is_none() {
                break;
            }
            state.since = Instant::now();
        }
        let failed = state.act(self, raised);
        drop(state);

        // Freeing buffers takes a while, and may wait for others, who may wait for the fences.
        let uses = finished.map(|job| {
            job.map(|job| {
                job.fence.signal(Ok(()));
                job.uses
            })
        });
        let failed = failed.map(|job| {
            self.failures.add(1, Relaxed);
            job.failures.add(1, Relaxed);
            job.fence.signal(Err(EIO));
            job.uses
        });
        self.room.notify_all();
        drop((uses, failed));
        IrqReturn::Handled
    }
}
