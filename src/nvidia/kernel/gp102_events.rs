//! GP102 engine interrupts for the Pascal runtime on an MSI vector of the GPU's own.
//!
//! Adapted from dcr000's GP100 fix (`c32b2ccf`). Between `activate_legacy_runtime` and
//! `deactivate_runtime_checked` in `adapter_start.rs` (`serve_gp107_runtime`, GP102 only):
//! - allocates one MSI vector (`nv_rs_irq_prepare`);
//! - enables PMC non-stall bits for GR and CE0..3 (`0x164`) and, with `gp102_events` bit 1,
//!   GR's PMC stall bit (`0x160`);
//! - top half clears non-stall sources, masks GR's stall bit and foreign enabled stall bits,
//!   and re-arms MSI (`0x88704 = 0`);
//! - `stop` closes the vector; the slot itself is freed by `release_stopped`, which
//!   `deactivate_runtime_checked` calls under the node lock the deferred worker runs under;
//! - IRQ thread runs `rmapi_node::service_gpu_interrupts` under a tried RM API node lock,
//!   re-enables GR's stall bit once clear, and posts non-stall slots via
//!   `nv_rs_rmapi_engine_events`.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicU64, Ordering};

use crate::ga10x_gsp;
use crate::irq::{IrqCallbacks, HANDLED, MSI, NONE, WAKE_THREAD};
use nv_rs_core::gpu::gp102_nonstall::{self as ns, flags, mode, note, Bar0, Routing};

unsafe extern "C" {
    fn nv_rs_irq_prepare(
        pci: *mut c_void,
        allowed: u32,
        max_vectors: u32,
        ops: *const IrqCallbacks,
        ctx: *mut c_void,
        out: *mut *mut c_void,
    ) -> i32;
    fn nv_rs_irq_arm(irq: *mut c_void) -> i32;
    fn nv_rs_irq_close(irq: *mut c_void) -> i32;
    fn nv_rs_pci_read32_irq(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_write32_irq(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_pci_gpu_id(pci: *mut c_void) -> u32;
    fn nv_rs_rmapi_engine_events(gpu: u32, mask: u32) -> i32;
    fn nv_rs_rmapi_engine_events_later();
    fn nv_rs_rmapi_node_trylock() -> i32;
    fn nv_rs_rmapi_node_unlock();
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_gp102_events() -> u32;
}

const ENODEV: i32 = -19;
const LOCK_TRIES: u32 = 2000;
const MAX_GP102: usize = 8;

struct Io {
    pci: *mut c_void,
    /// An access was refused (the device is gone). Reads then return all ones.
    failed: bool,
}

impl Io {
    fn new(pci: *mut c_void) -> Self {
        Self { pci, failed: false }
    }
}

impl Bar0 for Io {
    fn rd(&mut self, offset: u32) -> u32 {
        if self.failed {
            return u32::MAX;
        }
        let mut v = u32::MAX;
        self.failed |= unsafe { nv_rs_pci_read32_irq(self.pci, u64::from(offset), &mut v) } != 0;
        v
    }
    fn wr(&mut self, offset: u32, value: u32) {
        if self.failed {
            return;
        }
        self.failed |= unsafe { nv_rs_pci_write32_irq(self.pci, u64::from(offset), value) } != 0;
    }
    fn failed(&self) -> bool {
        self.failed
    }
}

/// One GP102's interrupt state. The hard-IRQ handler, the IRQ thread, the deferred worker and
/// `start`/`stop` all hold shared references to a slot at the same time, so every field is an
/// atomic and nothing ever forms a `&mut Entry`.
struct Entry {
    pci: AtomicPtr<c_void>,
    irq: AtomicPtr<c_void>,
    gpu: AtomicU32,
    gr_bit: AtomicU32,
    ce_bit: [AtomicU32; ns::MAX_LCE],
    owned_nonstall: AtomicU32,
    owned_stall: AtomicU32,
    nonstall: AtomicU32,
    on: AtomicBool,
    lost: AtomicBool,
    /// Stopped with its interrupt closed; the slot is freed by `release_stopped`.
    closed: AtomicBool,
    pending: AtomicU32,
    stall_pending: AtomicBool,
    stall_deferred: AtomicBool,
    stall_parked: AtomicBool,
    stall_rearm_busy: AtomicBool,
    stall_requeues: AtomicU32,
    stall_recheck_ns: AtomicU64,
    stall_off: AtomicBool,
    stall_win_start: AtomicU64,
    stall_win_count: AtomicU32,
    tripped: AtomicBool,
    trip_logged: AtomicBool,
    first_logged: AtomicBool,
    win_start: AtomicU64,
    win_count: AtomicU32,
    stuck: AtomicU32,
    foreign: AtomicU32,
    flags: AtomicU32,
    seen: AtomicU32,
    registered: AtomicU32,
    irqs: AtomicU64,
    posts: AtomicU64,
    stall_serviced: AtomicU64,
}

struct Table([UnsafeCell<Entry>; MAX_GP102]);
unsafe impl Sync for Table {}

#[allow(clippy::declare_interior_mutable_const)]
const EMPTY: UnsafeCell<Entry> = UnsafeCell::new(Entry {
    pci: AtomicPtr::new(core::ptr::null_mut()),
    irq: AtomicPtr::new(core::ptr::null_mut()),
    gpu: AtomicU32::new(0),
    gr_bit: AtomicU32::new(Routing::NONE.gr_bit),
    ce_bit: [const { AtomicU32::new(u32::MAX) }; ns::MAX_LCE],
    owned_nonstall: AtomicU32::new(0),
    owned_stall: AtomicU32::new(0),
    nonstall: AtomicU32::new(0),
    on: AtomicBool::new(false),
    lost: AtomicBool::new(false),
    closed: AtomicBool::new(false),
    pending: AtomicU32::new(0),
    stall_pending: AtomicBool::new(false),
    stall_deferred: AtomicBool::new(false),
    stall_parked: AtomicBool::new(false),
    stall_rearm_busy: AtomicBool::new(false),
    stall_requeues: AtomicU32::new(0),
    stall_recheck_ns: AtomicU64::new(0),
    stall_off: AtomicBool::new(false),
    stall_win_start: AtomicU64::new(0),
    stall_win_count: AtomicU32::new(0),
    tripped: AtomicBool::new(false),
    trip_logged: AtomicBool::new(false),
    first_logged: AtomicBool::new(false),
    win_start: AtomicU64::new(0),
    win_count: AtomicU32::new(0),
    stuck: AtomicU32::new(0),
    foreign: AtomicU32::new(0),
    flags: AtomicU32::new(0),
    seen: AtomicU32::new(0),
    registered: AtomicU32::new(0),
    irqs: AtomicU64::new(0),
    posts: AtomicU64::new(0),
    stall_serviced: AtomicU64::new(0),
});
static GP102: Table = Table([EMPTY; MAX_GP102]);

fn sat(v: u64) -> u32 {
    u32::try_from(v).unwrap_or(u32::MAX)
}

struct RearmGuard<'a>(&'a AtomicBool);

impl Drop for RearmGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

impl Entry {
    fn pci(&self) -> *mut c_void {
        self.pci.load(Ordering::Acquire)
    }

    fn owned_nonstall(&self) -> u32 {
        self.owned_nonstall.load(Ordering::Acquire)
    }

    fn owned_stall(&self) -> u32 {
        self.owned_stall.load(Ordering::Acquire)
    }

    fn routing(&self) -> Routing {
        let mut routing = Routing::NONE;
        routing.gr_bit = self.gr_bit.load(Ordering::Acquire);
        for (bit, slot) in routing.ce_bit.iter_mut().zip(self.ce_bit.iter()) {
            *bit = slot.load(Ordering::Acquire);
        }
        routing
    }

    fn set_routing(&self, routing: &Routing) {
        self.gr_bit.store(routing.gr_bit, Ordering::Release);
        for (slot, bit) in self.ce_bit.iter().zip(routing.ce_bit.iter()) {
            slot.store(*bit, Ordering::Release);
        }
    }

    fn clear_owned(&self, io: &mut Io) {
        ns::clear_owned(io, self.owned_nonstall(), self.owned_stall());
    }

    fn service_stall(&self) {
        let gpu = self.gpu.load(Ordering::Acquire);
        for _ in 0..ns::MAX_STALL_RETRIES {
            if self.stall_off.load(Ordering::Acquire) || !self.on.load(Ordering::Acquire) {
                return;
            }
            let (start, count, trip) = ns::stall_tick(
                self.stall_win_start.load(Ordering::Relaxed),
                self.stall_win_count.load(Ordering::Relaxed),
                ga10x_gsp::now_ns(),
            );
            self.stall_win_start.store(start, Ordering::Relaxed);
            self.stall_win_count.store(count, Ordering::Relaxed);
            if trip {
                self.stall_off.store(true, Ordering::Release);
                self.stall_parked.store(true, Ordering::Release);
                self.flags.fetch_or(flags::STALL_STORM, Ordering::Relaxed);
                Io::new(self.pci()).wr(ns::PMC_INTR_EN_CLEAR_STALL, self.owned_stall());
                ga10x_gsp::error(
                    self.pci(),
                    b"gp102 events: GR stall service rate limit, off (GPU, limit, window ns, 0)\0",
                    u64::from(gpu),
                    u64::from(ns::STALL_LIMIT),
                    ns::STORM_WINDOW_NS,
                    0,
                );
                return;
            }
            let mut tries = 0u32;
            loop {
                if !self.on.load(Ordering::Acquire) {
                    return;
                }
                if unsafe { nv_rs_rmapi_node_trylock() } != 0 {
                    unsafe {
                        crate::rmapi_node::service_gpu_interrupts(gpu);
                        nv_rs_rmapi_node_unlock();
                    }
                    self.stall_serviced.fetch_add(1, Ordering::Relaxed);
                    break;
                }
                tries += 1;
                if tries > LOCK_TRIES {
                    self.flags.fetch_or(flags::STALL_LOCK_BUSY, Ordering::Relaxed);
                    self.stall_parked.store(true, Ordering::Release);
                    self.stall_deferred.store(true, Ordering::Release);
                    unsafe { nv_rs_rmapi_engine_events_later() };
                    return;
                }
                ga10x_gsp::sleep_us(75);
            }
            self.stall_parked.store(true, Ordering::Release);
            if self.rearm_stall() {
                return;
            }
        }
        self.settle_stall();
    }

    /// After a service pass: re-enable the GR stall bit, or, while it is still pending, queue
    /// another deferred pass (`retry`). Once deferred retries are exhausted the bit stays parked
    /// until either another interrupt wakes `gp102_thread` or `recheck_parked_stall` observes it
    /// clear from the runtime wake loop.
    fn settle_stall(&self) {
        if self.rearm_stall() {
            return;
        }
        match ns::stall_requeue(self.stall_requeues.load(Ordering::Acquire)) {
            Some(count) => {
                self.stall_requeues.store(count, Ordering::Release);
                self.stall_deferred.store(true, Ordering::Release);
                unsafe { nv_rs_rmapi_engine_events_later() };
            }
            None => {
                self.flags.fetch_or(flags::STALL_PARKED, Ordering::Relaxed);
            }
        }
    }

    fn try_lock_rearm(&self) -> Option<RearmGuard<'_>> {
        if self.stall_rearm_busy.swap(true, Ordering::Acquire) {
            None
        } else {
            Some(RearmGuard(&self.stall_rearm_busy))
        }
    }

    fn rearm_state(&self) -> ns::RearmState {
        ns::RearmState {
            on: self.on.load(Ordering::Acquire),
            tripped: self.tripped.load(Ordering::Acquire),
            lost: self.lost.load(Ordering::Acquire),
        }
    }

    fn set_stall_parked(&self, parked: bool) {
        self.stall_parked.store(parked, Ordering::Release);
        if !parked {
            self.stall_requeues.store(0, Ordering::Release);
        }
    }

    /// Re-enables a parked GR stall bit only once its PMC stall bit is clear.
    /// Returns `true` when the bit is not left pending-parked.
    fn rearm_stall(&self) -> bool {
        if !self.stall_parked.load(Ordering::Acquire) || self.stall_off.load(Ordering::Acquire) {
            return true;
        }
        let Some(_guard) = self.try_lock_rearm() else {
            return !self.stall_parked.load(Ordering::Acquire);
        };
        if !self.stall_parked.load(Ordering::Acquire) || self.stall_off.load(Ordering::Acquire) {
            return true;
        }
        let mut io = Io::new(self.pci());
        ns::rearm_stall(
            &mut io,
            self.owned_nonstall(),
            self.owned_stall(),
            || self.rearm_state(),
            || self.set_stall_parked(false),
        )
    }

    fn recheck_parked_stall(&self) {
        if !self.stall_parked.load(Ordering::Acquire) {
            return;
        }
        let Some(_guard) = self.try_lock_rearm() else {
            return;
        };
        let prev = match self.stall_recheck_ns.load(Ordering::Relaxed) {
            0 => None,
            ts => Some(ts),
        };
        let mut last = prev;
        let mut io = Io::new(self.pci());
        let _ = ns::recheck_parked_stall(
            &mut io,
            self.owned_nonstall(),
            self.owned_stall(),
            &mut last,
            ga10x_gsp::now_ns(),
            || ns::ParkedStallState {
                rearm: self.rearm_state(),
                parked: self.stall_parked.load(Ordering::Acquire),
                deferred: self.stall_deferred.load(Ordering::Acquire),
                pending: self.stall_pending.load(Ordering::Acquire),
                stall_off: self.stall_off.load(Ordering::Acquire),
            },
            |parked| self.set_stall_parked(parked),
        );
        if last != prev {
            if let Some(ts) = last {
                self.stall_recheck_ns.store(ts.max(1), Ordering::Relaxed);
            }
        }
    }

    fn post(&self) {
        let gpu = self.gpu.load(Ordering::Acquire);
        let mut tries = 0u32;
        loop {
            let p = self.pending.swap(0, Ordering::AcqRel);
            if p == 0 {
                return;
            }
            let n = unsafe { nv_rs_rmapi_engine_events(gpu, p) };
            if n >= 0 {
                self.posts.fetch_add(1, Ordering::Relaxed);
                self.registered.fetch_max(n as u32, Ordering::Relaxed);
                if !self.first_logged.swap(true, Ordering::AcqRel) {
                    ga10x_gsp::note(
                        self.pci(),
                        b"gp102 events: first post (GPU, slots, registered, interrupts)\0",
                        u64::from(gpu),
                        u64::from(p),
                        n as u64,
                        self.irqs.load(Ordering::Relaxed),
                    );
                }
                continue;
            }
            self.pending.fetch_or(p, Ordering::AcqRel);
            tries += 1;
            if !self.on.load(Ordering::Acquire) {
                return;
            }
            if tries > LOCK_TRIES {
                self.flags.fetch_or(flags::POST_DEFERRED, Ordering::Relaxed);
                unsafe { nv_rs_rmapi_engine_events_later() };
                return;
            }
            ga10x_gsp::sleep_us(75);
        }
    }
}

unsafe extern "C" fn gp102_mask(ctx: *mut c_void) -> i32 {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        e.on.store(false, Ordering::SeqCst);
        if !e.lost.load(Ordering::Acquire) {
            e.clear_owned(&mut Io::new(e.pci()));
        }
        0
    }
}

unsafe extern "C" fn gp102_unmask(ctx: *mut c_void) -> i32 {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        let m = e.nonstall.load(Ordering::Acquire);
        if e.tripped.load(Ordering::Acquire) || m | e.owned_stall() == 0 {
            return ENODEV;
        }
        e.on.store(true, Ordering::Release);
        let mut io = Io::new(e.pci());
        io.wr(ns::MSI_REARM, 0);
        if m != 0 {
            io.wr(ns::PMC_INTR_EN_SET_NONSTALL, m);
        }
        let stall = e.owned_stall();
        if stall != 0
            && !e.stall_parked.load(Ordering::Acquire)
            && !e.stall_off.load(Ordering::Acquire)
        {
            io.wr(ns::PMC_INTR_EN_SET_STALL, stall);
        }
        if io.failed {
            // Nothing was enabled on a device that went away; `nv_rs_irq_arm` masks and disarms.
            return ENODEV;
        }
        0
    }
}

unsafe extern "C" fn gp102_top(ctx: *mut c_void, _vector: u32) -> u32 {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        let pci = e.pci();
        if pci.is_null() {
            return NONE;
        }
        let mut io = Io::new(pci);
        e.irqs.fetch_add(1, Ordering::Relaxed);
        let (start, count, trip) = ns::storm_tick(
            e.win_start.load(Ordering::Relaxed),
            e.win_count.load(Ordering::Relaxed),
            ga10x_gsp::now_ns(),
        );
        e.win_start.store(start, Ordering::Relaxed);
        e.win_count.store(count, Ordering::Relaxed);
        if trip && !e.tripped.swap(true, Ordering::SeqCst) {
            e.clear_owned(&mut io);
            e.nonstall.store(0, Ordering::Release);
            e.flags.fetch_or(flags::TRIPPED, Ordering::Relaxed);
        }
        let (nonstall, stall) = if e.tripped.load(Ordering::Acquire) {
            (0, 0)
        } else if e.stall_off.load(Ordering::Acquire) {
            (e.nonstall.load(Ordering::Acquire), 0)
        } else {
            (e.nonstall.load(Ordering::Acquire), e.owned_stall())
        };
        let log_trip = e.tripped.load(Ordering::Acquire) && !e.trip_logged.load(Ordering::Acquire);
        let (t, action) = ns::top_irq(&mut io, &e.routing(), nonstall, stall, log_trip);
        if t.stuck != 0 {
            e.nonstall.fetch_and(!t.stuck, Ordering::AcqRel);
            e.stuck.fetch_or(t.stuck, Ordering::Relaxed);
        }
        if t.foreign != 0 {
            e.foreign.fetch_or(t.foreign, Ordering::Relaxed);
        }
        if t.slots != 0 {
            e.pending.fetch_or(t.slots, Ordering::AcqRel);
            e.seen.fetch_or(t.slots, Ordering::Relaxed);
        }
        if t.stall {
            e.stall_pending.store(true, Ordering::Release);
        }
        match action {
            ns::IrqResult::WakeThread => WAKE_THREAD,
            ns::IrqResult::Handled => HANDLED,
            ns::IrqResult::None => NONE,
        }
    }
}

unsafe extern "C" fn gp102_thread(ctx: *mut c_void, _vector: u32) {
    unsafe {
        let e = &*ctx.cast::<Entry>();
        if e.tripped.load(Ordering::Acquire) {
            if !e.trip_logged.swap(true, Ordering::AcqRel) {
                ga10x_gsp::error(
                    e.pci(),
                    b"gp102 events: storm guard tripped, all off (GPU, interrupts, limit, window ns)\0",
                    u64::from(e.gpu.load(Ordering::Relaxed)),
                    e.irqs.load(Ordering::Relaxed),
                    u64::from(ns::STORM_LIMIT),
                    ns::STORM_WINDOW_NS,
                );
            }
            return;
        }
        if e.stall_pending.swap(false, Ordering::AcqRel) {
            e.service_stall();
        }
        if e.on.load(Ordering::Acquire) {
            e.post();
        }
        if !e.rearm_stall() {
            e.flags.fetch_or(flags::STALL_PARKED, Ordering::Relaxed);
        }
    }
}

static GP102_OPS: IrqCallbacks = IrqCallbacks {
    mask: gp102_mask,
    unmask: gp102_unmask,
    top: gp102_top,
    thread: gp102_thread,
};

fn find(pci: *mut c_void) -> Option<&'static Entry> {
    GP102
        .0
        .iter()
        .map(|cell| unsafe { &*cell.get() })
        .find(|e| e.pci.load(Ordering::Acquire) == pci)
}

fn claim(pci: *mut c_void) -> Option<&'static Entry> {
    for cell in GP102.0.iter() {
        let e = unsafe { &*cell.get() };
        if e.pci
            .compare_exchange(
                core::ptr::null_mut(),
                pci,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
        {
            return Some(e);
        }
    }
    None
}

fn reset(e: &Entry) {
    e.irq.store(core::ptr::null_mut(), Ordering::Relaxed);
    e.gpu.store(0, Ordering::Relaxed);
    e.set_routing(&Routing::NONE);
    e.owned_nonstall.store(0, Ordering::Relaxed);
    e.owned_stall.store(0, Ordering::Relaxed);
    e.nonstall.store(0, Ordering::Relaxed);
    e.on.store(false, Ordering::Relaxed);
    e.lost.store(false, Ordering::Relaxed);
    e.closed.store(false, Ordering::Relaxed);
    e.pending.store(0, Ordering::Relaxed);
    e.stall_pending.store(false, Ordering::Relaxed);
    e.stall_deferred.store(false, Ordering::Relaxed);
    e.stall_parked.store(false, Ordering::Relaxed);
    e.stall_rearm_busy.store(false, Ordering::Relaxed);
    e.stall_requeues.store(0, Ordering::Relaxed);
    e.stall_recheck_ns.store(0, Ordering::Relaxed);
    e.stall_off.store(false, Ordering::Relaxed);
    e.stall_win_start.store(0, Ordering::Relaxed);
    e.stall_win_count.store(0, Ordering::Relaxed);
    e.tripped.store(false, Ordering::Relaxed);
    e.trip_logged.store(false, Ordering::Relaxed);
    e.first_logged.store(false, Ordering::Relaxed);
    e.win_start.store(0, Ordering::Relaxed);
    e.win_count.store(0, Ordering::Relaxed);
    e.stuck.store(0, Ordering::Relaxed);
    e.foreign.store(0, Ordering::Relaxed);
    e.flags.store(0, Ordering::Relaxed);
    e.seen.store(0, Ordering::Relaxed);
    e.registered.store(0, Ordering::Relaxed);
    e.irqs.store(0, Ordering::Relaxed);
    e.posts.store(0, Ordering::Relaxed);
    e.stall_serviced.store(0, Ordering::Relaxed);
}

fn release(e: &Entry) {
    reset(e);
    e.pci.store(core::ptr::null_mut(), Ordering::Release);
}

fn errno_note(rc: i32) -> u32 {
    0x8000_0000 | rc.unsigned_abs()
}

#[inline(never)]
pub(crate) fn start(pci: *mut c_void) {
    if pci.is_null() {
        return;
    }
    let want = unsafe { nv_rs_gp102_events() };
    if want & (mode::NONSTALL | mode::GR_STALL) == 0 {
        unsafe { nv_rs_bringup_note(pci, note::START, 1) };
        return;
    }
    let gpu = unsafe { nv_rs_pci_gpu_id(pci) };
    if gpu == u32::MAX {
        unsafe { nv_rs_bringup_note(pci, note::START, errno_note(ENODEV)) };
        return;
    }
    if find(pci).is_some() {
        return;
    }
    let Some(e) = claim(pci) else {
        unsafe { nv_rs_bringup_note(pci, note::START, 3) };
        return;
    };
    reset(e);
    e.gpu.store(gpu, Ordering::Release);
    let mut io = Io::new(pci);
    let routing =
        Routing::from_ptop(|i| io.rd(ns::PTOP_DEVICE_INFO + 4 * i), ns::GP102_CE_PRESENT);
    e.set_routing(&routing);
    let owned_nonstall = if want & mode::NONSTALL != 0 {
        routing.nonstall_mask()
    } else {
        0
    };
    let owned_stall = if want & mode::GR_STALL != 0 {
        routing.gr_stall_mask()
    } else {
        0
    };
    e.owned_nonstall.store(owned_nonstall, Ordering::Release);
    e.owned_stall.store(owned_stall, Ordering::Release);
    e.nonstall.store(owned_nonstall, Ordering::Release);
    let ce = [0u32, 1, 2, 3].map(|i| io.rd(ns::CE_INTR_ENABLE + ns::CE_STRIDE * i));
    let en0 = io.rd(ns::PMC_INTR_EN_STALL);
    unsafe {
        nv_rs_bringup_note(pci, note::NONSTALL_MASK, owned_nonstall);
        nv_rs_bringup_note(pci, note::STALL_MASK, owned_stall);
        nv_rs_bringup_note(pci, note::EN_STALL_BEFORE, en0);
        nv_rs_bringup_note(pci, note::EN_NONSTALL_BEFORE, io.rd(ns::PMC_INTR_EN_NONSTALL));
        nv_rs_bringup_note(
            pci,
            note::SOURCE_ENABLES,
            ns::pack_source_enables(io.rd(ns::GR_NONSTALL_ENABLE), ce),
        );
    }
    if owned_nonstall | owned_stall == 0 {
        unsafe { nv_rs_bringup_note(pci, note::START, 2) };
        release(e);
        return;
    }
    let mut irq = core::ptr::null_mut();
    let ctx = core::ptr::from_ref(e).cast_mut().cast::<c_void>();
    let rc = unsafe { nv_rs_irq_prepare(pci, MSI, 1, &GP102_OPS, ctx, &mut irq) };
    if rc != 0 || irq.is_null() {
        let rc = if rc != 0 { rc } else { ENODEV };
        unsafe { nv_rs_bringup_note(pci, note::START, errno_note(rc)) };
        release(e);
        return;
    }
    e.irq.store(irq, Ordering::Release);
    let rc = unsafe { nv_rs_irq_arm(irq) };
    if rc != 0 {
        e.irq.store(core::ptr::null_mut(), Ordering::Release);
        let closed = unsafe { nv_rs_irq_close(irq) };
        e.clear_owned(&mut io);
        unsafe { nv_rs_bringup_note(pci, note::START, errno_note(rc)) };
        // The vector was live for a moment, so the deferred worker may be looking at the slot.
        e.closed.store(closed == 0, Ordering::Release);
        return;
    }
    unsafe { nv_rs_bringup_note(pci, note::START, 0) };
    ga10x_gsp::note(
        pci,
        b"gp102 events: on (GPU, non-stall mask, GR stall mask, PMC_INTR_EN(0) before)\0",
        u64::from(gpu),
        u64::from(owned_nonstall),
        u64::from(owned_stall),
        u64::from(en0),
    );
}

/// `abandoned` is set when the runtime stop gave the device up (frozen BAR0 after a PCIe error,
/// or lost): the interrupt is still closed and the slot released, but BAR0 is left alone.
#[inline(never)]
pub(crate) fn stop(pci: *mut c_void, abandoned: bool) {
    if pci.is_null() {
        return;
    }
    let Some(e) = find(pci) else {
        return;
    };
    if e.closed.load(Ordering::Acquire) {
        // Already closed when arming failed in `start`.
        return;
    }
    e.lost.store(abandoned, Ordering::Release);
    e.on.store(false, Ordering::SeqCst);
    let irq = e.irq.swap(core::ptr::null_mut(), Ordering::AcqRel);
    let closed = if irq.is_null() {
        0
    } else {
        unsafe { nv_rs_irq_close(irq) }
    };
    let mut io = Io::new(pci);
    if !abandoned {
        e.clear_owned(&mut io);
    }
    let mut fl = e.flags.load(Ordering::Relaxed);
    if e.stall_parked.load(Ordering::Relaxed) {
        fl |= flags::STALL_PARKED;
    }
    unsafe {
        nv_rs_bringup_note(pci, note::IRQS, sat(e.irqs.load(Ordering::Relaxed)));
        nv_rs_bringup_note(pci, note::POSTS, sat(e.posts.load(Ordering::Relaxed)));
        nv_rs_bringup_note(
            pci,
            note::SEEN,
            ns::pack_seen(e.seen.load(Ordering::Relaxed), e.registered.load(Ordering::Relaxed)),
        );
        nv_rs_bringup_note(
            pci,
            note::STALL_SERVICED,
            sat(e.stall_serviced.load(Ordering::Relaxed)),
        );
        nv_rs_bringup_note(pci, note::FLAGS, fl);
        nv_rs_bringup_note(pci, note::STUCK, e.stuck.load(Ordering::Relaxed));
        nv_rs_bringup_note(pci, note::FOREIGN, e.foreign.load(Ordering::Relaxed));
        if !abandoned {
            nv_rs_bringup_note(pci, note::EN_NONSTALL_AFTER, io.rd(ns::PMC_INTR_EN_NONSTALL));
            nv_rs_bringup_note(pci, note::EN_STALL_AFTER, io.rd(ns::PMC_INTR_EN_STALL));
        }
    }
    ga10x_gsp::note(
        pci,
        b"gp102 events: off (close rc, interrupts, posts, GR stall services)\0",
        closed as u64,
        e.irqs.load(Ordering::Relaxed),
        e.posts.load(Ordering::Relaxed),
        e.stall_serviced.load(Ordering::Relaxed),
    );
    e.closed.store(closed == 0, Ordering::Release);
}

/// Frees the slot of a GP102 whose events were stopped. The caller holds `nv_rs_rmapi_lock`,
/// the lock `retry` runs under, so the deferred worker is never reading a slot while it is
/// reset or after another GPU has claimed it. A slot whose interrupt could not be closed stays
/// claimed: its handler may still run.
pub(crate) fn release_stopped(pci: *mut c_void) {
    if let Some(e) = stopped(pci) {
        release(e);
    }
}

fn stopped(pci: *mut c_void) -> Option<&'static Entry> {
    find(pci).filter(|e| e.closed.load(Ordering::Acquire))
}

/// Whether `release_stopped` has a slot to free for this GPU.
pub(crate) fn awaits_release(pci: *mut c_void) -> bool {
    stopped(pci).is_some()
}

/// Rate-limited recheck of a parked GR stall source, called from the runtime kthread wake loop
/// (`park_legacy_runtime`). In stall-only mode no unrelated interrupt wakes `gp102_thread`, so a
/// source parked after exhausted deferred retries would otherwise stay masked after clearing.
pub(crate) fn recheck_parked_stall(pci: *mut c_void) {
    if pci.is_null() {
        return;
    }
    if let Some(e) = find(pci) {
        e.recheck_parked_stall();
    }
}

/// Deferred retry called under `nv_rs_rmapi_lock` from `ga10x_events::retry`.
pub(crate) fn retry(post_now: &mut dyn FnMut(u32, u32)) {
    for cell in GP102.0.iter() {
        let e = unsafe { &*cell.get() };
        if e.pci().is_null() || !e.on.load(Ordering::Acquire) {
            continue;
        }
        let gpu = e.gpu.load(Ordering::Acquire);
        if e.stall_deferred.swap(false, Ordering::AcqRel)
            && !e.tripped.load(Ordering::Acquire)
            && !e.stall_off.load(Ordering::Acquire)
        {
            unsafe { crate::rmapi_node::service_gpu_interrupts(gpu) };
            e.stall_serviced.fetch_add(1, Ordering::Relaxed);
            e.settle_stall();
        }
        let p = e.pending.swap(0, Ordering::AcqRel);
        if p != 0 {
            post_now(gpu, p);
            e.posts.fetch_add(1, Ordering::Relaxed);
        }
    }
}
