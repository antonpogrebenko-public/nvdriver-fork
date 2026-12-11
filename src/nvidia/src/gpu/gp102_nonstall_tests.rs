extern crate std;

use super::*;
use std::collections::HashMap;
use std::vec::Vec;

const CHAIN: u32 = 0x8000_0000;

fn engine_type(kind: u32) -> u32 {
    kind << 2 | 3 | CHAIN
}
fn data(inst: u32) -> u32 {
    inst << 26 | 1 | CHAIN
}
fn enum_intr(intr: u32) -> u32 {
    intr << 15 | 8 | 2
}

/// Synthetic GP102-like table: GR on bit 12, LCE0..4 on bits 5, 6, 7, 10, 11.
fn ptop() -> Vec<u32> {
    let mut t = std::vec![engine_type(0), data(0), enum_intr(12)];
    for (inst, intr) in [(0, 5), (1, 6), (2, 7), (3, 10), (4, 11)] {
        t.extend([engine_type(0x13), data(inst), enum_intr(intr)]);
    }
    t.extend([engine_type(0x0e), data(0), 2]);
    t.resize(64, 0);
    t
}

#[derive(Default)]
struct Mock {
    regs: HashMap<u32, u32>,
    writes: Vec<(u32, u32)>,
}

impl Mock {
    fn set(&mut self, a: u32, v: u32) {
        self.regs.insert(a, v);
    }
    fn wrote(&self, a: u32) -> Vec<u32> {
        self.writes
            .iter()
            .filter(|w| w.0 == a)
            .map(|w| w.1)
            .collect()
    }
}

impl Bar0 for Mock {
    fn rd(&mut self, a: u32) -> u32 {
        *self.regs.get(&a).unwrap_or(&0)
    }
    fn wr(&mut self, a: u32, v: u32) {
        self.writes.push((a, v));
        if a == GR_NONSTALL_STATUS || (CE_INTR_STATUS..CE_INTR_STATUS + 9 * CE_STRIDE).contains(&a)
        {
            let cur = self.rd(a);
            self.regs.insert(a, cur & !v);
        } else if a == PMC_INTR_EN_SET_STALL {
            let cur = self.rd(PMC_INTR_EN_STALL);
            self.regs.insert(PMC_INTR_EN_STALL, cur | v);
        } else if a == PMC_INTR_EN_CLEAR_STALL {
            let cur = self.rd(PMC_INTR_EN_STALL);
            self.regs.insert(PMC_INTR_EN_STALL, cur & !v);
        } else if a == PMC_INTR_EN_SET_NONSTALL {
            let cur = self.rd(PMC_INTR_EN_NONSTALL);
            self.regs.insert(PMC_INTR_EN_NONSTALL, cur | v);
        } else if a == PMC_INTR_EN_CLEAR_NONSTALL {
            let cur = self.rd(PMC_INTR_EN_NONSTALL);
            self.regs.insert(PMC_INTR_EN_NONSTALL, cur & !v);
        }
    }
}

struct RacingBar0<F> {
    mock: Mock,
    before_set_stall: Option<F>,
}

impl<F: FnOnce(&mut Mock)> Bar0 for RacingBar0<F> {
    fn rd(&mut self, a: u32) -> u32 {
        self.mock.rd(a)
    }
    fn wr(&mut self, a: u32, v: u32) {
        if a == PMC_INTR_EN_SET_STALL {
            if let Some(f) = self.before_set_stall.take() {
                f(&mut self.mock);
            }
        }
        self.mock.wr(a, v);
    }
}

fn routing() -> Routing {
    let t = ptop();
    Routing::from_ptop(|i| t[i as usize], GP102_CE_PRESENT)
}

#[test]
fn ptop_decodes_gr_and_gp102_present_lces_only() {
    let r = routing();
    assert_eq!(r.gr_bit, 12);
    assert_eq!(&r.ce_bit[..5], &[5, 6, 7, 10, u32::MAX]);
    assert!(r.ce_bit[4..].iter().all(|&b| b == u32::MAX));
    assert_eq!(
        r.nonstall_mask(),
        1 << 12 | 1 << 5 | 1 << 6 | 1 << 7 | 1 << 10
    );
    assert_eq!(r.gr_stall_mask(), 1 << 12);
}

#[test]
fn ptop_all_ones_or_empty_decodes_nothing() {
    let r = Routing::from_ptop(|_| u32::MAX, GP102_CE_PRESENT);
    assert_eq!(r, Routing::NONE);
    assert_eq!(r.nonstall_mask(), 0);
    assert_eq!(r.gr_stall_mask(), 0);
    let r = Routing::from_ptop(|_| 0, GP102_CE_PRESENT);
    assert_eq!(r, Routing::NONE);
}

#[test]
fn top_clears_gr_and_ce_sources_and_reports_slots() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 12 | 1 << 10);
    m.set(GR_NONSTALL_STATUS, 2);
    m.set(CE_INTR_STATUS + 3 * CE_STRIDE, 2 | 1);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert!(t.claimed);
    assert_eq!(t.slots, 1 << SLOT_GR0 | 1 << slot_of_lce(3));
    assert_eq!(t.stuck, 0);
    assert_eq!(m.wrote(GR_NONSTALL_STATUS), [2]);
    assert_eq!(m.wrote(CE_INTR_STATUS + 3 * CE_STRIDE), [2]);
    assert_eq!(m.rd(CE_INTR_STATUS + 3 * CE_STRIDE), 1);
    assert!(m.wrote(PMC_INTR_EN_CLEAR_NONSTALL).is_empty());
    assert!(m.wrote(PMC_INTR_EN_CLEAR_STALL).is_empty());
    assert!(m.wrote(MSI_REARM).is_empty());
}

#[test]
fn top_shared_gr_and_ce_bit_is_not_marked_stuck_when_one_clears() {
    let mut r = Routing::NONE;
    r.gr_bit = 12;
    r.ce_bit[0] = 12;
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 12);
    m.set(GR_NONSTALL_STATUS, 2);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert!(t.claimed);
    assert_eq!(t.slots, 1 << SLOT_GR0);
    assert_eq!(t.stuck, 0);
    assert!(m.wrote(PMC_INTR_EN_CLEAR_NONSTALL).is_empty());
}

#[test]
fn top_masks_a_bit_whose_source_shows_nothing() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 7);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert!(t.claimed);
    assert_eq!(t.slots, 0);
    assert_eq!(t.stuck, 1 << 7);
    assert_eq!(m.wrote(PMC_INTR_EN_CLEAR_NONSTALL), [1 << 7]);
}

#[test]
fn top_ignores_bits_outside_the_mask_and_unclaimed_interrupts() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_NONSTALL, 1 << 11 | 1 << 12);
    m.set(GR_NONSTALL_STATUS, 2);
    let t = top(&mut m, &r, 1 << 5 | 1 << 6 | 1 << 7 | 1 << 10, 0);
    assert_eq!(t, Top::default());
    assert!(m.writes.is_empty());
}

#[test]
fn top_masks_our_stall_bit_for_the_thread_and_foreign_ones_for_good() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 1 << 12 | 1 << 8 | 1 << 24);
    m.set(PMC_INTR_EN_STALL, 1 << 12 | 1 << 8);
    let t = top(&mut m, &r, r.nonstall_mask(), r.gr_stall_mask());
    assert!(t.claimed && t.stall);
    assert_eq!(t.foreign, 1 << 8);
    assert_eq!(m.wrote(PMC_INTR_EN_CLEAR_STALL), [1 << 12, 1 << 8]);
}

#[test]
fn top_stall_bit_is_seen_even_when_the_enable_does_not_read_back() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 1 << 12);
    let t = top(&mut m, &r, 0, r.gr_stall_mask());
    assert!(t.stall);
    assert_eq!(t.foreign, 0);
}

#[test]
fn top_without_stall_service_leaves_a_pending_disabled_stall_bit_alone() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 1 << 12);
    let t = top(&mut m, &r, r.nonstall_mask(), 0);
    assert_eq!(t, Top::default());
    assert!(m.writes.is_empty());
}

#[test]
fn top_rejects_pri_error_reads_without_writes() {
    let r = routing();
    for register in [
        PMC_INTR_STALL,
        PMC_INTR_EN_STALL,
        PMC_INTR_NONSTALL,
        GR_NONSTALL_STATUS,
    ] {
        for error in [0xbadf_1100, u32::MAX] {
            let mut m = Mock::default();
            m.set(PMC_INTR_STALL, r.gr_stall_mask() | 1 << 8);
            m.set(PMC_INTR_EN_STALL, r.gr_stall_mask() | 1 << 8);
            m.set(PMC_INTR_NONSTALL, r.nonstall_mask());
            m.set(GR_NONSTALL_STATUS, NONSTALL_BIT);
            m.set(register, error);
            let t = top(&mut m, &r, r.nonstall_mask(), r.gr_stall_mask());
            assert_eq!(
                t,
                Top::default(),
                "register {register:#x}, error {error:#x}"
            );
            assert!(
                m.writes.is_empty(),
                "register {register:#x}, error {error:#x}"
            );
        }
    }
}

#[test]
fn top_on_a_lost_gpu_does_nothing() {
    let r = routing();
    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, u32::MAX);
    m.set(PMC_INTR_EN_STALL, u32::MAX);
    m.set(PMC_INTR_NONSTALL, u32::MAX);
    let t = top(&mut m, &r, r.nonstall_mask(), r.gr_stall_mask());
    assert_eq!(t, Top::default());
    assert!(m.writes.is_empty());
}

#[test]
fn storm_guard_trips_only_above_the_limit_inside_one_window() {
    let (mut s, mut c) = (0u64, 0u32);
    let t0 = 5_000_000_000u64;
    let mut tripped = false;
    for i in 0..STORM_LIMIT {
        let (ns, nc, trip) = storm_tick(s, c, t0 + u64::from(i));
        s = ns;
        c = nc;
        tripped |= trip;
    }
    assert!(!tripped);
    assert_eq!(c, STORM_LIMIT);
    let (_, _, trip) = storm_tick(s, c, t0 + STORM_WINDOW_NS - 1);
    assert!(trip);
    let (ns, nc, trip) = storm_tick(s, c, t0 + STORM_WINDOW_NS);
    assert_eq!((ns, nc, trip), (t0 + STORM_WINDOW_NS, 1, false));
    assert_eq!(storm_tick(t0, 10, t0 - 1), (t0 - 1, 1, false));
}

#[test]
fn stall_guard_has_its_own_lower_limit() {
    let (mut s, mut c) = (0u64, 0u32);
    let mut trips = 0;
    for i in 0..=STALL_LIMIT {
        let (ns, nc, trip) = stall_tick(s, c, 1_000 + u64::from(i));
        s = ns;
        c = nc;
        trips += u32::from(trip);
    }
    assert_eq!(trips, 1);
    const { assert!(STALL_LIMIT < STORM_LIMIT) };
}

#[test]
fn packing() {
    assert_eq!(
        pack_source_enables(2, [7, 0x3f, 1, 0x15]),
        2 | (7 << 6) | (0x3f << 12) | (1 << 18) | (0x15 << 24)
    );
    assert_eq!(pack_seen(0b1011, 70_000), 0xffff_000b);
}

#[test]
fn parked_stall_bit_is_requeued_a_bounded_number_of_times() {
    let mut count = 0;
    let mut passes = 0;
    while let Some(next) = stall_requeue(count) {
        assert_eq!(next, count + 1);
        count = next;
        passes += 1;
        assert!(passes <= MAX_STALL_RETRIES, "unbounded requeue");
    }
    assert_eq!(passes, MAX_STALL_RETRIES);
    assert_eq!(stall_requeue(count), None);
    assert_eq!(stall_requeue(u32::MAX), None);
    // A re-enabled bit starts over.
    assert_eq!(stall_requeue(0), Some(1));
}

#[test]
fn rearm_stall_clears_owned_enables_when_tripped_flips_before_write() {
    let r = routing();
    let owned_nonstall = r.nonstall_mask();
    let owned_stall = r.gr_stall_mask();
    let state = core::cell::Cell::new(RearmState {
        on: true,
        tripped: false,
        lost: false,
    });
    let mut mock = Mock::default();
    mock.set(PMC_INTR_EN_NONSTALL, owned_nonstall);
    mock.set(PMC_INTR_EN_STALL, 0);
    mock.set(PMC_INTR_STALL, 0);
    let mut io = RacingBar0 {
        mock,
        before_set_stall: Some(|m: &mut Mock| {
            let mut s = state.get();
            s.tripped = true;
            state.set(s);
            clear_owned(m, owned_nonstall, owned_stall);
        }),
    };
    let mut unparked = false;
    assert!(rearm_stall(
        &mut io,
        owned_nonstall,
        owned_stall,
        || state.get(),
        || unparked = true,
    ));
    assert!(unparked);
    assert_eq!(io.mock.rd(PMC_INTR_EN_STALL) & owned_stall, 0);
    assert_eq!(io.mock.rd(PMC_INTR_EN_NONSTALL) & owned_nonstall, 0);
    assert_eq!(
        io.mock.writes.last().copied(),
        Some((PMC_INTR_EN_CLEAR_STALL, owned_stall))
    );
}

#[test]
fn rearm_stall_clears_owned_enables_when_on_flips_false_before_write() {
    let r = routing();
    let owned_nonstall = r.nonstall_mask();
    let owned_stall = r.gr_stall_mask();
    let state = core::cell::Cell::new(RearmState {
        on: true,
        tripped: false,
        lost: false,
    });
    let mut mock = Mock::default();
    mock.set(PMC_INTR_EN_NONSTALL, owned_nonstall);
    mock.set(PMC_INTR_EN_STALL, 0);
    mock.set(PMC_INTR_STALL, 0);
    let mut io = RacingBar0 {
        mock,
        before_set_stall: Some(|m: &mut Mock| {
            let mut s = state.get();
            s.on = false;
            state.set(s);
            clear_owned(m, owned_nonstall, owned_stall);
        }),
    };
    let mut unparked = false;
    assert!(rearm_stall(
        &mut io,
        owned_nonstall,
        owned_stall,
        || state.get(),
        || unparked = true,
    ));
    assert!(unparked);
    assert_eq!(io.mock.rd(PMC_INTR_EN_STALL) & owned_stall, 0);
    assert_eq!(io.mock.rd(PMC_INTR_EN_NONSTALL) & owned_nonstall, 0);
    assert_eq!(
        io.mock.writes.last().copied(),
        Some((PMC_INTR_EN_CLEAR_STALL, owned_stall))
    );
}

#[test]
fn rearm_stall_honours_lost_when_stop_abandons_before_write() {
    let r = routing();
    let owned_nonstall = r.nonstall_mask();
    let owned_stall = r.gr_stall_mask();
    let state = core::cell::Cell::new(RearmState {
        on: true,
        tripped: false,
        lost: false,
    });
    let mut mock = Mock::default();
    mock.set(PMC_INTR_EN_STALL, 0);
    mock.set(PMC_INTR_STALL, 0);
    let mut io = RacingBar0 {
        mock,
        before_set_stall: Some(|_: &mut Mock| {
            let mut s = state.get();
            s.lost = true;
            s.on = false;
            state.set(s);
        }),
    };
    assert!(rearm_stall(
        &mut io,
        owned_nonstall,
        owned_stall,
        || state.get(),
        || {},
    ));
    assert!(io.mock.wrote(PMC_INTR_EN_CLEAR_NONSTALL).is_empty());
    assert!(io.mock.wrote(PMC_INTR_EN_CLEAR_STALL).is_empty());
    assert!(!rearm_needs_clear(RearmState {
        on: false,
        tripped: true,
        lost: true,
    }));
}

#[test]
fn rearm_stall_enables_when_clear_and_keeps_parked_when_pending() {
    let r = routing();
    let owned_nonstall = r.nonstall_mask();
    let owned_stall = r.gr_stall_mask();
    let active = RearmState {
        on: true,
        tripped: false,
        lost: false,
    };

    let mut m = Mock::default();
    m.set(PMC_INTR_STALL, 0);
    let mut unparked = false;
    assert!(rearm_stall(
        &mut m,
        owned_nonstall,
        owned_stall,
        || active,
        || unparked = true,
    ));
    assert!(unparked);
    assert_eq!(m.rd(PMC_INTR_EN_STALL), owned_stall);
    assert!(m.wrote(PMC_INTR_EN_CLEAR_STALL).is_empty());
    assert!(m.wrote(PMC_INTR_EN_CLEAR_NONSTALL).is_empty());

    for pending in [owned_stall, u32::MAX] {
        let mut m = Mock::default();
        m.set(PMC_INTR_STALL, pending);
        let mut unparked = false;
        assert!(!rearm_stall(
            &mut m,
            owned_nonstall,
            owned_stall,
            || active,
            || unparked = true,
        ));
        assert!(!unparked);
        assert!(m.writes.is_empty());
    }

    for inactive in [
        RearmState {
            on: false,
            tripped: false,
            lost: false,
        },
        RearmState {
            on: true,
            tripped: true,
            lost: false,
        },
        RearmState {
            on: true,
            tripped: false,
            lost: true,
        },
    ] {
        let mut m = Mock::default();
        let mut unparked = false;
        assert!(rearm_stall(
            &mut m,
            owned_nonstall,
            owned_stall,
            || inactive,
            || unparked = true,
        ));
        assert!(!unparked);
        assert!(m.writes.is_empty());
    }
}
