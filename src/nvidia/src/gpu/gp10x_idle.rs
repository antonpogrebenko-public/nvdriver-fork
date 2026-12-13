//! GP102 idle clocks: the VBIOS P8 minimums, entered with no client and, opt-in, while a client's
//! GPU is idle. The policy follows stock's observed behaviour ([O] GTX 1080 Ti, 580.196.07), not REA.

use crate::gpu::gp107_clock_fll;
use crate::gpu::gp107_clock_pstate::{ClockBounds, ClockPstates};
use crate::gpu::gp107_clock_transition::{FllClocks, GPC2CLK, SYS2CLK, XBAR2CLK};
use nv_rs_abi::NvStatus;

pub const IDLE_PSTATE_ID: u8 = 8;
const GRID_SEARCH_MHZ: u16 = 64;
const PSTATE_SLOTS: [usize; 3] = [0, 1, 3];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Refusal {
    NoIdleState = 1,
    NotProgrammable = 2,
    AlreadyAtFloor = 3,
}

fn at_or_above_minimum(
    bounds: ClockBounds,
    round_down: &impl Fn(u16) -> Result<u32, NvStatus>,
) -> Result<u32, Refusal> {
    if bounds.min_mhz == 0 || bounds.max_mhz < bounds.min_mhz {
        return Err(Refusal::NoIdleState);
    }
    let last = bounds
        .max_mhz
        .min(bounds.min_mhz.saturating_add(GRID_SEARCH_MHZ));
    for mhz in bounds.min_mhz..=last {
        let output = round_down(mhz).map_err(|_| Refusal::NotProgrammable)?;
        if output >= u32::from(bounds.min_mhz) && output <= u32::from(bounds.max_mhz) {
            return Ok(output * 1000);
        }
    }
    Err(Refusal::NotProgrammable)
}

pub fn idle_minimums(
    bounds: [ClockBounds; 3],
    round_down: [&dyn Fn(u16) -> Result<u32, NvStatus>; 3],
) -> Result<FllClocks, Refusal> {
    Ok(FllClocks {
        gpc_khz: at_or_above_minimum(bounds[0], &round_down[0])?,
        xbar_khz: at_or_above_minimum(bounds[1], &round_down[1])?,
        sys_khz: at_or_above_minimum(bounds[2], &round_down[2])?,
    })
}

pub fn idle_clocks(minimums: FllClocks, baseline: FllClocks) -> Result<FllClocks, Refusal> {
    let idle = FllClocks {
        gpc_khz: minimums.gpc_khz.min(baseline.gpc_khz),
        xbar_khz: minimums.xbar_khz.min(baseline.xbar_khz),
        sys_khz: minimums.sys_khz.min(baseline.sys_khz),
    };
    if idle == baseline {
        return Err(Refusal::AlreadyAtFloor);
    }
    Ok(idle)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IdlePlan {
    pub minimums: Option<FllClocks>,
    pub point: Result<FllClocks, Refusal>,
}

pub fn idle_plan_from_tables(
    pstates: &ClockPstates<'_>,
    fll: &[u8],
    baseline: FllClocks,
) -> IdlePlan {
    let Some(state) = pstates.state_by_id(IDLE_PSTATE_ID) else {
        return IdlePlan {
            minimums: None,
            point: Err(Refusal::NoIdleState),
        };
    };
    let round_down = |mask: u32| {
        move |mhz: u16| {
            gp107_clock_fll::frequency_scale(fll, mask, None).map(|scale| scale.round_down(mhz))
        }
    };
    let (gpc, xbar, sys) = (
        round_down(GPC2CLK),
        round_down(XBAR2CLK),
        round_down(SYS2CLK),
    );
    match idle_minimums(
        PSTATE_SLOTS.map(|slot| state.clocks[slot]),
        [&gpc, &xbar, &sys],
    ) {
        Ok(minimums) => IdlePlan {
            minimums: Some(minimums),
            point: idle_clocks(minimums, baseline),
        },
        Err(refusal) => IdlePlan {
            minimums: None,
            point: Err(refusal),
        },
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Entered,
    EnterFailedRestored(NvStatus),
    EnterFailedUnrestored(NvStatus),
    Left,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IdleFloor {
    point: Option<FllClocks>,
    low: bool,
    off: bool,
    quiet_since_ns: Option<u64>,
    entries: u32,
}

impl IdleFloor {
    pub const fn new(point: Option<FllClocks>) -> Self {
        Self {
            point,
            low: false,
            off: false,
            quiet_since_ns: None,
            entries: 0,
        }
    }

    pub const fn point(&self) -> Option<FllClocks> {
        self.point
    }

    pub const fn is_low(&self) -> bool {
        self.low
    }

    pub const fn is_off(&self) -> bool {
        self.off
    }

    pub const fn entries(&self) -> u32 {
        self.entries
    }

    pub fn tick(
        &mut self,
        enabled: bool,
        quiet: bool,
        now_ns: u64,
        delay_ns: u64,
        baseline: FllClocks,
        mut request: impl FnMut(FllClocks, bool) -> Result<(), NvStatus>,
    ) -> Option<Event> {
        if self.low {
            if !enabled && quiet {
                return self.leave(baseline, request).ok().flatten();
            }
            return None;
        }
        let point = self.point?;
        if !enabled || self.off || !quiet {
            self.quiet_since_ns = None;
            return None;
        }
        let since = *self.quiet_since_ns.get_or_insert(now_ns);
        if now_ns.wrapping_sub(since) < delay_ns {
            return None;
        }
        self.quiet_since_ns = None;
        match request(point, false) {
            Ok(()) => {
                self.low = true;
                self.entries = self.entries.saturating_add(1);
                Some(Event::Entered)
            }
            Err(status) => {
                self.off = true;
                if request(baseline, true).is_ok() {
                    Some(Event::EnterFailedRestored(status))
                } else {
                    self.low = true;
                    Some(Event::EnterFailedUnrestored(status))
                }
            }
        }
    }

    pub fn leave(
        &mut self,
        baseline: FllClocks,
        mut request: impl FnMut(FllClocks, bool) -> Result<(), NvStatus>,
    ) -> Result<Option<Event>, NvStatus> {
        self.quiet_since_ns = None;
        if !self.low {
            return Ok(None);
        }
        match request(baseline, true) {
            Ok(()) => {
                self.low = false;
                Ok(Some(Event::Left))
            }
            Err(status) => {
                self.off = true;
                Err(status)
            }
        }
    }
}

pub const JOB_IDLE_RATED_TICKS: u32 = 5;
pub const JOB_IDLE_LOW_NS: u64 = 20_000_000_000;
pub const JOB_IDLE_CHURN_WINDOW_NS: u64 = 60_000_000_000;
pub const JOB_IDLE_CHURN_RETURNS: u32 = 12;
pub const JOB_IDLE_RESUME_HOP_BINS: usize = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JobIdleStep {
    Run {
        climb: bool,
    },
    Rated,
    Low,
    Resume {
        gpc_khz: u32,
        from_low: bool,
        churn_off: bool,
    },
}

pub fn job_low_clocks(minimums: Option<FllClocks>, current: FllClocks) -> Option<FllClocks> {
    idle_clocks(minimums?, current).ok()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JobMemoryAction {
    None,
    Lower,
    Raise,
}

pub fn job_memory_action(
    step: JobIdleStep,
    entering_low: bool,
    enabled: bool,
    memory_at_p0: bool,
    lowered: bool,
) -> JobMemoryAction {
    match step {
        JobIdleStep::Low if entering_low && enabled && memory_at_p0 && !lowered => {
            JobMemoryAction::Lower
        }
        JobIdleStep::Resume { .. } if lowered => JobMemoryAction::Raise,
        _ => JobMemoryAction::None,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum JobLevel {
    Busy,
    Rated,
    Low,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JobIdle {
    level: JobLevel,
    idle_ticks: u32,
    idle_since_ns: u64,
    resume_khz: u32,
    churn_since_ns: u64,
    churn_returns: u32,
    off: bool,
}

impl Default for JobIdle {
    fn default() -> Self {
        Self::new()
    }
}

impl JobIdle {
    pub const fn new() -> Self {
        Self {
            level: JobLevel::Busy,
            idle_ticks: 0,
            idle_since_ns: 0,
            resume_khz: 0,
            churn_since_ns: 0,
            churn_returns: 0,
            off: false,
        }
    }

    pub const fn is_low(&self) -> bool {
        matches!(self.level, JobLevel::Low)
    }

    pub const fn is_dropped(&self) -> bool {
        !matches!(self.level, JobLevel::Busy)
    }

    pub const fn is_off(&self) -> bool {
        self.off
    }

    pub fn start_session(&mut self) {
        self.level = JobLevel::Busy;
        self.idle_ticks = 0;
        self.churn_returns = 0;
    }

    pub fn abandon(&mut self) {
        self.level = JobLevel::Busy;
        self.idle_ticks = 0;
    }

    pub fn step_failed(&mut self) {
        self.abandon();
        self.off = true;
    }

    pub fn tick(
        &mut self,
        enabled: bool,
        busy: bool,
        now_ns: u64,
        cur_gpc_khz: u32,
        low_available: bool,
    ) -> JobIdleStep {
        if self.off || !enabled || busy {
            self.idle_ticks = 0;
            if !self.is_dropped() {
                return JobIdleStep::Run { climb: true };
            }
            let from_low = self.is_low();
            self.level = JobLevel::Busy;
            let churn_off = !self.off && enabled && self.note_return(now_ns);
            self.off |= churn_off;
            return JobIdleStep::Resume {
                gpc_khz: self.resume_khz,
                from_low,
                churn_off,
            };
        }
        match self.level {
            JobLevel::Busy => {
                if self.idle_ticks == 0 {
                    self.idle_since_ns = now_ns;
                }
                self.idle_ticks = self.idle_ticks.saturating_add(1);
                if self.idle_ticks < JOB_IDLE_RATED_TICKS {
                    return JobIdleStep::Run { climb: false };
                }
                self.level = JobLevel::Rated;
                self.resume_khz = cur_gpc_khz;
                JobIdleStep::Rated
            }
            JobLevel::Rated => {
                if low_available && now_ns.wrapping_sub(self.idle_since_ns) >= JOB_IDLE_LOW_NS {
                    self.level = JobLevel::Low;
                    JobIdleStep::Low
                } else {
                    JobIdleStep::Rated
                }
            }
            JobLevel::Low => JobIdleStep::Low,
        }
    }

    fn note_return(&mut self, now_ns: u64) -> bool {
        if self.churn_returns == 0
            || now_ns.wrapping_sub(self.churn_since_ns) >= JOB_IDLE_CHURN_WINDOW_NS
        {
            self.churn_since_ns = now_ns;
            self.churn_returns = 0;
        }
        self.churn_returns += 1;
        self.churn_returns > JOB_IDLE_CHURN_RETURNS
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;
    use std::vec::Vec;

    fn grid(mhz: u16) -> Result<u32, NvStatus> {
        let steps = (u32::from(mhz) + 1) * 16 - 1;
        Ok((steps / 405) * 405 / 16)
    }

    const fn bounds(min_mhz: u16, max_mhz: u16) -> ClockBounds {
        ClockBounds {
            nominal_mhz: min_mhz,
            min_mhz,
            max_mhz,
        }
    }

    const BASELINE: FllClocks = FllClocks {
        gpc_khz: 1_215_000,
        xbar_khz: 1_215_000,
        sys_khz: 1_215_000,
    };
    const IDLE: FllClocks = FllClocks {
        gpc_khz: 278_000,
        xbar_khz: 278_000,
        sys_khz: 278_000,
    };

    fn p8() -> [ClockBounds; 3] {
        [bounds(278, 1215), bounds(278, 1215), bounds(278, 1215)]
    }

    fn minimums(bounds: [ClockBounds; 3]) -> Result<FllClocks, Refusal> {
        idle_minimums(bounds, [&grid, &grid, &grid])
    }

    #[test]
    fn idle_point_is_the_p8_minimum_on_the_fll_grid() {
        assert_eq!(minimums(p8()), Ok(IDLE));
        assert_eq!(idle_clocks(IDLE, BASELINE), Ok(IDLE));
        let off_grid = [bounds(280, 1215), bounds(278, 1215), bounds(278, 1215)];
        assert_eq!(minimums(off_grid).unwrap().gpc_khz, 303_000);
    }

    const CORE_AT_MINIMUM: FllClocks = FllClocks {
        gpc_khz: 278_000,
        xbar_khz: 1_088_000,
        sys_khz: 1_088_000,
    };

    #[test]
    fn nothing_to_do_when_every_clock_is_at_its_minimum() {
        assert_eq!(
            idle_clocks(CORE_AT_MINIMUM, CORE_AT_MINIMUM),
            Err(Refusal::AlreadyAtFloor)
        );
        assert_eq!(idle_clocks(IDLE, IDLE), Err(Refusal::AlreadyAtFloor));
        let below = FllClocks {
            gpc_khz: 253_000,
            xbar_khz: 253_000,
            sys_khz: 253_000,
        };
        assert_eq!(idle_clocks(IDLE, below), Err(Refusal::AlreadyAtFloor));
    }

    #[test]
    fn bus_and_system_step_down_when_the_core_is_already_at_the_floor() {
        assert_eq!(idle_clocks(IDLE, CORE_AT_MINIMUM), Ok(IDLE));
        let bus_only = FllClocks {
            xbar_khz: 278_000,
            ..CORE_AT_MINIMUM
        };
        assert_eq!(idle_clocks(bus_only, CORE_AT_MINIMUM), Ok(bus_only));
    }

    #[test]
    fn a_clock_below_its_minimum_stays_and_no_clock_is_ever_raised() {
        let low_bus = FllClocks {
            xbar_khz: 253_000,
            ..BASELINE
        };
        let idle = idle_clocks(CORE_AT_MINIMUM, low_bus).unwrap();
        assert_eq!(
            idle,
            FllClocks {
                gpc_khz: 278_000,
                xbar_khz: 253_000,
                sys_khz: 1_088_000,
            }
        );
        for (minimum, baseline) in [
            (IDLE, BASELINE),
            (CORE_AT_MINIMUM, BASELINE),
            (CORE_AT_MINIMUM, low_bus),
        ] {
            let idle = idle_clocks(minimum, baseline).unwrap();
            assert!(idle.gpc_khz <= baseline.gpc_khz);
            assert!(idle.xbar_khz <= baseline.xbar_khz);
            assert!(idle.sys_khz <= baseline.sys_khz);
        }
    }

    #[test]
    fn the_core_steps_down_from_a_baseline_above_the_p8_range() {
        let above = FllClocks {
            gpc_khz: 1_240_000,
            ..BASELINE
        };
        assert_eq!(
            idle_clocks(CORE_AT_MINIMUM, above).unwrap().gpc_khz,
            278_000
        );
    }

    #[test]
    fn no_idle_point_without_usable_bounds_or_grid() {
        let empty = [bounds(0, 0), bounds(278, 1215), bounds(278, 1215)];
        assert_eq!(minimums(empty), Err(Refusal::NoIdleState));
        let narrow = [bounds(280, 290), bounds(278, 1215), bounds(278, 1215)];
        assert_eq!(minimums(narrow), Err(Refusal::NotProgrammable));
        let broken = |_: u16| Err(NvStatus::NOT_SUPPORTED);
        assert_eq!(
            idle_minimums(p8(), [&broken, &grid, &grid]),
            Err(Refusal::NotProgrammable)
        );
    }

    const DELAY: u64 = 5_000_000_000;
    const SECOND: u64 = 1_000_000_000;

    struct Pmu {
        clocks: FllClocks,
        requests: Vec<(FllClocks, bool)>,
        fail: Vec<bool>,
    }

    impl Pmu {
        fn new() -> Self {
            Self {
                clocks: BASELINE,
                requests: Vec::new(),
                fail: Vec::new(),
            }
        }
        fn failing(pattern: &[bool]) -> Self {
            Self {
                fail: pattern.to_vec(),
                ..Self::new()
            }
        }
        fn request(&mut self, clocks: FllClocks, ascending: bool) -> Result<(), NvStatus> {
            let index = self.requests.len();
            self.requests.push((clocks, ascending));
            if self.fail.get(index).copied().unwrap_or(false) {
                return Err(NvStatus(0x65));
            }
            self.clocks = clocks;
            Ok(())
        }
    }

    fn tick(
        floor: &mut IdleFloor,
        pmu: &mut Pmu,
        enabled: bool,
        quiet: bool,
        at_s: u64,
    ) -> Option<Event> {
        floor.tick(
            enabled,
            quiet,
            at_s * SECOND,
            DELAY,
            BASELINE,
            |clocks, up| pmu.request(clocks, up),
        )
    }

    #[test]
    fn steps_down_after_the_quiet_delay_and_back_up_on_leave() {
        let mut floor = IdleFloor::new(Some(IDLE));
        let mut pmu = Pmu::new();
        for second in 0..5 {
            assert_eq!(tick(&mut floor, &mut pmu, true, true, second), None);
        }
        assert!(pmu.requests.is_empty());
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 5),
            Some(Event::Entered)
        );
        assert_eq!(pmu.requests, vec![(IDLE, false)]);
        assert!(floor.is_low());
        for second in 6..60 {
            assert_eq!(tick(&mut floor, &mut pmu, true, true, second), None);
        }
        assert_eq!(pmu.requests.len(), 1);
        let left = floor.leave(BASELINE, |clocks, up| pmu.request(clocks, up));
        assert_eq!(left, Ok(Some(Event::Left)));
        assert_eq!(pmu.requests[1], (BASELINE, true));
        assert_eq!(pmu.clocks, BASELINE);
        assert!(!floor.is_low());
        let again = floor.leave(BASELINE, |clocks, up| pmu.request(clocks, up));
        assert_eq!(again, Ok(None));
        assert_eq!(pmu.requests.len(), 2);
    }

    #[test]
    fn activity_restarts_the_quiet_delay() {
        let mut floor = IdleFloor::new(Some(IDLE));
        let mut pmu = Pmu::new();
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 0), None);
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 4), None);
        assert_eq!(tick(&mut floor, &mut pmu, true, false, 5), None);
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 6), None);
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 10), None);
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 11),
            Some(Event::Entered)
        );
        floor
            .leave(BASELINE, |clocks, up| pmu.request(clocks, up))
            .unwrap();
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 100), None);
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 104), None);
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 105),
            Some(Event::Entered)
        );
        assert_eq!(floor.entries(), 2);
    }

    #[test]
    fn disabled_or_without_a_point_nothing_is_ever_requested() {
        let mut pmu = Pmu::new();
        let mut floor = IdleFloor::new(Some(IDLE));
        for second in 0..30 {
            assert_eq!(tick(&mut floor, &mut pmu, false, true, second), None);
        }
        let mut none = IdleFloor::new(None);
        for second in 0..30 {
            assert_eq!(tick(&mut none, &mut pmu, true, true, second), None);
        }
        assert_eq!(
            none.leave(BASELINE, |clocks, up| pmu.request(clocks, up)),
            Ok(None)
        );
        assert!(pmu.requests.is_empty());
    }

    #[test]
    fn a_failed_step_down_is_undone_and_not_tried_again() {
        let mut floor = IdleFloor::new(Some(IDLE));
        let mut pmu = Pmu::failing(&[true]);
        tick(&mut floor, &mut pmu, true, true, 0);
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 5),
            Some(Event::EnterFailedRestored(NvStatus(0x65)))
        );
        assert_eq!(pmu.requests, vec![(IDLE, false), (BASELINE, true)]);
        assert!(!floor.is_low() && floor.is_off());
        for second in 6..60 {
            assert_eq!(tick(&mut floor, &mut pmu, true, true, second), None);
        }
        assert_eq!(pmu.requests.len(), 2);
        assert_eq!(pmu.clocks, BASELINE);
    }

    #[test]
    fn a_step_down_that_cannot_be_undone_is_retried_upwards_only() {
        let mut floor = IdleFloor::new(Some(IDLE));
        let mut pmu = Pmu::failing(&[true, true, true]);
        tick(&mut floor, &mut pmu, true, true, 0);
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 5),
            Some(Event::EnterFailedUnrestored(NvStatus(0x65)))
        );
        assert!(floor.is_low() && floor.is_off());
        assert_eq!(tick(&mut floor, &mut pmu, true, true, 20), None);
        let first = floor.leave(BASELINE, |clocks, up| pmu.request(clocks, up));
        assert_eq!(first, Err(NvStatus(0x65)));
        assert!(floor.is_low());
        let second = floor.leave(BASELINE, |clocks, up| pmu.request(clocks, up));
        assert_eq!(second, Ok(Some(Event::Left)));
        assert_eq!(
            pmu.requests,
            vec![
                (IDLE, false),
                (BASELINE, true),
                (BASELINE, true),
                (BASELINE, true)
            ]
        );
        for second in 30..60 {
            assert_eq!(tick(&mut floor, &mut pmu, true, true, second), None);
        }
        assert_eq!(pmu.requests.len(), 4);
    }

    #[test]
    fn a_failed_step_up_keeps_the_state_low_and_switches_idle_off() {
        let mut floor = IdleFloor::new(Some(IDLE));
        let mut pmu = Pmu::failing(&[false, true]);
        tick(&mut floor, &mut pmu, true, true, 0);
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 5),
            Some(Event::Entered)
        );
        let failed = floor.leave(BASELINE, |clocks, up| pmu.request(clocks, up));
        assert_eq!(failed, Err(NvStatus(0x65)));
        assert!(floor.is_low() && floor.is_off());
        assert_eq!(pmu.clocks, IDLE);
        let retried = floor.leave(BASELINE, |clocks, up| pmu.request(clocks, up));
        assert_eq!(retried, Ok(Some(Event::Left)));
        assert_eq!(pmu.clocks, BASELINE);
        for second in 6..60 {
            assert_eq!(tick(&mut floor, &mut pmu, true, true, second), None);
        }
        assert_eq!(pmu.requests.len(), 3);
    }

    #[test]
    fn switching_the_parameter_off_while_idle_returns_to_the_baseline() {
        let mut floor = IdleFloor::new(Some(IDLE));
        let mut pmu = Pmu::new();
        tick(&mut floor, &mut pmu, true, true, 0);
        assert_eq!(
            tick(&mut floor, &mut pmu, true, true, 5),
            Some(Event::Entered)
        );
        assert_eq!(
            tick(&mut floor, &mut pmu, false, true, 6),
            Some(Event::Left)
        );
        assert_eq!(pmu.clocks, BASELINE);
        assert_eq!(tick(&mut floor, &mut pmu, false, true, 30), None);
        assert_eq!(pmu.requests.len(), 2);
    }

    const TICK: u64 = 200_000_000;

    #[test]
    fn job_memory_stays_at_p8_through_the_idle_state_until_the_first_busy_tick() {
        const RATED: u32 = 3_188_000;
        const LOW: u32 = 278_000;
        let mut job = JobIdle::new();
        let (mut now, mut gpc, mut at_p0, mut lowered) = (0u64, 3_974_000u32, true, false);
        let (mut lowers, mut raises) = (0, 0);
        let mut tick = |busy: bool, job: &mut JobIdle| {
            now += TICK;
            let step = job.tick(true, busy, now, gpc, true);
            let entering_low = step == JobIdleStep::Low && gpc > LOW;
            match job_memory_action(step, entering_low, true, at_p0, lowered) {
                JobMemoryAction::Lower => {
                    assert_eq!(gpc, RATED, "the switch down runs at the rated clocks");
                    (at_p0, lowered) = (false, true);
                    lowers += 1;
                }
                JobMemoryAction::Raise => {
                    (at_p0, lowered) = (true, false);
                    raises += 1;
                }
                JobMemoryAction::None => {}
            }
            match step {
                JobIdleStep::Rated => gpc = RATED,
                JobIdleStep::Low => gpc = LOW,
                JobIdleStep::Resume { gpc_khz, .. } => gpc = gpc_khz,
                JobIdleStep::Run { .. } => {}
            }
            (step, at_p0, lowers, raises)
        };
        for n in 0..100 {
            let (step, at_p0, ..) = tick(false, &mut job);
            assert_ne!(step, JobIdleStep::Low, "tick {n}");
            assert!(at_p0, "memory is not touched before the 20 s state");
        }
        assert_eq!(tick(false, &mut job), (JobIdleStep::Low, false, 1, 0));
        for _ in 0..600 {
            assert_eq!(tick(false, &mut job), (JobIdleStep::Low, false, 1, 0));
        }
        let (step, at_p0, lowers, raises) = tick(true, &mut job);
        assert!(matches!(step, JobIdleStep::Resume { from_low: true, .. }));
        assert_eq!((at_p0, lowers, raises), (true, 1, 1));
        for _ in 0..50 {
            assert_eq!(
                tick(true, &mut job),
                (JobIdleStep::Run { climb: true }, true, 1, 1)
            );
        }
    }

    #[test]
    fn job_memory_action_needs_the_parameter_p0_memory_and_the_entering_tick() {
        let low = JobIdleStep::Low;
        let resume = JobIdleStep::Resume {
            gpc_khz: 3_188_000,
            from_low: true,
            churn_off: false,
        };
        assert_eq!(
            job_memory_action(low, true, true, true, false),
            JobMemoryAction::Lower
        );
        assert_eq!(
            job_memory_action(low, true, false, true, false),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(low, true, true, false, false),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(low, false, true, true, false),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(low, true, true, false, true),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(low, false, true, false, true),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(JobIdleStep::Rated, false, true, true, false),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(resume, false, false, false, true),
            JobMemoryAction::Raise
        );
        assert_eq!(
            job_memory_action(resume, false, true, true, false),
            JobMemoryAction::None
        );
        assert_eq!(
            job_memory_action(JobIdleStep::Run { climb: true }, false, true, false, true),
            JobMemoryAction::None
        );
    }

    #[test]
    fn job_idle_has_a_low_point_when_the_card_booted_at_the_p8_clocks() {
        let minimums = FllClocks {
            gpc_khz: 278_000,
            xbar_khz: 1_088_000,
            sys_khz: 1_088_000,
        };
        let boot = minimums;
        assert_eq!(idle_clocks(minimums, boot), Err(Refusal::AlreadyAtFloor));
        let no_client_point: Option<FllClocks> = idle_clocks(minimums, boot).ok();
        assert_eq!(
            no_client_point, None,
            "what the in-job step used to be given"
        );

        let rated = FllClocks {
            gpc_khz: 3_188_000,
            xbar_khz: 2_176_000,
            sys_khz: 2_176_000,
        };
        let low = job_low_clocks(Some(minimums), rated);
        assert_eq!(low, Some(minimums));
        let mut job = JobIdle::new();
        let mut now = 0;
        let steps = (0..101)
            .map(|_| {
                now += TICK;
                job.tick(true, false, now, rated.gpc_khz, low.is_some())
            })
            .collect::<Vec<_>>();
        assert_eq!(steps[100], JobIdleStep::Low);
        assert!(job.is_low());

        let mixed = FllClocks {
            gpc_khz: 3_188_000,
            xbar_khz: 900_000,
            sys_khz: 1_088_000,
        };
        assert_eq!(
            job_low_clocks(Some(minimums), mixed),
            Some(FllClocks {
                gpc_khz: 278_000,
                xbar_khz: 900_000,
                sys_khz: 1_088_000
            })
        );
        assert_eq!(job_low_clocks(None, rated), None);
        assert_eq!(job_low_clocks(Some(minimums), minimums), None);
    }

    fn job_run(
        job: &mut JobIdle,
        now: &mut u64,
        busy: bool,
        ticks: usize,
        khz: u32,
    ) -> Vec<JobIdleStep> {
        (0..ticks)
            .map(|_| {
                *now += TICK;
                job.tick(true, busy, *now, khz, true)
            })
            .collect()
    }

    #[test]
    fn job_idle_follows_nvidia_rated_after_1_s_idle_clocks_after_20_s() {
        let mut job = JobIdle::new();
        let mut now = 1_000_000_000;
        assert_eq!(
            job_run(&mut job, &mut now, true, 3, 3_974_000),
            vec![JobIdleStep::Run { climb: true }; 3]
        );
        let steps = job_run(&mut job, &mut now, false, 5, 3_974_000);
        assert_eq!(steps[..4], [JobIdleStep::Run { climb: false }; 4]);
        assert_eq!(steps[4], JobIdleStep::Rated);
        assert!(job.is_dropped() && !job.is_low());
        let steps = job_run(&mut job, &mut now, false, 96, 3_188_000);
        assert!(steps[..95].iter().all(|step| *step == JobIdleStep::Rated));
        assert_eq!(steps[95], JobIdleStep::Low);
        assert!(job.is_low());
        assert_eq!(
            job_run(&mut job, &mut now, false, 600, 278_000),
            vec![JobIdleStep::Low; 600]
        );
        assert_eq!(
            job_run(&mut job, &mut now, true, 2, 278_000),
            [
                JobIdleStep::Resume {
                    gpc_khz: 3_974_000,
                    from_low: true,
                    churn_off: false
                },
                JobIdleStep::Run { climb: true }
            ]
        );
        assert!(!job.is_dropped() && !job.is_off());
    }

    #[test]
    fn job_idle_ignores_gaps_shorter_than_a_second_and_does_nothing_when_off() {
        let mut job = JobIdle::new();
        let mut now = 0;
        for _ in 0..50 {
            assert_eq!(
                job_run(&mut job, &mut now, false, 4, 3_900_000),
                vec![JobIdleStep::Run { climb: false }; 4]
            );
            assert_eq!(
                job_run(&mut job, &mut now, true, 1, 3_900_000),
                [JobIdleStep::Run { climb: true }]
            );
        }
        assert!(!job.is_dropped());
        for _ in 0..300 {
            now += TICK;
            assert_eq!(
                job.tick(false, false, now, 3_900_000, true),
                JobIdleStep::Run { climb: true }
            );
        }
        let steps = (0..400)
            .map(|_| {
                now += TICK;
                job.tick(true, false, now, 3_900_000, false)
            })
            .collect::<Vec<_>>();
        assert_eq!(steps[399], JobIdleStep::Rated);
        assert!(!job.is_low());
    }

    #[test]
    fn job_idle_switched_off_while_low_resumes_once() {
        let mut job = JobIdle::new();
        let mut now = 0;
        job_run(&mut job, &mut now, false, 101, 3_500_000);
        assert!(job.is_low());
        now += TICK;
        assert_eq!(
            job.tick(false, false, now, 278_000, true),
            JobIdleStep::Resume {
                gpc_khz: 3_500_000,
                from_low: true,
                churn_off: false
            }
        );
        now += TICK;
        assert_eq!(
            job.tick(false, false, now, 3_500_000, true),
            JobIdleStep::Run { climb: true }
        );
        assert!(!job.is_off());
    }

    #[test]
    fn job_idle_switches_itself_off_on_churn_and_on_a_failed_step() {
        let mut job = JobIdle::new();
        let mut now = 0;
        let mut returns = 0u32;
        let off_at = loop {
            job_run(&mut job, &mut now, false, 5, 3_900_000);
            returns += 1;
            match job_run(&mut job, &mut now, true, 5, 3_188_000)[0] {
                JobIdleStep::Resume {
                    gpc_khz: 3_900_000,
                    from_low: false,
                    churn_off,
                } => {
                    if churn_off {
                        break returns;
                    }
                }
                other => panic!("{other:?}"),
            }
            assert!(returns < 100);
        };
        assert_eq!(off_at, JOB_IDLE_CHURN_RETURNS + 1);
        assert!(now < 30_000_000_000);
        assert!(job.is_off() && !job.is_dropped());
        assert_eq!(
            job_run(&mut job, &mut now, false, 300, 3_900_000),
            vec![JobIdleStep::Run { climb: true }; 300]
        );
        job.start_session();
        assert!(job.is_off());

        let mut job = JobIdle::new();
        let mut now = 0;
        for _ in 0..200 {
            job_run(&mut job, &mut now, false, 5, 3_900_000);
            assert_eq!(
                job_run(&mut job, &mut now, true, 25, 3_188_000)[0],
                JobIdleStep::Resume {
                    gpc_khz: 3_900_000,
                    from_low: false,
                    churn_off: false
                }
            );
        }
        assert!(!job.is_off());

        let mut job = JobIdle::new();
        let mut now = 0;
        job_run(&mut job, &mut now, false, 101, 3_900_000);
        job.step_failed();
        assert!(job.is_off() && !job.is_dropped());
        assert_eq!(
            job_run(&mut job, &mut now, true, 1, 3_900_000),
            [JobIdleStep::Run { climb: true }]
        );

        let mut job = JobIdle::new();
        let mut now = 0;
        job_run(&mut job, &mut now, false, 101, 3_900_000);
        job.abandon();
        assert!(!job.is_off() && !job.is_dropped());
        assert_eq!(
            job_run(&mut job, &mut now, true, 1, 3_900_000),
            [JobIdleStep::Run { climb: true }]
        );
    }
}
