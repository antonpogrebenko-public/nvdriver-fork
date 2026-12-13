//! GP102 PCIe link-speed change through the card's link controller: the GV100 sequence of
//! `gv100_link.rs` ([D] 580.178.04), run only after the GP102 registers read back the same fields
//! ([O] GTX 1080 Ti, 10de:1b06).

use crate::gpu::pcie_bif::{PcieSpeed, NV_XVE_LINK_CONTROL_STATUS, NV_XVE_LINK_CONTROL_STATUS_2};
use crate::gpu::registers::RegisterIo;

pub const XVE_LINK_CAPABILITIES: u32 = 0x0008_8084;
pub const XP_LINK_CONFIG: u32 = 0x0008_c040;
pub const XP_LINK_CAPS: u32 = 0x0008_c1c0;
pub const PEX_RATE_ENABLE: u32 = 0x0002_241c;

const RATE_MASK: u32 = 0x000c_0000;
const DIRECTIVE_MASK: u32 = 0x0000_001f;
const DIRECTIVE_CHANGE_SPEED: u32 = 1;
const RATE_ENABLE_BITS: u32 = 0x81;
const ALL_ONES: u32 = u32::MAX;

pub const MAX_ATTEMPTS: u32 = 3;
pub const DIRECTIVE_POLLS: u32 = 500;
pub const SETTLE_POLLS: u32 = 50;
pub const POLL_US: u32 = 200;
pub const DIRECTIVE_POLLS_GEN3: u32 = 1000;
pub const SETTLE_POLLS_GEN3: u32 = 100;
const EQUALISATION_COMPLETE: u32 = 1 << 17;

#[derive(Clone, Copy)]
struct Waits {
    directive: u32,
    settle: u32,
}

const fn waits_for(target: PcieSpeed) -> Waits {
    match target {
        PcieSpeed::Gen1 | PcieSpeed::Gen2 => Waits {
            directive: DIRECTIVE_POLLS,
            settle: SETTLE_POLLS,
        },
        _ => Waits {
            directive: DIRECTIVE_POLLS_GEN3,
            settle: SETTLE_POLLS_GEN3,
        },
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum Outcome {
    Raised = 1,
    AlreadyAtTarget = 2,
    RaisedWidthChanged = 3,
    #[default]
    RefusedRequest = 10,
    RefusedClamp = 11,
    RefusedCardState = 12,
    RefusedNoPort = 13,
    RefusedRateDisabled = 14,
    RefusedAdvertisedSpeed = 15,
    RefusedRateField = 16,
    RefusedBusy = 17,
    RefusedPortTarget = 18,
    RefusedCardTarget = 19,
    FailedRestored = 20,
    FailedNotRestored = 21,
    CardLost = 22,
    RefusedAspm = 23,
    RefusedNotEqualised = 24,
    FailedEqualisation = 25,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report {
    pub outcome: Outcome,
    pub requested: u32,
    pub target: u32,
    pub before: u32,
    pub before_width: u32,
    pub after: u32,
    pub after_width: u32,
    pub attempts: u32,
    pub port_max: u32,
    pub port_target_before: u32,
    pub port_target_after: u32,
    pub link_config_before: u32,
    pub link_config_after: u32,
    pub link_caps: u32,
    pub rate_enable: u32,
    pub card_target_before: u32,
    pub card_target_after: u32,
    pub aspm: u32,
    pub link_status2_before: u32,
    pub link_status2_after: u32,
}

impl Report {
    fn new(requested: u32) -> Self {
        Self {
            requested,
            ..Self::default()
        }
    }

    fn end(mut self, outcome: Outcome) -> Self {
        self.outcome = outcome;
        self
    }

    pub const fn fields(&self) -> [u32; 20] {
        [
            self.outcome as u32,
            self.requested,
            self.target,
            self.before,
            self.before_width,
            self.after,
            self.after_width,
            self.attempts,
            self.port_max,
            self.port_target_before,
            self.port_target_after,
            self.link_config_before,
            self.link_config_after,
            self.link_caps,
            self.rate_enable,
            self.card_target_before,
            self.card_target_after,
            self.aspm,
            self.link_status2_before,
            self.link_status2_after,
        ]
    }
}

pub trait UpstreamPort {
    fn max_gen(&mut self) -> u32;
    fn target_gen(&mut self) -> u32;
    fn set_target_gen(&mut self, generation: u32) -> i32;
}

const fn rate_bits(speed: PcieSpeed) -> Option<u32> {
    match speed {
        PcieSpeed::Gen1 => Some(0x0008_0000),
        PcieSpeed::Gen2 => Some(0x0004_0000),
        PcieSpeed::Gen3 => Some(0),
        _ => None,
    }
}

const fn rate_limit(config: u32) -> Option<PcieSpeed> {
    match (config & RATE_MASK) >> 18 {
        0 => Some(PcieSpeed::Gen3),
        1 => Some(PcieSpeed::Gen2),
        2 => Some(PcieSpeed::Gen1),
        _ => None,
    }
}

const fn link_speed(status: u32) -> u32 {
    (status >> 16) & 0xf
}

const fn link_width(status: u32) -> u32 {
    (status >> 20) & 0x3f
}

struct Saved {
    port_target: u32,
    port_raised: bool,
    card_target_reg: u32,
    card_raised: bool,
    link_config: u32,
    config_written: bool,
    before: PcieSpeed,
}

pub fn raise_link_speed<R: RegisterIo, P: UpstreamPort>(
    io: &mut R,
    port: &mut P,
    requested: u32,
    device_max: PcieSpeed,
    mut delay_us: impl FnMut(u32),
) -> Report {
    let mut report = Report::new(requested);
    let Some(wanted) = PcieSpeed::from_u32(requested).filter(|speed| *speed >= PcieSpeed::Gen2)
    else {
        return report.end(Outcome::RefusedRequest);
    };

    let (Ok(status), Ok(link_caps_std), Ok(card_target_reg), Ok(config), Ok(caps), Ok(enable)) = (
        io.read32(NV_XVE_LINK_CONTROL_STATUS),
        io.read32(XVE_LINK_CAPABILITIES),
        io.read32(NV_XVE_LINK_CONTROL_STATUS_2),
        io.read32(XP_LINK_CONFIG),
        io.read32(XP_LINK_CAPS),
        io.read32(PEX_RATE_ENABLE),
    ) else {
        return report.end(Outcome::RefusedCardState);
    };
    report.before = link_speed(status);
    report.before_width = link_width(status);
    report.after = report.before;
    report.after_width = report.before_width;
    report.link_config_before = config;
    report.link_config_after = config;
    report.link_caps = caps;
    report.rate_enable = enable;
    report.card_target_before = card_target_reg & 0xf;
    report.card_target_after = report.card_target_before;
    report.aspm = status & 0x3;
    report.link_status2_before = (card_target_reg >> 16) & 0x1f;
    report.link_status2_after = report.link_status2_before;
    report.port_max = port.max_gen();
    report.port_target_before = port.target_gen();
    report.port_target_after = report.port_target_before;

    let before = match PcieSpeed::from_u32(report.before) {
        Some(speed) if speed <= PcieSpeed::Gen3 => speed,
        _ => return report.end(Outcome::RefusedCardState),
    };
    let standard_max = match PcieSpeed::from_u32(link_caps_std & 0xf) {
        Some(speed) => speed,
        None => return report.end(Outcome::RefusedCardState),
    };
    if [status, link_caps_std, card_target_reg, config, caps, enable].contains(&ALL_ONES)
        || report.before_width == 0
    {
        return report.end(Outcome::RefusedCardState);
    }
    let (Some(port_max), Some(_)) = (
        PcieSpeed::from_u32(report.port_max),
        PcieSpeed::from_u32(report.port_target_before),
    ) else {
        return report.end(Outcome::RefusedNoPort);
    };
    let board_max = match (caps >> 20) & 0xf {
        0 => PcieSpeed::Gen3,
        1 => PcieSpeed::Gen2,
        _ => PcieSpeed::Gen1,
    };
    let target = wanted
        .min(device_max)
        .min(PcieSpeed::Gen3)
        .min(standard_max)
        .min(board_max)
        .min(port_max);
    report.target = target as u32;
    if target < PcieSpeed::Gen2 {
        return report.end(Outcome::RefusedClamp);
    }
    if before >= target {
        return report.end(Outcome::AlreadyAtTarget);
    }
    if report.aspm != 0 {
        return report.end(Outcome::RefusedAspm);
    }
    if enable & RATE_ENABLE_BITS != RATE_ENABLE_BITS {
        return report.end(Outcome::RefusedRateDisabled);
    }
    let advertised = (caps >> 16) & 0xf;
    if !(2..=3).contains(&advertised) || advertised < target as u32 {
        return report.end(Outcome::RefusedAdvertisedSpeed);
    }
    match rate_limit(config) {
        Some(limit) if limit >= before => {}
        _ => return report.end(Outcome::RefusedRateField),
    }
    let Some(target_bits) = rate_bits(target) else {
        return report.end(Outcome::RefusedClamp);
    };
    if target >= PcieSpeed::Gen3 && card_target_reg & EQUALISATION_COMPLETE == 0 {
        return report.end(Outcome::RefusedNotEqualised);
    }
    let waits = waits_for(target);
    let mut idle = config;
    let mut polls = 0;
    while idle == ALL_ONES || idle & DIRECTIVE_MASK != 0 {
        if polls == waits.directive {
            return report.end(Outcome::RefusedBusy);
        }
        polls += 1;
        delay_us(POLL_US);
        idle = match io.read32(XP_LINK_CONFIG) {
            Ok(value) => value,
            Err(_) => return report.end(Outcome::RefusedCardState),
        };
    }
    if rate_limit(idle) != rate_limit(config) {
        return report.end(Outcome::RefusedRateField);
    }

    let mut saved = Saved {
        port_target: report.port_target_before,
        port_raised: false,
        card_target_reg,
        card_raised: false,
        link_config: idle,
        config_written: false,
        before,
    };
    if report.port_target_before < target as u32 {
        saved.port_raised = true;
        let rc = port.set_target_gen(target as u32);
        if rc != 0 || port.target_gen() != target as u32 {
            restore(io, port, &saved, &mut report, waits, &mut delay_us);
            return report.end(Outcome::RefusedPortTarget);
        }
        report.port_target_after = target as u32;
    }
    if report.card_target_before < target as u32 {
        saved.card_raised = true;
        let raised = (card_target_reg & 0xfff0) | target as u32;
        let taken = io
            .write32(NV_XVE_LINK_CONTROL_STATUS_2, raised)
            .and_then(|()| io.read32(NV_XVE_LINK_CONTROL_STATUS_2));
        if !matches!(taken, Ok(value) if value & 0xf == target as u32) {
            restore(io, port, &saved, &mut report, waits, &mut delay_us);
            return report.end(Outcome::RefusedCardTarget);
        }
        report.card_target_after = target as u32;
    }
    let configured = (idle & !RATE_MASK) | target_bits;
    saved.config_written = true;
    let taken = io
        .write32(XP_LINK_CONFIG, configured)
        .and_then(|()| io.read32(XP_LINK_CONFIG));
    if !matches!(taken, Ok(value) if value != ALL_ONES && value & RATE_MASK == target_bits) {
        restore(io, port, &saved, &mut report, waits, &mut delay_us);
        return report.end(Outcome::RefusedCardTarget);
    }

    let mut reached = false;
    while report.attempts < MAX_ATTEMPTS && !reached {
        report.attempts += 1;
        match directive(io, configured, target, waits, &mut delay_us) {
            Directive::Speed(status) => {
                report.after = link_speed(status);
                report.after_width = link_width(status);
                reached = report.after == target as u32;
            }
            Directive::Pending => break,
            Directive::Lost => {
                if saved.port_raised {
                    let _ = port.set_target_gen(saved.port_target);
                    report.port_target_after = port.target_gen();
                }
                report.after = 0;
                report.after_width = 0;
                report.link_config_after = ALL_ONES;
                return report.end(Outcome::CardLost);
            }
        }
    }
    if reached {
        let status2 = io.read32(NV_XVE_LINK_CONTROL_STATUS_2).unwrap_or(0);
        report.link_status2_after = (status2 >> 16) & 0x1f;
        if target >= PcieSpeed::Gen3 && status2 & EQUALISATION_COMPLETE == 0 {
            let restored = restore(io, port, &saved, &mut report, waits, &mut delay_us);
            return report.end(if restored {
                Outcome::FailedEqualisation
            } else {
                Outcome::FailedNotRestored
            });
        }
        report.link_config_after = io.read32(XP_LINK_CONFIG).unwrap_or(ALL_ONES);
        return if report.after_width == report.before_width {
            report.end(Outcome::Raised)
        } else {
            report.end(Outcome::RaisedWidthChanged)
        };
    }
    let restored = restore(io, port, &saved, &mut report, waits, &mut delay_us);
    report.end(if restored {
        Outcome::FailedRestored
    } else {
        Outcome::FailedNotRestored
    })
}

enum Directive {
    Speed(u32),
    Pending,
    Lost,
}

fn directive<R: RegisterIo>(
    io: &mut R,
    configured: u32,
    target: PcieSpeed,
    waits: Waits,
    delay_us: &mut impl FnMut(u32),
) -> Directive {
    if io
        .write32(
            XP_LINK_CONFIG,
            (configured & !DIRECTIVE_MASK) | DIRECTIVE_CHANGE_SPEED,
        )
        .is_err()
    {
        return Directive::Lost;
    }
    let mut cleared = false;
    for _ in 0..waits.directive {
        delay_us(POLL_US);
        if matches!(io.read32(XP_LINK_CONFIG), Ok(value) if value != ALL_ONES && value & DIRECTIVE_MASK == 0)
        {
            cleared = true;
            break;
        }
    }
    let mut last = None;
    for _ in 0..waits.settle {
        match io.read32(NV_XVE_LINK_CONTROL_STATUS) {
            Ok(status) if status != ALL_ONES => {
                last = Some(status);
                if !cleared || link_speed(status) == target as u32 {
                    break;
                }
            }
            _ => last = None,
        }
        delay_us(POLL_US);
    }
    match last {
        Some(status) if cleared => Directive::Speed(status),
        Some(_) => Directive::Pending,
        None => Directive::Lost,
    }
}

fn restore<R: RegisterIo, P: UpstreamPort>(
    io: &mut R,
    port: &mut P,
    saved: &Saved,
    report: &mut Report,
    waits: Waits,
    delay_us: &mut impl FnMut(u32),
) -> bool {
    let mut confirmed = true;
    if saved.config_written {
        let moved = matches!(
            io.read32(NV_XVE_LINK_CONTROL_STATUS),
            Ok(status) if status != ALL_ONES && link_speed(status) != saved.before as u32
        );
        if moved {
            if let Some(bits) = rate_bits(saved.before) {
                let back = (saved.link_config & !RATE_MASK) | bits;
                if io.write32(XP_LINK_CONFIG, back).is_ok() {
                    let _ = directive(io, back, saved.before, waits, delay_us);
                }
            }
        }
        for _ in 0..waits.directive {
            if matches!(io.read32(XP_LINK_CONFIG), Ok(value) if value != ALL_ONES && value & DIRECTIVE_MASK == 0)
            {
                break;
            }
            delay_us(POLL_US);
        }
        let old = saved.link_config & !DIRECTIVE_MASK;
        let written = io
            .write32(XP_LINK_CONFIG, old)
            .and_then(|()| io.read32(XP_LINK_CONFIG));
        report.link_config_after = written.unwrap_or(ALL_ONES);
        confirmed &= matches!(written, Ok(value) if value & RATE_MASK == old & RATE_MASK);
    }
    if saved.card_raised {
        let written = io
            .write32(NV_XVE_LINK_CONTROL_STATUS_2, saved.card_target_reg & 0xffff)
            .and_then(|()| io.read32(NV_XVE_LINK_CONTROL_STATUS_2));
        report.card_target_after = written.map(|value| value & 0xf).unwrap_or(0);
        confirmed &= report.card_target_after == saved.card_target_reg & 0xf;
    }
    if saved.port_raised {
        let rc = port.set_target_gen(saved.port_target);
        report.port_target_after = port.target_gen();
        confirmed &= rc == 0 && report.port_target_after == saved.port_target;
    }
    match io.read32(NV_XVE_LINK_CONTROL_STATUS) {
        Ok(status) if status != ALL_ONES => {
            report.after = link_speed(status);
            report.after_width = link_width(status);
            confirmed &= report.after == saved.before as u32;
            if let Ok(status2) = io.read32(NV_XVE_LINK_CONTROL_STATUS_2) {
                report.link_status2_after = (status2 >> 16) & 0x1f;
            }
        }
        _ => {
            report.after = 0;
            report.after_width = 0;
            confirmed = false;
        }
    }
    confirmed
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use nv_rs_abi::NvStatus;
    use std::vec;
    use std::vec::Vec;

    struct Card {
        speed: u32,
        width: u32,
        link_caps_std: u32,
        card_target: u32,
        config: u32,
        caps: u32,
        enable: u32,
        port_max: u32,
        port_target: u32,
        pending_reads: u32,
        pending: u32,
        stuck: bool,
        lose_on_directive: bool,
        lost: bool,
        width_after: Option<u32>,
        port_refuses: bool,
        card_writes: Vec<(u32, u32)>,
        port_writes: Vec<u32>,
        fail_read_of: Option<u32>,
        aspm: u32,
        lose_equalisation: bool,
    }

    impl Card {
        fn idle_gen1() -> Self {
            Self {
                speed: 1,
                width: 16,
                link_caps_std: 0x0043_5103,
                card_target: 0x001f_0003,
                config: 0x8008_5800,
                caps: 0x0003_0036,
                enable: 0x81,
                port_max: 3,
                port_target: 3,
                pending_reads: 2,
                pending: 0,
                stuck: false,
                lose_on_directive: false,
                lost: false,
                width_after: None,
                port_refuses: false,
                card_writes: Vec::new(),
                port_writes: Vec::new(),
                fail_read_of: None,
                aspm: 0,
                lose_equalisation: false,
            }
        }

        fn train(&mut self) {
            if self.stuck {
                return;
            }
            let limit = match (self.config & RATE_MASK) >> 18 {
                0 => 3,
                1 => 2,
                _ => 1,
            };
            self.speed = limit.min((self.caps >> 16) & 0xf).min(self.port_target);
            if let Some(width) = self.width_after {
                self.width = width;
            }
            if self.lose_equalisation && self.speed == 3 {
                self.card_target &= 0x0001_ffff;
            }
        }
    }

    impl RegisterIo for Card {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            if self.fail_read_of == Some(offset) {
                return Err(NvStatus(0x56));
            }
            if self.lost {
                return Ok(ALL_ONES);
            }
            Ok(match offset {
                NV_XVE_LINK_CONTROL_STATUS => (self.width << 20) | (self.speed << 16) | self.aspm,
                XVE_LINK_CAPABILITIES => self.link_caps_std,
                NV_XVE_LINK_CONTROL_STATUS_2 => self.card_target,
                XP_LINK_CONFIG => {
                    if self.pending > 0 {
                        self.pending -= 1;
                        if self.pending == 0 {
                            self.config &= !DIRECTIVE_MASK;
                            self.train();
                        }
                    }
                    self.config
                }
                XP_LINK_CAPS => self.caps,
                PEX_RATE_ENABLE => self.enable,
                _ => 0,
            })
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.card_writes.push((offset, value));
            match offset {
                NV_XVE_LINK_CONTROL_STATUS_2 => {
                    self.card_target = (self.card_target & 0xffff_0000) | (value & 0xffff)
                }
                XP_LINK_CONFIG => {
                    self.config = value;
                    if value & DIRECTIVE_MASK != 0 {
                        if self.lose_on_directive {
                            self.lost = true;
                        }
                        self.pending = self.pending_reads;
                    }
                }
                other => panic!("unexpected write to {other:#x}"),
            }
            Ok(())
        }
    }

    struct Port<'a>(&'a core::cell::RefCell<Card>);
    struct Io<'a>(&'a core::cell::RefCell<Card>);

    impl UpstreamPort for Port<'_> {
        fn max_gen(&mut self) -> u32 {
            self.0.borrow().port_max
        }
        fn target_gen(&mut self) -> u32 {
            self.0.borrow().port_target
        }
        fn set_target_gen(&mut self, generation: u32) -> i32 {
            let mut card = self.0.borrow_mut();
            card.port_writes.push(generation);
            if card.port_refuses {
                return -22;
            }
            card.port_target = generation;
            0
        }
    }

    impl RegisterIo for Io<'_> {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            self.0.borrow_mut().read32(offset)
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.0.borrow_mut().write32(offset, value)
        }
    }

    fn run(card: Card, requested: u32) -> (Report, Card, u32) {
        let cell = core::cell::RefCell::new(card);
        let mut waited = 0u32;
        let report = raise_link_speed(
            &mut Io(&cell),
            &mut Port(&cell),
            requested,
            PcieSpeed::Gen3,
            |us| waited += us,
        );
        (report, cell.into_inner(), waited)
    }

    #[test]
    fn gen2_request_raises_a_gen1_link_and_reports_before_and_after() {
        let (report, card, _) = run(Card::idle_gen1(), 2);
        assert_eq!(report.outcome, Outcome::Raised);
        assert_eq!(
            (report.requested, report.target, report.before, report.after),
            (2, 2, 1, 2)
        );
        assert_eq!((report.before_width, report.after_width), (16, 16));
        assert_eq!(report.attempts, 1);
        assert_eq!(
            card.card_writes,
            vec![(XP_LINK_CONFIG, 0x8004_5800), (XP_LINK_CONFIG, 0x8004_5801)]
        );
        assert!(card.port_writes.is_empty());
        assert_eq!(report.link_config_before, 0x8008_5800);
        assert_eq!(report.link_config_after, 0x8004_5800);
        assert_eq!(card.speed, 2);
    }

    #[test]
    fn the_same_mechanism_reaches_gen3_and_keeps_other_config_bits() {
        let mut card = Card::idle_gen1();
        card.config = 0x0058_0000;
        let (report, card, _) = run(card, 3);
        assert_eq!(report.outcome, Outcome::Raised);
        assert_eq!((report.target, report.after), (3, 3));
        assert_eq!(
            card.card_writes,
            vec![(XP_LINK_CONFIG, 0x0050_0000), (XP_LINK_CONFIG, 0x0050_0001)]
        );
    }

    #[test]
    fn low_port_and_card_targets_are_raised_first() {
        let mut card = Card::idle_gen1();
        card.port_target = 1;
        card.card_target = 0x0001_0001;
        let (report, card, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::Raised);
        assert_eq!(card.port_writes, vec![2]);
        assert_eq!(
            card.card_writes[0],
            (NV_XVE_LINK_CONTROL_STATUS_2, 0x0000_0002)
        );
        assert_eq!(
            (report.port_target_before, report.port_target_after),
            (1, 2)
        );
        assert_eq!(
            (report.card_target_before, report.card_target_after),
            (1, 2)
        );
    }

    #[test]
    fn request_is_clamped_to_the_port_and_to_the_board() {
        let mut card = Card::idle_gen1();
        card.port_max = 2;
        let (report, _, _) = run(card, 3);
        assert_eq!((report.outcome, report.target), (Outcome::Raised, 2));

        let mut card = Card::idle_gen1();
        card.caps = 0x0013_0004;
        let (report, _, _) = run(card, 3);
        assert_eq!((report.outcome, report.target), (Outcome::Raised, 2));

        let (report, _, _) = run(Card::idle_gen1(), 5);
        assert_eq!((report.outcome, report.target), (Outcome::Raised, 3));
    }

    fn assert_untouched(card: &Card) {
        assert!(card.card_writes.is_empty(), "{:x?}", card.card_writes);
        assert!(card.port_writes.is_empty());
        assert_eq!(card.speed, 1);
    }

    #[test]
    fn invalid_requests_write_nothing() {
        for requested in [0, 1, 6, 258, u32::MAX] {
            let (report, card, _) = run(Card::idle_gen1(), requested);
            assert_eq!(report.outcome, Outcome::RefusedRequest, "{requested}");
            assert_eq!(report.requested, requested);
            assert_untouched(&card);
        }
    }

    #[test]
    fn a_link_already_at_the_target_is_left_alone() {
        let mut card = Card::idle_gen1();
        card.speed = 2;
        card.config = 0x0004_0000;
        let (report, card, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::AlreadyAtTarget);
        assert_eq!((report.before, report.after), (2, 2));
        assert!(card.card_writes.is_empty() && card.port_writes.is_empty());
    }

    #[test]
    fn every_refusal_before_the_first_write_leaves_the_card_and_port_untouched() {
        let cases: [(fn(&mut Card), Outcome); 14] = [
            (|c| c.port_max = 1, Outcome::RefusedClamp),
            (|c| c.link_caps_std = 0x0043_5101, Outcome::RefusedClamp),
            (|c| c.caps = 0x0023_0004, Outcome::RefusedClamp),
            (|c| c.port_max = 0, Outcome::RefusedNoPort),
            (|c| c.port_target = 0, Outcome::RefusedNoPort),
            (|c| c.aspm = 1, Outcome::RefusedAspm),
            (|c| c.aspm = 2, Outcome::RefusedAspm),
            (|c| c.enable = 0x80, Outcome::RefusedRateDisabled),
            (|c| c.enable = 0x01, Outcome::RefusedRateDisabled),
            (|c| c.caps = 0x0001_0004, Outcome::RefusedAdvertisedSpeed),
            (|c| c.caps = 0x0000_0004, Outcome::RefusedAdvertisedSpeed),
            (|c| c.config = 0x000c_0000, Outcome::RefusedRateField),
            (|c| c.width = 0, Outcome::RefusedCardState),
            (|c| c.link_caps_std = 0, Outcome::RefusedCardState),
        ];
        for (index, (change, outcome)) in cases.into_iter().enumerate() {
            let mut card = Card::idle_gen1();
            change(&mut card);
            let (report, card, _) = run(card, 2);
            assert_eq!(report.outcome, outcome, "case {index}");
            assert_untouched(&card);
        }
    }

    #[test]
    fn a_rate_field_below_the_running_speed_is_refused() {
        let mut card = Card::idle_gen1();
        card.speed = 2;
        let (report, card, _) = run(card, 3);
        assert_eq!(report.outcome, Outcome::RefusedRateField);
        assert!(card.card_writes.is_empty() && card.port_writes.is_empty());
    }

    #[test]
    fn unreadable_or_absent_card_is_refused_without_a_write() {
        for offset in [
            NV_XVE_LINK_CONTROL_STATUS,
            XVE_LINK_CAPABILITIES,
            NV_XVE_LINK_CONTROL_STATUS_2,
            XP_LINK_CONFIG,
            XP_LINK_CAPS,
            PEX_RATE_ENABLE,
        ] {
            let mut card = Card::idle_gen1();
            card.fail_read_of = Some(offset);
            let (report, card, _) = run(card, 2);
            assert_eq!(report.outcome, Outcome::RefusedCardState, "{offset:#x}");
            assert_untouched(&card);
        }
        let mut card = Card::idle_gen1();
        card.lost = true;
        let (report, card, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::RefusedCardState);
        assert!(card.card_writes.is_empty() && card.port_writes.is_empty());
    }

    #[test]
    fn a_directive_that_never_clears_is_refused_after_a_bounded_wait() {
        let mut card = Card::idle_gen1();
        card.config |= 1;
        let (report, card, waited) = run(card, 2);
        assert_eq!(report.outcome, Outcome::RefusedBusy);
        assert_untouched(&card);
        assert_eq!(waited, DIRECTIVE_POLLS * POLL_US);
    }

    #[test]
    fn a_link_that_does_not_change_is_restored_and_the_wait_is_bounded() {
        let mut card = Card::idle_gen1();
        card.stuck = true;
        card.port_target = 1;
        card.card_target = 0x0001_0001;
        let (report, card, waited) = run(card, 2);
        assert_eq!(report.outcome, Outcome::FailedRestored);
        assert_eq!(report.attempts, MAX_ATTEMPTS);
        assert_eq!((report.before, report.after), (1, 1));
        assert_eq!(card.config, 0x8008_5800);
        assert_eq!(card.card_target, 0x0001_0001);
        assert_eq!(card.port_target, 1);
        assert_eq!(card.port_writes, vec![2, 1]);
        assert_eq!(report.link_config_after, 0x8008_5800);
        assert_eq!((report.port_target_after, report.card_target_after), (1, 1));
        let worst = (MAX_ATTEMPTS + 2) * (DIRECTIVE_POLLS + SETTLE_POLLS) * POLL_US;
        assert!(waited <= worst, "{waited}");
    }

    #[test]
    fn a_directive_the_card_never_finishes_is_not_repeated() {
        let mut card = Card::idle_gen1();
        card.pending_reads = u32::MAX;
        let (report, card, waited) = run(card, 2);
        assert_eq!(report.outcome, Outcome::FailedRestored);
        assert_eq!(report.attempts, 1);
        let directives = card
            .card_writes
            .iter()
            .filter(|(offset, value)| *offset == XP_LINK_CONFIG && value & DIRECTIVE_MASK != 0)
            .count();
        assert_eq!(directives, 1);
        assert_eq!(
            card.card_writes.last(),
            Some(&(XP_LINK_CONFIG, 0x8008_5800))
        );
        assert_eq!(card.speed, 1);
        assert!(waited <= 2 * (DIRECTIVE_POLLS + SETTLE_POLLS) * POLL_US);
    }

    #[test]
    fn a_link_that_lands_between_is_directed_back_before_the_old_limit_returns() {
        let mut card = Card::idle_gen1();
        card.port_target = 2;
        let cell = core::cell::RefCell::new(card);
        struct HalfPort;
        impl UpstreamPort for HalfPort {
            fn max_gen(&mut self) -> u32 {
                3
            }
            fn target_gen(&mut self) -> u32 {
                3
            }
            fn set_target_gen(&mut self, _: u32) -> i32 {
                0
            }
        }
        let report = raise_link_speed(&mut Io(&cell), &mut HalfPort, 3, PcieSpeed::Gen3, |_| {});
        let card = cell.into_inner();
        assert_eq!(report.outcome, Outcome::FailedRestored);
        assert_eq!((report.before, report.after), (1, 1));
        assert_eq!(card.speed, 1);
        assert_eq!(card.config, 0x8008_5800);
    }

    #[test]
    fn a_port_that_refuses_its_target_stops_before_any_card_write() {
        let mut card = Card::idle_gen1();
        card.port_target = 1;
        card.port_refuses = true;
        let (report, card, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::RefusedPortTarget);
        assert!(card.card_writes.is_empty());
        assert_eq!(card.port_target, 1);
        assert_eq!(card.speed, 1);
    }

    #[test]
    fn a_card_that_stops_answering_gets_no_more_writes_and_the_port_is_put_back() {
        let mut card = Card::idle_gen1();
        card.port_target = 1;
        card.lose_on_directive = true;
        let (report, card, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::CardLost);
        assert_eq!(report.attempts, 1);
        assert_eq!(report.after, 0);
        assert_eq!(
            card.card_writes,
            vec![(XP_LINK_CONFIG, 0x8004_5800), (XP_LINK_CONFIG, 0x8004_5801)]
        );
        assert_eq!(card.port_writes, vec![2, 1]);
        assert_eq!(report.port_target_after, 1);
    }

    #[test]
    fn a_rate_field_the_card_does_not_take_is_put_back_without_a_directive() {
        struct Sticky(Card);
        impl RegisterIo for Sticky {
            fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
                self.0.read32(offset)
            }
            fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
                let value = if offset == XP_LINK_CONFIG {
                    (value & !RATE_MASK) | 0x0008_0000
                } else {
                    value
                };
                self.0.write32(offset, value)
            }
        }
        struct FixedPort;
        impl UpstreamPort for FixedPort {
            fn max_gen(&mut self) -> u32 {
                3
            }
            fn target_gen(&mut self) -> u32 {
                3
            }
            fn set_target_gen(&mut self, _: u32) -> i32 {
                panic!("the port is already at the target")
            }
        }
        let mut io = Sticky(Card::idle_gen1());
        let report = raise_link_speed(&mut io, &mut FixedPort, 2, PcieSpeed::Gen3, |_| {});
        assert_eq!(report.outcome, Outcome::RefusedCardTarget);
        assert_eq!(report.attempts, 0);
        assert!(io
            .0
            .card_writes
            .iter()
            .all(|(_, value)| value & DIRECTIVE_MASK == 0));
        assert_eq!(io.0.speed, 1);
    }

    #[test]
    fn gen3_on_the_measured_card_makes_the_change_nvidias_driver_makes() {
        let (report, card, _) = run(Card::idle_gen1(), 3);
        assert_eq!(report.outcome, Outcome::Raised);
        assert_eq!((report.target, report.before, report.after), (3, 1, 3));
        assert_eq!(
            card.card_writes,
            vec![(XP_LINK_CONFIG, 0x8000_5800), (XP_LINK_CONFIG, 0x8000_5801)]
        );
        assert!(card.port_writes.is_empty());
        assert_eq!(report.link_config_after, 0x8000_5800);
        assert_eq!(
            (report.link_status2_before, report.link_status2_after),
            (0x1f, 0x1f)
        );
    }

    #[test]
    fn gen3_is_refused_on_a_link_that_was_never_equalised_but_gen2_is_not() {
        let mut card = Card::idle_gen1();
        card.card_target = 0x0001_0003;
        let (report, card, _) = run(card, 3);
        assert_eq!(report.outcome, Outcome::RefusedNotEqualised);
        assert_eq!(report.link_status2_before, 0x01);
        assert_untouched(&card);

        let mut card = Card::idle_gen1();
        card.card_target = 0x0001_0003;
        let (report, _, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::Raised);
    }

    #[test]
    fn gen3_that_loses_its_equalisation_is_directed_back() {
        let mut card = Card::idle_gen1();
        card.lose_equalisation = true;
        let (report, card, _) = run(card, 3);
        assert_eq!(report.outcome, Outcome::FailedEqualisation);
        assert_eq!((report.before, report.after), (1, 1));
        assert_eq!(card.speed, 1);
        assert_eq!(card.config, 0x8008_5800);
        assert_eq!(report.link_status2_after, 0x01);
        assert_eq!(
            card.card_writes,
            vec![
                (XP_LINK_CONFIG, 0x8000_5800),
                (XP_LINK_CONFIG, 0x8000_5801),
                (XP_LINK_CONFIG, 0x8008_5800),
                (XP_LINK_CONFIG, 0x8008_5801),
                (XP_LINK_CONFIG, 0x8008_5800),
            ]
        );
    }

    #[test]
    fn gen3_waits_longer_and_stays_bounded() {
        let mut card = Card::idle_gen1();
        card.stuck = true;
        card.pending_reads = DIRECTIVE_POLLS + 100;
        let (report, _, waited) = run(card, 3);
        assert_eq!(report.outcome, Outcome::FailedRestored);
        assert_eq!(report.attempts, MAX_ATTEMPTS);
        let worst = (MAX_ATTEMPTS + 2) * (DIRECTIVE_POLLS_GEN3 + SETTLE_POLLS_GEN3) * POLL_US;
        assert!(waited <= worst, "{waited}");
    }

    #[test]
    fn a_changed_lane_count_is_reported() {
        let mut card = Card::idle_gen1();
        card.width_after = Some(8);
        let (report, _, _) = run(card, 2);
        assert_eq!(report.outcome, Outcome::RaisedWidthChanged);
        assert_eq!((report.before_width, report.after_width), (16, 8));
    }

    #[test]
    fn report_fields_keep_the_order_the_log_line_prints() {
        let (report, _, _) = run(Card::idle_gen1(), 2);
        assert_eq!(
            report.fields(),
            [
                1,
                2,
                2,
                1,
                16,
                2,
                16,
                1,
                3,
                3,
                3,
                0x8008_5800,
                0x8004_5800,
                0x0003_0036,
                0x81,
                3,
                3,
                0,
                0x1f,
                0x1f
            ]
        );
    }
}
