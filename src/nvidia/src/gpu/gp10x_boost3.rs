//! GP102 (GTX 1080 Ti) GPU Boost 3.0 VBIOS parsing, PMU RPC builders, VF ladder,
//! and power/thermal-bounded boost governor (`gp10x_boost3`).
//!
//! Evidence classes:
//! - Open source:
//!   - Linux v6.8 / v7.3 Nouveau (MIT): `nvkm/subdev/bios/{extdev,i2c,iccsense}.c`
//!     (DCB 4.1 I2C port mapping, EXTDEV v4.0 INA3221 `0x4e`, ICCSENSE v2.0)
//!   - `NVIDIA/open-gpu-doc` `BIOS-Information-Table.html`: BIT `P` v2 pointers
//!     `+0x28` (Power Sensors), `+0x2c` (Power Policy), `+0x50` (Thermal Policy),
//!     `+0x68` (Voltage Rail)
//! - Original-driver mmiotrace observation (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt`,
//!   NVIDIA 580.178.04 on GP102 `10de:1b06`, VBIOS `86.02.39.00.90`; no NVIDIA binary was
//!   disassembled or decompiled):
//!   - `CLK_01` `dom[0]+0x24 = 0x000251c0` (+152,000 kHz GPC2CLK factory offset from BIT `P` +0x98)
//!   - `CLK_LOAD` (`unit 0x0d fn 0x0a`) `sub=4, a1=0x4` (FLL LUT load, L800878)
//!   - `PERF` `VFE_EQU_MONITOR_SET` (`unit 0x13 fn 0x0d`, 0x214B, L808915-L809173)
//!   - `PERF` `VFE_EQU_MONITOR_GET` (`unit 0x13 fn 0x0e`, 0x54B, L809356-L809692;
//!     slot 0 returns `0x00104ece` = 1,068,750 uV for `VoltRail[0].rel_vfe` = eq 0)
//!   - `PMGR_2A` / `PMGR_27` (L753760-L759629): INA3221 at port 2, 7-bit addr `0x40`,
//!     3 channels at `0x0500` UFXP8.8 = 5.0 mOhm each
//!   - Live stock 580.178.04 `nvidia-smi` observation on `cha0tikbench`: Max Clocks 1987 MHz SM
//!     (3974 MHz GPC2CLK), 1961 MHz light compute, 1936-1949 MHz warm FMA, 1847-1911 MHz at
//!     250 W TDP (`llama-bench`), 1683-1721 MHz at 250 W TDP (4096x4096 SGEMM), 84 C target temp.

use super::{
    chip_arch::BootId,
    gp107_clock_domains::ClockDomains,
    gp107_clock_fll::{self, LUT_POINTS},
    gp107_clock_points::evaluated_point,
    gp107_clock_programs::ClockPrograms,
    gp107_clock_pstate::ClockPstates,
    gp107_clock_transition::{
        slave_frequency, FllClocks, LogicRail, OperatingPoint, GPC2CLK, SYS2CLK, XBAR2CLK,
    },
    gp107_voltage,
    gp10x_mclk_p0::PCI_ID_GTX_1080_TI,
    rom_bit,
};
use crate::le;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use nv_rs_abi::NvStatus;

pub const UNIT_CLK: u8 = 0x0d;
pub const FUNC_CLK_LOAD: u8 = 0x0a;
pub const CLK_LOAD_RPC_BYTES: usize = 0x20;

pub const UNIT_PERF: u8 = 0x13;
pub const FUNC_VFE_MONITOR_SET: u8 = 0x0d;
pub const FUNC_VFE_MONITOR_GET: u8 = 0x0e;
pub const VFE_MONITOR_SET_BYTES: usize = 0x214;
pub const VFE_MONITOR_GET_BYTES: usize = 0x54;
const VFE_OUTPUT_TYPE_VOLT_UV: u8 = 0x02;

/// GP102 PMU `PMGR` (`unit 0x18`) BOARDOBJGRP constants for INA3221 power telemetry.
/// Observed verbatim in stock 580.178.04 mmiotrace (L754551, L759629, L761790,
/// L871022, L1053701, L1108993). Required on GP102 because `NV_PMGR_I2C2_PRIV_LEVEL_MASK`
/// (`0x0000d7a8 = 0xcf`) restricts I2C port 2 writes to the signed LS PMU falcon.
pub const UNIT_PMGR: u8 = 0x18;
pub const FUNC_PMGR_LOAD: u8 = 0x02;
pub const FUNC_PMGR_UNLOAD: u8 = 0x03;
pub const PMGR_RPC_BYTES: usize = 0x14;

pub const PMGR_CLASS_I2C_DEVICE: u8 = 0x2a;
pub const PMGR_I2C_DEVICE_OFFSET: u32 = 0x01_b6e0;
pub const PMGR_I2C_DEVICE_BYTES: usize = 0x0610;
pub const PMGR_I2C_DEVICE_SCRATCH: usize = 0x10;

pub const PMGR_CLASS_PWR_DEVICE: u8 = 0x27;
pub const PMGR_PWR_DEVICE_OFFSET: u32 = 0x01_32b0;
pub const PMGR_PWR_DEVICE_BYTES: usize = 0x7e20;
pub const PMGR_PWR_DEVICE_SCRATCH: usize = 0x03f0;

pub const PMGR_CLASS_PWR_CHANNEL: u8 = 0x28;
pub const PMGR_PWR_CHANNEL_OFFSET: u32 = 0x02_03b0;
pub const PMGR_PWR_CHANNEL_BYTES: usize = 0x3240;
pub const PMGR_PWR_CHANNEL_SCRATCH: usize = 0x0150;

pub const PMGR_PWR_CHANNEL_STATUS_OFFSET: u32 = 0x03_8690;
pub const PMGR_PWR_CHANNEL_STATUS_BYTES: usize = 0x0e20;
pub const PMGR_PWR_CHANNEL_STATUS_SCRATCH: usize = 0x60;

/// Hard ceiling matching stock `VoltRail[0].rel_vfe` (VBIOS `eq[0]` upper clamp,
/// observed in mmiotrace L809692 as `0x00104ece` = 1,068,750 uV).
pub const MAX_BOOST3_VOLTAGE_UV: u32 = 1_068_750;
/// Highest allowed user voltage ceiling in whole millivolts (`<= MAX_BOOST3_VOLTAGE_UV`).
pub const MAX_BOOST3_VOLTAGE_MV: u32 = MAX_BOOST3_VOLTAGE_UV / 1000;
pub const MIN_BOOST3_VREL_UV: u32 = 900_000;
/// Hard ceiling matching stock `nvidia-smi` Max Clocks (1987 MHz SM = 3974 MHz GPC2CLK).
pub const MAX_BOOST3_GPC2_MHZ: u16 = 3_974;
pub const MIN_SUBRATED_GPC2_MHZ: u16 = 1_013;
pub const MAX_FACTORY_DELTA_KHZ: i32 = 200_000;

pub const MIN_POWER_LIMIT_MW: u32 = 125_000;
pub const MAX_RATED_POWER_MW: u32 = 250_000;
pub const MAX_POWER_LIMIT_MW: u32 = 350_000;
pub const DEFAULT_THERMAL_TARGET_C: u32 = 84;
pub const MIN_THERMAL_TARGET_C: u32 = 65;
/// Lowest allowed user-specified thermal target override (`gp10x_thermal_target_c`).
pub const MIN_USER_THERMAL_TARGET_C: u32 = 60;

/// Governor tick cadence while Boost 3.0 is active (matches VBIOS VFE 200 ms poll period).
pub const BOOST3_TICK_INTERVAL_NS: u64 = 200_000_000;
/// Periodic PMU VFE `V_rel(T)` + VF curve refresh interval.
pub const BOOST3_CURVE_REFRESH_NS: u64 = 1_000_000_000;
/// Consecutive telemetry/RPC failures before latching at rated for the rest of the context.
pub const BOOST3_MAX_CONSECUTIVE_FAILURES: u32 = 3;
/// Total telemetry/RPC failures in a single context before latching at rated until context close.
pub const BOOST3_MAX_SESSION_FAILURES: u32 = 5;
/// Consecutive valid samples required to resume boosting after a transient failure.
pub const BOOST3_RECOVERY_GOOD_SAMPLES: u32 = 2;
/// Consecutive ticks held at ladder floor (index 0) while power still exceeds the enforced
/// power limit before reporting that the limit cannot be met at the rated operating point.
pub const BOOST3_FLOOR_LIMIT_UNMET_TICKS: u32 = 5;
pub const BOOST3_TRANSITION_RETRY_COOLOFF_NS: u64 = 10_000_000_000;
pub const BOOST3_MAX_TRANSITION_RETRIES: u32 = 3;
pub const POWER_HOLD_WINDOW: usize = 10;
pub const POWER_HOLD_GUARD_MW: u32 = 5_000;
pub const POWER_HOLD_RELAX_TICKS: u32 = 25;
pub const BOOST3_STEP_UP_HEADROOM_MW: u32 = 12_000;
pub const AVERAGE_HOLD_PEAK_OVER_MW: u32 = 3_000;
pub const AVERAGE_HOLD_STEP_DOWN_OVER_MW: u32 = 5_000;
pub const AVERAGE_HOLD_CEILING_OVER_MW: u32 = 7_000;
pub const AVERAGE_HOLD_STEADY_SWING_MW: u32 = 6_000;
pub const AVERAGE_HOLD_STEADY_TICKS: u32 = 150;

/// Resolve the enforced GP102 Boost 3.0 power limit in milliwatts.
///
/// `stored_user_limit_mw == 0` means no user `-pl` override has been stored (returns VBIOS rated).
/// Values outside `[min_power_mw, max_power_mw]` are rejected (`Err`) so callers can log and
/// fall back to VBIOS rated. Valid values are enforced as stored (may exceed rated up to max).
pub const fn resolve_power_limit_mw(
    min_power_mw: u32,
    rated_power_mw: u32,
    max_power_mw: u32,
    stored_user_limit_mw: u32,
) -> Result<u32, u32> {
    if stored_user_limit_mw == 0 {
        return Ok(rated_power_mw);
    }
    if stored_user_limit_mw < min_power_mw || stored_user_limit_mw > max_power_mw {
        return Err(stored_user_limit_mw);
    }
    Ok(stored_user_limit_mw)
}

/// Validation failure reason for `gp10x_thermal_target_c`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum ThermalTargetError {
    BelowFloor = 1,
    AboveVbios = 2,
}

/// Resolve an optional user thermal target override (`gp10x_thermal_target_c`) against the
/// VBIOS thermal target.
///
/// - `0`: default off (returns `vbios_target_c`, identical to stock behavior).
/// - `MIN_USER_THERMAL_TARGET_C..=vbios_target_c` (`60..=vbios_target_c`): accepted.
/// - `< MIN_USER_THERMAL_TARGET_C` or `> vbios_target_c`: rejected so the caller logs a
///   clear warning and falls back to `vbios_target_c`.
pub const fn resolve_thermal_target_c(
    vbios_target_c: u32,
    requested_c: u32,
) -> Result<u32, ThermalTargetError> {
    if requested_c == 0 {
        return Ok(vbios_target_c);
    }
    if requested_c < MIN_USER_THERMAL_TARGET_C {
        return Err(ThermalTargetError::BelowFloor);
    }
    if requested_c > vbios_target_c {
        return Err(ThermalTargetError::AboveVbios);
    }
    Ok(requested_c)
}

/// Validation failure reason for `gp10x_boost3_max_mv`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum VoltageCapError {
    BelowRated = 1,
    AboveStock = 2,
}

/// Resolve an optional user voltage ceiling (`gp10x_boost3_max_mv`) against the live VFE
/// voltage ceiling (`vrel_uv`) and the rated operating point voltage (`rated_uv`).
///
/// - `0`: default off (returns `min(vrel_uv, MAX_BOOST3_VOLTAGE_UV)`, identical to stock).
/// - `< rated_uv`: rejected (`BelowRated`, never below the rated point).
/// - `> MAX_BOOST3_VOLTAGE_UV`: rejected (`AboveStock`, only ever lower than stock).
/// - Valid: returns `min(vrel_uv, MAX_BOOST3_VOLTAGE_UV, requested_mv * 1000)`.
pub const fn resolve_voltage_cap_uv(
    vrel_uv: u32,
    rated_uv: u32,
    requested_mv: u32,
) -> Result<u32, VoltageCapError> {
    let stock_uv = if vrel_uv < MAX_BOOST3_VOLTAGE_UV {
        vrel_uv
    } else {
        MAX_BOOST3_VOLTAGE_UV
    };
    if requested_mv == 0 {
        return Ok(stock_uv);
    }
    let Some(req_uv) = requested_mv.checked_mul(1000) else {
        return Err(VoltageCapError::AboveStock);
    };
    if req_uv > MAX_BOOST3_VOLTAGE_UV {
        return Err(VoltageCapError::AboveStock);
    }
    if req_uv < rated_uv {
        return Err(VoltageCapError::BelowRated);
    }
    if req_uv < stock_uv {
        Ok(req_uv)
    } else {
        Ok(stock_uv)
    }
}

/// Strict resolution outcome for a `<BDF>=<decimal_u32>,...` GP10x override map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BdfU32Resolution<'a> {
    Value { value: u32, from_map: bool },
    InvalidMapValue(&'a [u8]),
}

impl<'a> BdfU32Resolution<'a> {
    /// What to warn about, given the first malformed entry of the map: the text, and
    /// whether this GPU falls back to the stock default because of it. Only an invalid
    /// value for this GPU falls back; a malformed entry elsewhere is skipped and the
    /// resolved value still applies.
    pub fn warning(self, bad_entry: Option<&'a [u8]>) -> Option<(&'a [u8], bool)> {
        match self {
            Self::InvalidMapValue(bad_value) => Some((bad_value, true)),
            Self::Value { .. } => bad_entry.map(|bad| (bad, false)),
        }
    }
}

fn trim_ascii(mut s: &[u8]) -> &[u8] {
    while let Some((&first, rest)) = s.split_first() {
        if first.is_ascii_whitespace() {
            s = rest;
        } else {
            break;
        }
    }
    while let Some((&last, rest)) = s.split_last() {
        if last.is_ascii_whitespace() {
            s = rest;
        } else {
            break;
        }
    }
    s
}

fn parse_hex_u16_strict(s: &[u8]) -> Option<u16> {
    if s.is_empty() || s.len() > 4 {
        return None;
    }
    let mut val = 0u16;
    for &b in s {
        let d = match b {
            b'0'..=b'9' => u16::from(b - b'0'),
            b'a'..=b'f' => u16::from(b - b'a' + 10),
            b'A'..=b'F' => u16::from(b - b'A' + 10),
            _ => return None,
        };
        val = (val << 4) | d;
    }
    Some(val)
}

fn parse_dec_u32_strict(s: &[u8]) -> Option<u32> {
    if s.is_empty() {
        return None;
    }
    let mut val = 0u32;
    for &b in s {
        if !b.is_ascii_digit() {
            return None;
        }
        val = val.checked_mul(10)?.checked_add(u32::from(b - b'0'))?;
    }
    Some(val)
}

fn find_byte(s: &[u8], needle: u8) -> Option<usize> {
    let mut i = 0usize;
    while i < s.len() {
        if s[i] == needle {
            return Some(i);
        }
        i += 1;
    }
    None
}

fn rfind_byte(s: &[u8], needle: u8) -> Option<usize> {
    let mut i = s.len();
    while i > 0 {
        i -= 1;
        if s[i] == needle {
            return Some(i);
        }
    }
    None
}

fn parse_bdf_prefix_strict(bdf: &[u8]) -> Option<(Option<u16>, u8, u8, u8)> {
    let dot_pos = rfind_byte(bdf, b'.')?;
    let func = parse_hex_u16_strict(&bdf[dot_pos + 1..]).and_then(|v| u8::try_from(v).ok())?;
    if func > 7 {
        return None;
    }
    let dev_part = &bdf[..dot_pos];
    let c1 = find_byte(dev_part, b':')?;
    let after_c1 = &dev_part[c1 + 1..];
    let (dom_opt, b_bytes, d_bytes) = match find_byte(after_c1, b':') {
        Some(c2) => {
            let d_tail = &after_c1[c2 + 1..];
            if find_byte(d_tail, b':').is_some() {
                return None;
            }
            let dom = parse_hex_u16_strict(&dev_part[..c1])?;
            (Some(dom), &after_c1[..c2], d_tail)
        }
        None => (None, &dev_part[..c1], after_c1),
    };
    let bus = parse_hex_u16_strict(b_bytes).and_then(|v| u8::try_from(v).ok())?;
    let dev = parse_hex_u16_strict(d_bytes).and_then(|v| u8::try_from(v).ok())?;
    if dev > 31 {
        return None;
    }
    Some((dom_opt, bus, dev, func))
}

/// Strictly resolve a comma-separated per-PCI-BDF `u32` override map over a global parameter.
///
/// Last matching BDF entry wins. If a matching entry has a non-numeric value, returns
/// `BdfU32Resolution::InvalidMapValue` so the caller fails closed to default instead of falling
/// through to the global override. Also returns the first malformed map entry (if any).
#[inline(never)]
pub fn resolve_bdf_u32_param<'a>(
    global_raw: u32,
    map_spec: &'a [u8],
    domain: u16,
    bus: u8,
    dev: u8,
    func: u8,
) -> (BdfU32Resolution<'a>, Option<&'a [u8]>) {
    let mut matched: Option<BdfU32Resolution<'a>> = None;
    let mut bad_entry: Option<&'a [u8]> = None;
    let mut rest = map_spec;
    while !rest.is_empty() {
        let (seg_raw, next) = match find_byte(rest, b',') {
            Some(pos) => (&rest[..pos], &rest[pos + 1..]),
            None => (rest, &[][..]),
        };
        rest = next;
        let seg = trim_ascii(seg_raw);
        if seg.is_empty() {
            continue;
        }
        let Some(eq_pos) = find_byte(seg, b'=') else {
            if bad_entry.is_none() {
                bad_entry = Some(seg);
            }
            continue;
        };
        let bdf = trim_ascii(&seg[..eq_pos]);
        let rhs = trim_ascii(&seg[eq_pos + 1..]);
        let Some((dom_opt, b, d, f)) = parse_bdf_prefix_strict(bdf) else {
            if bad_entry.is_none() {
                bad_entry = Some(seg);
            }
            continue;
        };
        if dom_opt.is_none_or(|dom| dom == domain) && b == bus && d == dev && f == func {
            matched = Some(match parse_dec_u32_strict(rhs) {
                Some(value) => BdfU32Resolution::Value {
                    value,
                    from_map: true,
                },
                None => BdfU32Resolution::InvalidMapValue(rhs),
            });
        } else if parse_dec_u32_strict(rhs).is_none() && bad_entry.is_none() {
            bad_entry = Some(seg);
        }
    }
    (
        matched.unwrap_or(BdfU32Resolution::Value {
            value: global_raw,
            from_map: false,
        }),
        bad_entry,
    )
}

pub const MAX_LADDER_POINTS: usize = 80;

pub const fn effective_floor_idx(
    rated_idx: usize,
    rated_power_mw: u32,
    eff_power_limit_mw: u32,
    vbios_thermal_target_c: u32,
    eff_thermal_target_c: u32,
) -> usize {
    if eff_power_limit_mw < rated_power_mw || eff_thermal_target_c < vbios_thermal_target_c {
        0
    } else {
        rated_idx
    }
}

const BIT_P_ICCSENSE_PTR: usize = 0x28;
const BIT_P_POWER_POLICY_PTR: usize = 0x2c;
const BIT_P_THERM_POLICY_PTR: usize = 0x50;
const BIT_P_VOLT_RAIL_PTR: usize = 0x68;
const BIT_P_FACTORY_OC_PTR: usize = 0x98;

const EXTDEV_TYPE_INA3221: u8 = 0x4e;
const POWER_POLICY_TYPE_TOTAL_GPU: u8 = 0x21;
const GPC_DOMAIN: u8 = 0;
const XBAR_DOMAIN: u8 = 1;
const SYS_DOMAIN: u8 = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Boost3Mode {
    Off,
    Enable,
}

impl Boost3Mode {
    pub const fn from_param(value: u32) -> Self {
        if value == 1 {
            Self::Enable
        } else {
            Self::Off
        }
    }
}

/// Test-only fault injection selector (`gp10x_boost3_inject_fault` module param).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Boost3InjectFault {
    Off = 0,
    PowerRpcOnce = 1,
    PowerRpcRepeat = 2,
    PowerImplausible = 3,
    TransitionNotSupportedOnce = 4,
    PowerRpcAndTransitionNotSupportedOnce = 5,
}

impl Boost3InjectFault {
    pub const fn from_param(value: u32) -> Self {
        match value {
            1 => Self::PowerRpcOnce,
            2 => Self::PowerRpcRepeat,
            3 => Self::PowerImplausible,
            4 => Self::TransitionNotSupportedOnce,
            5 => Self::PowerRpcAndTransitionNotSupportedOnce,
            _ => Self::Off,
        }
    }
}

pub const MAX_GP10X_TELEMETRY_GPUS: usize = 32;

/// How long a cached board-power sample stays current. The governor publishes one every
/// tick, at least once per `BOOST3_CURVE_REFRESH_NS` while idle; three missed periods mean
/// sampling has stopped (latch, dead transport, parked runtime) and the value is history.
pub const POWER_SAMPLE_MAX_AGE_NS: u64 = 3 * BOOST3_CURVE_REFRESH_NS;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Gp10xTelemetrySnapshot {
    pub power_mw: u32,
    pub volt_uv: u32,
    pub boost3_active: bool,
    pub vid_period: u32,
    pub vid_base_uv: u32,
    pub vid_scale_uv: u32,
}

struct Gp10xTelemetrySlot {
    gpu_id: AtomicU32,
    /// Even while the power word is stable, odd while `commit_power` is between its stores.
    power_seq: AtomicU32,
    power_mw: AtomicU32,
    power_ns: AtomicU64,
    volt_uv: AtomicU32,
    boost3_active: AtomicBool,
    vid_period: AtomicU32,
    vid_base_uv: AtomicU32,
    vid_scale_uv: AtomicU32,
}

impl Gp10xTelemetrySlot {
    const fn empty() -> Self {
        Self {
            gpu_id: AtomicU32::new(u32::MAX),
            power_seq: AtomicU32::new(0),
            power_mw: AtomicU32::new(0),
            power_ns: AtomicU64::new(0),
            volt_uv: AtomicU32::new(0),
            boost3_active: AtomicBool::new(false),
            vid_period: AtomicU32::new(0),
            vid_base_uv: AtomicU32::new(0),
            vid_scale_uv: AtomicU32::new(0),
        }
    }
}

/// Per-GPU live Boost 3.0 and VID calibration telemetry cache (isolated by `gpu_id`).
pub struct Gp10xTelemetryTable {
    slots: [Gp10xTelemetrySlot; MAX_GP10X_TELEMETRY_GPUS],
}

impl Default for Gp10xTelemetryTable {
    fn default() -> Self {
        Self::new()
    }
}

impl Gp10xTelemetryTable {
    pub const fn new() -> Self {
        Self {
            slots: [const { Gp10xTelemetrySlot::empty() }; MAX_GP10X_TELEMETRY_GPUS],
        }
    }

    fn find(&self, gpu_id: u32) -> Option<&Gp10xTelemetrySlot> {
        if gpu_id == u32::MAX {
            return None;
        }
        self.slots
            .iter()
            .find(|slot| slot.gpu_id.load(Ordering::Acquire) == gpu_id)
    }

    fn find_or_claim(&self, gpu_id: u32) -> Option<&Gp10xTelemetrySlot> {
        if let Some(slot) = self.find(gpu_id) {
            return Some(slot);
        }
        if gpu_id == u32::MAX {
            return None;
        }
        for slot in &self.slots {
            match slot.gpu_id.compare_exchange(
                u32::MAX,
                gpu_id,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return Some(slot),
                Err(existing) if existing == gpu_id => return Some(slot),
                Err(_) => {}
            }
        }
        None
    }

    pub fn publish_vid_calibration(
        &self,
        gpu_id: u32,
        period: u32,
        base_uv: u32,
        scale_uv: u32,
    ) -> bool {
        let Some(slot) = self.find_or_claim(gpu_id) else {
            return false;
        };
        // Clear period first so concurrent readers never observe mismatched base/scale.
        slot.vid_period.store(0, Ordering::Release);
        slot.vid_base_uv.store(base_uv, Ordering::Relaxed);
        slot.vid_scale_uv.store(scale_uv, Ordering::Relaxed);
        slot.vid_period.store(period, Ordering::Release);
        true
    }

    pub fn publish_power_volt(
        &self,
        gpu_id: u32,
        volt_uv: u32,
        power_mw: u32,
        power_cap_mw: u32,
        now_ns: u64,
    ) -> bool {
        let Some(slot) = self.find_or_claim(gpu_id) else {
            return false;
        };
        Self::commit_power(slot, power_mw, now_ns, |_| {});
        Self::store_rail(slot, volt_uv, power_cap_mw);
        true
    }

    /// Clock/voltage publication after a transition. The board-power sample was
    /// acquired before the transition, so this does not touch it or its timestamp.
    pub fn publish_transition_volt(&self, gpu_id: u32, volt_uv: u32, power_cap_mw: u32) -> bool {
        let Some(slot) = self.find_or_claim(gpu_id) else {
            return false;
        };
        Self::store_rail(slot, volt_uv, power_cap_mw);
        true
    }

    /// Host model of a publication whose stores are split around `between`.
    #[cfg(test)]
    fn publish_power_volt_between(
        &self,
        gpu_id: u32,
        volt_uv: u32,
        power_mw: u32,
        power_cap_mw: u32,
        now_ns: u64,
        between: impl FnOnce(u32),
    ) -> bool {
        let Some(slot) = self.find_or_claim(gpu_id) else {
            return false;
        };
        Self::commit_power(slot, power_mw, now_ns, |gap| {
            between(Self::read_power(gap, now_ns));
        });
        Self::store_rail(slot, volt_uv, power_cap_mw);
        true
    }

    fn store_rail(slot: &Gp10xTelemetrySlot, volt_uv: u32, power_cap_mw: u32) {
        slot.volt_uv.store(volt_uv, Ordering::Relaxed);
        if power_cap_mw != 0 {
            slot.boost3_active.store(true, Ordering::Release);
        }
    }

    /// One publisher at a time (the runtime tick). The odd `power_seq` covers both
    /// stores, so a reader in between rejects the pair instead of keeping the new
    /// timestamp with the previous power.
    fn commit_power(
        slot: &Gp10xTelemetrySlot,
        power_mw: u32,
        now_ns: u64,
        between: impl FnOnce(&Gp10xTelemetrySlot),
    ) {
        let seq = slot.power_seq.load(Ordering::Relaxed);
        slot.power_seq.store(seq.wrapping_add(1), Ordering::Relaxed);
        core::sync::atomic::fence(Ordering::SeqCst);
        slot.power_ns.store(now_ns, Ordering::Relaxed);
        between(slot);
        slot.power_mw.store(power_mw, Ordering::Relaxed);
        slot.power_seq.store(seq.wrapping_add(2), Ordering::Release);
    }

    fn read_power(slot: &Gp10xTelemetrySlot, now_ns: u64) -> u32 {
        let seq = slot.power_seq.load(Ordering::Acquire);
        if (seq & 1) != 0 {
            return 0;
        }
        let ns = slot.power_ns.load(Ordering::Relaxed);
        let mw = slot.power_mw.load(Ordering::Relaxed);
        core::sync::atomic::fence(Ordering::SeqCst);
        if slot.power_seq.load(Ordering::Relaxed) != seq {
            return 0;
        }
        let power_age_ns = now_ns.wrapping_sub(ns);
        if power_age_ns <= POWER_SAMPLE_MAX_AGE_NS {
            mw
        } else {
            0
        }
    }

    /// Runtime stop for `gpu_id`: drops its samples and calibration and frees its slot.
    pub fn clear(&self, gpu_id: u32) {
        let Some(slot) = self.find(gpu_id) else {
            return;
        };
        slot.vid_period.store(0, Ordering::Release);
        slot.power_mw.store(0, Ordering::Relaxed);
        slot.volt_uv.store(0, Ordering::Relaxed);
        slot.boost3_active.store(false, Ordering::Release);
        // Last: give the slot back, so GPUs that come and go at new PCI locations do not
        // use up the table. The runtime that publishes for this GPU is the one clearing.
        slot.gpu_id.store(u32::MAX, Ordering::Release);
    }

    /// `now_ns` ages the power sample: one older than `POWER_SAMPLE_MAX_AGE_NS` reads as 0
    /// (no sample), as does a sample whose publication is still in progress.
    pub fn snapshot(&self, gpu_id: u32, now_ns: u64) -> Gp10xTelemetrySnapshot {
        let Some(slot) = self.find(gpu_id) else {
            return Gp10xTelemetrySnapshot::default();
        };
        let period_before = slot.vid_period.load(Ordering::Acquire);
        let (vid_period, vid_base_uv, vid_scale_uv) = if period_before != 0 {
            let base = slot.vid_base_uv.load(Ordering::Relaxed);
            let scale = slot.vid_scale_uv.load(Ordering::Relaxed);
            let period_after = slot.vid_period.load(Ordering::Acquire);
            if period_after == period_before {
                (period_before, base, scale)
            } else {
                (0, 0, 0)
            }
        } else {
            (0, 0, 0)
        };
        let power_mw = Self::read_power(slot, now_ns);
        Gp10xTelemetrySnapshot {
            power_mw,
            volt_uv: slot.volt_uv.load(Ordering::Relaxed),
            boost3_active: slot.boost3_active.load(Ordering::Acquire),
            vid_period,
            vid_base_uv,
            vid_scale_uv,
        }
    }
}

/// Fault classification recorded by the Boost 3.0 fail-closed policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Boost3FaultKind {
    None = 0,
    PowerRpcError = 1,
    PowerImplausible = 2,
    TempUnavailable = 3,
    CurveRefreshError = 4,
    TransitionError = 6,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boost3StepOutcome {
    pub target_idx: usize,
    pub fail_closed: bool,
    pub latched: bool,
    pub newly_latched: bool,
    pub recovered: bool,
    pub power_limit_unmet: bool,
    pub power_limit_unmet_entered: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FailClosedOutcome {
    AlreadyAtRated,
    SteppedToRated,
    SteppedToRatedTwoPhase(NvStatus),
    RestoredToBaseline(NvStatus),
    Failed { err: NvStatus, clocks_lowered: bool },
}

impl FailClosedOutcome {
    /// The error of a step-down that could not be confirmed. The card may then still be
    /// above the rated point with nothing left on the tick that can lower it (rejected
    /// requests, or a dead PMU transport), so the runtime must be retired: teardown is
    /// the only path that still restores, and it verifies what it restores.
    pub fn unconfirmed(self) -> Option<NvStatus> {
        match self {
            Self::Failed { err, .. } => Some(err),
            _ => None,
        }
    }
}

/// True when `current` is above `rated` in core clock or in rail voltage.
pub fn above_rated(current: OperatingPoint, rated: OperatingPoint) -> bool {
    current.clocks.gpc_khz > rated.clocks.gpc_khz || current.rail.target_uv > rated.rail.target_uv
}

/// The point to assume after a transition from `cur` to `target` failed part-way: per
/// field, the higher of the two. Which requests took effect is not known (the rail may be
/// raised before a rejected FLL request, and an FLL request may be accepted before its
/// readback times out), so the cache must not understate either.
pub fn unverified_point(cur: OperatingPoint, target: OperatingPoint) -> OperatingPoint {
    OperatingPoint {
        clocks: FllClocks {
            gpc_khz: cur.clocks.gpc_khz.max(target.clocks.gpc_khz),
            xbar_khz: cur.clocks.xbar_khz.max(target.clocks.xbar_khz),
            sys_khz: cur.clocks.sys_khz.max(target.clocks.sys_khz),
        },
        rail: if target.rail.target_uv > cur.rail.target_uv {
            target.rail
        } else {
            cur.rail
        },
    }
}

/// Runs the requests of one transition (`apply(ctx, from, to)`) and keeps the cached
/// operating point honest: `target` on success, `unverified_point` on any failure, so a
/// later fail-closed step-down sees an above-rated point and issues real requests.
pub fn track_transition<C, A>(
    ctx: &mut C,
    current: &mut OperatingPoint,
    target: OperatingPoint,
    apply: A,
) -> Result<(), NvStatus>
where
    A: FnOnce(&mut C, OperatingPoint, OperatingPoint) -> Result<(), NvStatus>,
{
    let from = *current;
    match apply(ctx, from, target) {
        Ok(()) => {
            *current = target;
            Ok(())
        }
        Err(err) => {
            *current = unverified_point(from, target);
            Err(err)
        }
    }
}

/// Execute the escalating fail-closed step-down sequence when power/thermal telemetry or a
/// transition RPC fails while boosted above the rated operating point:
/// 1. Normal transition to `rated` (descending clocks, then rated voltage).
/// 2. Two-phase fallback: lower clocks to `rated.clocks` at `current.rail`, then lower rail to `rated.rail`.
/// 3. Last resort: `restore_baseline` (safe P8 idle clocks/voltage, plus MCLK P8 if active).
#[allow(clippy::too_many_arguments)]
pub fn execute_fail_closed_step_down<C, T, F, V, R, P>(
    ctx: &mut C,
    current: &mut OperatingPoint,
    rated: OperatingPoint,
    is_transport_failed: P,
    mut transition: T,
    mut set_fll_at_current_rail: F,
    mut set_rated_voltage: V,
    mut restore_baseline: R,
) -> FailClosedOutcome
where
    P: Fn(&C) -> bool,
    T: FnMut(&mut C, OperatingPoint) -> Result<(), NvStatus>,
    F: FnMut(&mut C, OperatingPoint) -> Result<(), NvStatus>,
    V: FnMut(&mut C, LogicRail) -> Result<(), NvStatus>,
    R: FnMut(&mut C) -> Result<(), NvStatus>,
{
    if !above_rated(*current, rated) {
        return FailClosedOutcome::AlreadyAtRated;
    }
    if is_transport_failed(ctx) {
        return FailClosedOutcome::Failed {
            err: NvStatus(0x40),
            clocks_lowered: false,
        };
    }
    let first_err = match transition(ctx, rated) {
        Ok(()) => {
            *current = rated;
            return FailClosedOutcome::SteppedToRated;
        }
        Err(err) => err,
    };
    if is_transport_failed(ctx) {
        return FailClosedOutcome::Failed {
            err: first_err,
            clocks_lowered: false,
        };
    }

    let mut clocks_lowered = false;
    let clocks_at_cur_rail = OperatingPoint {
        clocks: rated.clocks,
        rail: current.rail,
    };
    if set_fll_at_current_rail(ctx, clocks_at_cur_rail).is_ok() {
        current.clocks = rated.clocks;
        clocks_lowered = true;
        if !is_transport_failed(ctx) && set_rated_voltage(ctx, rated.rail).is_ok() {
            current.rail = rated.rail;
            return FailClosedOutcome::SteppedToRatedTwoPhase(first_err);
        }
    }

    if !is_transport_failed(ctx) && restore_baseline(ctx).is_ok() {
        return FailClosedOutcome::RestoredToBaseline(first_err);
    }

    FailClosedOutcome::Failed {
        err: first_err,
        clocks_lowered,
    }
}

/// The `(min, default, max)` power-limit envelope in mW of a VBIOS TOTAL_GPU policy entry,
/// or `None` for one this driver does not accept. The default is the VBIOS rated power
/// capped at `MAX_RATED_POWER_MW`. An entry whose minimum is above that cap is refused
/// rather than clamped: a clamped minimum would advertise and accept limits the table
/// itself excludes.
pub fn power_envelope_mw(min_mw: u32, rated_mw: u32, max_mw: u32) -> Option<(u32, u32, u32)> {
    if min_mw > rated_mw
        || rated_mw > max_mw
        || !(MIN_POWER_LIMIT_MW..=MAX_POWER_LIMIT_MW).contains(&rated_mw)
        || min_mw > MAX_RATED_POWER_MW
    {
        return None;
    }
    let rated_mw = rated_mw.min(MAX_RATED_POWER_MW);
    Some((
        if min_mw < MIN_POWER_LIMIT_MW {
            MIN_POWER_LIMIT_MW
        } else {
            min_mw
        },
        rated_mw,
        if max_mw > MAX_POWER_LIMIT_MW {
            MAX_POWER_LIMIT_MW
        } else {
            max_mw
        },
    ))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerPolicyFault {
    NoPointer,
    OutOfRom {
        ptr: u32,
    },
    Header {
        ver: u8,
        hsz: u8,
        esz: u8,
        cnt: u8,
    },
    Truncated {
        hsz: u8,
        esz: u8,
        cnt: u8,
    },
    NoTotalGpuEntry {
        cnt: u8,
        types: u32,
    },
    Envelope {
        min_mw: u32,
        rated_mw: u32,
        max_mw: u32,
    },
}

impl PowerPolicyFault {
    pub const fn words(self) -> [u32; 4] {
        match self {
            Self::NoPointer => [1, 0, 0, 0],
            Self::OutOfRom { ptr } => [2, ptr, 0, 0],
            Self::Header { ver, hsz, esz, cnt } => [
                3,
                (ver as u32) << 24 | (hsz as u32) << 16 | (esz as u32) << 8 | cnt as u32,
                0,
                0,
            ],
            Self::Truncated { hsz, esz, cnt } => {
                [4, (hsz as u32) << 16 | (esz as u32) << 8 | cnt as u32, 0, 0]
            }
            Self::NoTotalGpuEntry { cnt, types } => [5, cnt as u32, types, 0],
            Self::Envelope {
                min_mw,
                rated_mw,
                max_mw,
            } => [6, min_mw, rated_mw, max_mw],
        }
    }
}

/// Diagnostic code emitted via `io.note(0x4c47_0260, reason as u32)` on clean refusal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Boost3Refusal {
    UnsupportedDevice = 1,
    BitOrPerfToken = 2,
    VoltRailTable = 3,
    PowerPolicyTable = 4,
    ThermalPolicyTable = 5,
    Ina3221Vbios = 6,
    FactoryOcTable = 7,
    Ina3221LiveProbe = 8,
    PmuVfeMonitor = 9,
    LadderBuild = 10,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ina3221Config {
    pub port: u32,
    pub addr_7bit: u8,
    pub shunt_mohm: [u32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boost3VbiosConfig {
    pub factory_delta_khz: i32,
    pub rel_vfe_idx: u8,
    pub min_power_mw: u32,
    pub rated_power_mw: u32,
    pub max_power_mw: u32,
    pub thermal_target_c: u32,
    pub ina3221: Ina3221Config,
}

/// Scope check for GP102 GTX 1080 Ti (`10de:1b06`, `arch == 0x130 && impl == 0x2`).
pub const fn gp102_boost3_in_scope(boot0: u32, pci_id: u32) -> bool {
    if pci_id != PCI_ID_GTX_1080_TI {
        return false;
    }
    let id = BootId::decode(boot0, 0);
    id.boot0_arch == 0x130 && id.boot0_impl == 0x2
}

fn parse_factory_oc_delta_khz(rom: &[u8], perf: &[u8]) -> Result<i32, Boost3Refusal> {
    let Some(ptr) = le::get::u32(perf, BIT_P_FACTORY_OC_PTR).filter(|&p| p != 0) else {
        return Ok(0);
    };
    let Some(tbl) = rom.get(ptr as usize..) else {
        return Err(Boost3Refusal::FactoryOcTable);
    };
    if tbl.len() < 6 || tbl[0] != 0x10 || tbl[1] < 6 || tbl[2] < 5 || tbl[3] == 0 {
        return Err(Boost3Refusal::FactoryOcTable);
    }
    let hsz = usize::from(tbl[1]);
    let esz = usize::from(tbl[2]);
    let Some(entry0) = tbl.get(hsz..hsz + esz) else {
        return Err(Boost3Refusal::FactoryOcTable);
    };
    if entry0[0] == 0 {
        return Ok(0);
    }
    if entry0[0] != 1 {
        return Err(Boost3Refusal::FactoryOcTable);
    }
    let delta_khz = le::get::u32(entry0, 1)
        .map(|raw| raw as i32)
        .ok_or(Boost3Refusal::FactoryOcTable)?;
    if !(0..=MAX_FACTORY_DELTA_KHZ).contains(&delta_khz) || delta_khz % 1000 != 0 {
        return Err(Boost3Refusal::FactoryOcTable);
    }
    Ok(delta_khz)
}

fn parse_volt_rail_rel_vfe(rom: &[u8], perf: &[u8]) -> Result<u8, Boost3Refusal> {
    let ptr = le::get::u32(perf, BIT_P_VOLT_RAIL_PTR)
        .filter(|&p| p != 0)
        .ok_or(Boost3Refusal::VoltRailTable)? as usize;
    let tbl = rom.get(ptr..).ok_or(Boost3Refusal::VoltRailTable)?;
    if tbl.len() < 5 || tbl[0] != 0x10 || tbl[1] < 5 || tbl[2] < 11 || tbl[3] == 0 {
        return Err(Boost3Refusal::VoltRailTable);
    }
    let hsz = usize::from(tbl[1]);
    let esz = usize::from(tbl[2]);
    let rail0 = tbl
        .get(hsz..hsz + esz)
        .ok_or(Boost3Refusal::VoltRailTable)?;
    let rel_vfe = rail0[4];
    if rel_vfe == u8::MAX {
        return Err(Boost3Refusal::VoltRailTable);
    }
    Ok(rel_vfe)
}

fn inspect_power_limits_mw(rom: &[u8], perf: &[u8]) -> Result<(u32, u32, u32), PowerPolicyFault> {
    let ptr = le::get::u32(perf, BIT_P_POWER_POLICY_PTR)
        .filter(|&p| p != 0)
        .ok_or(PowerPolicyFault::NoPointer)?;
    let tbl = rom
        .get(ptr as usize..)
        .filter(|tbl| tbl.len() >= 38)
        .ok_or(PowerPolicyFault::OutOfRom { ptr })?;
    let (ver, hsz, esz, cnt) = (tbl[0], tbl[1], tbl[2], tbl[3]);
    if ver != 0x30 || hsz < 38 || esz < 46 || cnt == 0 {
        return Err(PowerPolicyFault::Header { ver, hsz, esz, cnt });
    }
    let (h, e) = (usize::from(hsz), usize::from(esz));
    let end = h.saturating_add(usize::from(cnt).saturating_mul(e));
    let entries = tbl
        .get(h..end)
        .ok_or(PowerPolicyFault::Truncated { hsz, esz, cnt })?;
    let mut types = 0u32;
    for (index, entry) in entries.chunks_exact(e).enumerate() {
        if index < 4 {
            types |= u32::from(entry[0]) << (8 * index);
        }
        if entry[0] == POWER_POLICY_TYPE_TOTAL_GPU && entry[1] == 0 {
            let word = |at: usize| le::get::u32(entry, at).unwrap_or(0);
            let (min_mw, rated_mw, max_mw) = (word(2), word(6), word(10));
            return power_envelope_mw(min_mw, rated_mw, max_mw).ok_or(PowerPolicyFault::Envelope {
                min_mw,
                rated_mw,
                max_mw,
            });
        }
    }
    Err(PowerPolicyFault::NoTotalGpuEntry { cnt, types })
}

fn parse_power_limits_mw(rom: &[u8], perf: &[u8]) -> Result<(u32, u32, u32), Boost3Refusal> {
    inspect_power_limits_mw(rom, perf).map_err(|_| Boost3Refusal::PowerPolicyTable)
}

pub fn power_policy_fault(rom: &[u8]) -> Option<PowerPolicyFault> {
    let bit = rom_bit::locate(rom, 0).ok()?;
    if bit.status != NvStatus::OK {
        return None;
    }
    let perf = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Perf).ok()?;
    inspect_power_limits_mw(rom, perf).err()
}

fn parse_thermal_target_c(rom: &[u8], perf: &[u8]) -> Result<u32, Boost3Refusal> {
    let ptr = le::get::u32(perf, BIT_P_THERM_POLICY_PTR)
        .filter(|&p| p != 0)
        .ok_or(Boost3Refusal::ThermalPolicyTable)? as usize;
    let tbl = rom.get(ptr..).ok_or(Boost3Refusal::ThermalPolicyTable)?;
    if tbl.len() < 6 || tbl[0] != 0x10 || tbl[1] < 6 || tbl[2] < 28 || tbl[3] == 0 {
        return Err(Boost3Refusal::ThermalPolicyTable);
    }
    let hsz = usize::from(tbl[1]);
    let esz = usize::from(tbl[2]);
    let cnt = usize::from(tbl[3]);
    let target_idx = usize::from(tbl[4]);
    if target_idx >= cnt {
        return Err(Boost3Refusal::ThermalPolicyTable);
    }
    let off = hsz + target_idx * esz;
    let entry = tbl
        .get(off..off + esz)
        .ok_or(Boost3Refusal::ThermalPolicyTable)?;
    if entry[0] != 1 {
        return Err(Boost3Refusal::ThermalPolicyTable);
    }
    let raw = le::get::u16(entry, 2).ok_or(Boost3Refusal::ThermalPolicyTable)?;
    let target_c = u32::from(raw >> 5);
    if !(MIN_THERMAL_TARGET_C..=DEFAULT_THERMAL_TARGET_C).contains(&target_c) {
        return Err(Boost3Refusal::ThermalPolicyTable);
    }
    Ok(target_c)
}

fn parse_ina3221_vbios(rom: &[u8], perf: &[u8]) -> Result<Ina3221Config, Boost3Refusal> {
    // DCB 4.1 header -> I2C table (+0x04) and EXTDEV table (+0x12) (Nouveau bios/{i2c,extdev}.c).
    let dcb_ptr = usize::from(le::get::u16(rom, 0x36).ok_or(Boost3Refusal::Ina3221Vbios)?);
    let dcb = rom.get(dcb_ptr..).ok_or(Boost3Refusal::Ina3221Vbios)?;
    if dcb.len() < 0x16 || dcb[0] != 0x41 || dcb[1] < 0x16 {
        return Err(Boost3Refusal::Ina3221Vbios);
    }
    let i2c_ptr = usize::from(le::get::u16(dcb, 4).ok_or(Boost3Refusal::Ina3221Vbios)?);
    let ext_ptr = usize::from(le::get::u16(dcb, 0x12).ok_or(Boost3Refusal::Ina3221Vbios)?);
    let i2c = rom.get(i2c_ptr..).ok_or(Boost3Refusal::Ina3221Vbios)?;
    let ext = rom.get(ext_ptr..).ok_or(Boost3Refusal::Ina3221Vbios)?;
    if i2c.len() < 6 || i2c[0] != 0x41 || i2c[1] < 6 || i2c[3] < 4 {
        return Err(Boost3Refusal::Ina3221Vbios);
    }
    if ext.len() < 5 || ext[0] != 0x40 || ext[1] < 5 || ext[3] < 4 {
        return Err(Boost3Refusal::Ina3221Vbios);
    }

    // BIT 'P' +0x28 Power Sensors / ICCSENSE v2.0 (Nouveau bios/iccsense.c + PMGR_27 mmiotrace).
    let ps_ptr = le::get::u32(perf, BIT_P_ICCSENSE_PTR)
        .filter(|&p| p != 0)
        .ok_or(Boost3Refusal::Ina3221Vbios)? as usize;
    let ps = rom.get(ps_ptr..).ok_or(Boost3Refusal::Ina3221Vbios)?;
    if ps.len() < 8 || ps[0] != 0x20 || ps[1] < 8 || ps[2] < 13 || ps[3] == 0 {
        return Err(Boost3Refusal::Ina3221Vbios);
    }
    let ps_hsz = usize::from(ps[1]);
    let ps_esz = usize::from(ps[2]);
    let ps_cnt = usize::from(ps[3]);
    let ps_entries = ps
        .get(ps_hsz..ps_hsz.saturating_add(ps_cnt.saturating_mul(ps_esz)))
        .ok_or(Boost3Refusal::Ina3221Vbios)?;

    for entry in ps_entries.chunks_exact(ps_esz) {
        if entry[0] != 1 {
            continue;
        }
        let ext_id = usize::from(entry[1]);
        if ext_id >= usize::from(ext[2]) {
            continue;
        }
        let ext_off = usize::from(ext[1]) + ext_id * usize::from(ext[3]);
        let Some(ext_row) = ext.get(ext_off..ext_off + usize::from(ext[3])) else {
            continue;
        };
        if ext_row[0] != EXTDEV_TYPE_INA3221 {
            continue;
        }
        let addr_7bit = ext_row[1] >> 1;
        if !(0x40..=0x43).contains(&addr_7bit) {
            return Err(Boost3Refusal::Ina3221Vbios);
        }
        let bus_sel = usize::from((ext_row[2] >> 4) & 1);
        let ccb_idx = usize::from(i2c[4 + bus_sel]);
        if ccb_idx >= usize::from(i2c[2]) {
            return Err(Boost3Refusal::Ina3221Vbios);
        }
        let ccb_off = usize::from(i2c[1]) + ccb_idx * usize::from(i2c[3]);
        let ccb_row = i2c
            .get(ccb_off..ccb_off + usize::from(i2c[3]))
            .ok_or(Boost3Refusal::Ina3221Vbios)?;
        let drive_port =
            u32::from(le::get::u16(ccb_row, 0).ok_or(Boost3Refusal::Ina3221Vbios)? & 0x1f);
        if drive_port >= super::pmgr_i2c::PMGR_I2C_MAX_PORTS {
            return Err(Boost3Refusal::Ina3221Vbios);
        }
        // Pascal ICCSENSE v2.0 stores three UFXP8.8 mOhm shunt values at entry[5..11]:
        // fractional byte at 5+2*i, integer mOhm at 6+2*i (verified vs mmiotrace PMGR_27 0x0500).
        let mut shunt_mohm = [0u32; 3];
        let mut any_nonzero = false;
        for (ch, dst) in shunt_mohm.iter_mut().enumerate() {
            let frac = entry[5 + ch * 2];
            let whole = entry[6 + ch * 2];
            if frac != 0 || whole > 20 {
                return Err(Boost3Refusal::Ina3221Vbios);
            }
            *dst = u32::from(whole);
            if whole != 0 {
                any_nonzero = true;
            }
        }
        if !any_nonzero {
            return Err(Boost3Refusal::Ina3221Vbios);
        }
        return Ok(Ina3221Config {
            port: drive_port,
            addr_7bit,
            shunt_mohm,
        });
    }
    Err(Boost3Refusal::Ina3221Vbios)
}

impl Boost3VbiosConfig {
    /// Parse and structurally validate all VBIOS inputs required for GP102 Boost 3.0.
    pub fn from_rom(rom: &[u8], boot0: u32, pci_id: u32) -> Result<Self, Boost3Refusal> {
        if !gp102_boost3_in_scope(boot0, pci_id) {
            return Err(Boost3Refusal::UnsupportedDevice);
        }
        let bit = rom_bit::locate(rom, 0).map_err(|_| Boost3Refusal::BitOrPerfToken)?;
        if bit.status != NvStatus::OK {
            return Err(Boost3Refusal::BitOrPerfToken);
        }
        let perf = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Perf)
            .map_err(|_| Boost3Refusal::BitOrPerfToken)?;
        let factory_delta_khz = parse_factory_oc_delta_khz(rom, perf)?;
        let rel_vfe_idx = parse_volt_rail_rel_vfe(rom, perf)?;
        let (min_power_mw, rated_power_mw, max_power_mw) = parse_power_limits_mw(rom, perf)?;
        let thermal_target_c = parse_thermal_target_c(rom, perf)?;
        let ina3221 = parse_ina3221_vbios(rom, perf)?;
        Ok(Self {
            factory_delta_khz,
            rel_vfe_idx,
            min_power_mw,
            rated_power_mw,
            max_power_mw,
            thermal_target_c,
            ina3221,
        })
    }
}

/// Build stock `CLK_LOAD` (`unit 0x0d fn 0x0a`) subtype 4 (FLL LUT load, mmiotrace L800878).
pub fn build_clk_load_fll_rpc() -> [u8; CLK_LOAD_RPC_BYTES] {
    let mut rpc = [0u8; CLK_LOAD_RPC_BYTES];
    rpc[1] = UNIT_CLK;
    rpc[2] = FUNC_CLK_LOAD;
    rpc[0x10] = 4;
    rpc[0x14] = 4;
    rpc
}

/// Initialize stock `PERF` `VFE_EQU_MONITOR_SET` (`unit 0x13 fn 0x0d`, mmiotrace L808915-L809173).
/// Registers `rel_vfe_idx` in monitor slot 0 (output type `2` = voltage uV).
pub fn init_vfe_monitor_set_rpc(out: &mut [u8; VFE_MONITOR_SET_BYTES], rel_vfe_idx: u8) {
    le::idx::zero(out);
    out[1] = UNIT_PERF;
    out[2] = FUNC_VFE_MONITOR_SET;
    out[0x10] = 0x01; // Monitor slot 0 mask.
    out[0x14] = rel_vfe_idx;
    out[0x17] = VFE_OUTPUT_TYPE_VOLT_UV;
}

/// Initialize stock `PERF` `VFE_EQU_MONITOR_GET` (`unit 0x13 fn 0x0e`, mmiotrace L809356-L809692).
pub fn init_vfe_monitor_get_rpc(out: &mut [u8; VFE_MONITOR_GET_BYTES]) {
    le::idx::zero(out);
    out[1] = UNIT_PERF;
    out[2] = FUNC_VFE_MONITOR_GET;
    out[0x50] = 0x01; // Query slot 0 mask.
}

/// Parse slot 0 voltage in microvolts from a completed `VFE_EQU_MONITOR_GET` reply.
pub fn parse_vfe_monitor_get_uv(reply: &[u8; VFE_MONITOR_GET_BYTES]) -> Option<u32> {
    let uv = le::idx::u32(reply, 0x10);
    if (MIN_BOOST3_VREL_UV..=MAX_BOOST3_VOLTAGE_UV).contains(&uv) {
        Some(uv)
    } else if uv > MAX_BOOST3_VOLTAGE_UV && uv <= 1_200_000 {
        // Never allow a higher-than-stock voltage even if a VBIOS eq[0] allows it.
        Some(MAX_BOOST3_VOLTAGE_UV)
    } else {
        None
    }
}

/// Serialize `PMGR` class `0x2a` (`I2C_DEVICE`) with a single INA3221 at slot 0.
pub fn serialize_pmgr_i2c_device_group(cfg: Ina3221Config, out: &mut [u8]) -> Result<(), NvStatus> {
    if out.len() != PMGR_I2C_DEVICE_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    le::idx::zero(out);
    // BOARDOBJGRP_E32 header: type=1, class=0x2a, objSlots=1, mask=0x1.
    le::idx::copy(&mut out[..4], &[0x01, 0xff, PMGR_CLASS_I2C_DEVICE, 0x00]);
    le::idx::put_u32(out, 0x04, 1);
    le::idx::put_u32(out, 0x08, 1);
    // Entry 0 (+0x10): INA3221 (0x4e), 8-bit addr (addr_7bit << 1), flags 0x0c28, logical port.
    out[0x10] = 0x4e;
    let addr8 = u16::from(cfg.addr_7bit) << 1;
    le::idx::put_u16(out, 0x16, addr8);
    le::idx::put_u32(out, 0x18, 0x0000_0c28);
    le::idx::put_u32(out, 0x1c, cfg.port);
    Ok(())
}

/// Serialize `PMGR` class `0x27` (`PWR_DEVICE`) with a single INA3221 at slot 0.
pub fn serialize_pmgr_pwr_device_group(cfg: Ina3221Config, out: &mut [u8]) -> Result<(), NvStatus> {
    if out.len() != PMGR_PWR_DEVICE_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    le::idx::zero(out);
    // BOARDOBJGRP_E32 header: type=1, class=0x27, objSlots=1, mask=0x1.
    le::idx::copy(&mut out[..4], &[0x01, 0xff, PMGR_CLASS_PWR_DEVICE, 0x00]);
    le::idx::put_u32(out, 0x04, 1);
    le::idx::put_u32(out, 0x08, 1);
    // Entry 0 (+0x20): RM_PMU_PMGR_PWR_DEVICE_INA3221_BOARDOBJ_SET (mmiotrace L759629).
    let base = 0x20;
    out[base] = 0x4e;
    le::idx::put_u32(out, base + 0x04, 0x0000_1000); // powerCorrFactor = 1.0 (UFXP20.12)
    out[base + 0x0c] = 0; // i2cDevIdx = 0
    for (ch, &mohm) in cfg.shunt_mohm.iter().enumerate() {
        if mohm > 0 && mohm <= 255 {
            let off = base + 0x0e + ch * 4;
            out[off] = 1; // rShunt type = mOhm
            let ufxp8_8 = (mohm as u16) << 8;
            le::idx::put_u16(out, off + 2, ufxp8_8);
        }
    }
    le::idx::put_u16(out, base + 0x1a, 0x7407); // INA3221 config: 3ch continuous, 16-avg
    le::idx::put_u32(out, base + 0x20, 2); // maskEnable
    le::idx::put_u32(out, base + 0x24, 0x0000_1000); // currCorrectM = 1.0
    Ok(())
}

/// Serialize `PMGR` class `0x28` (`PWR_CHANNEL`) with 3 INA3221 sensor channels (slots 0..2).
pub fn serialize_pmgr_pwr_channel_group(
    cfg: Ina3221Config,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    if out.len() != PMGR_PWR_CHANNEL_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    le::idx::zero(out);
    let mut mask = 0u32;
    let mut slots = 0u32;
    for (ch, &mohm) in cfg.shunt_mohm.iter().enumerate() {
        if mohm > 0 {
            mask |= 1 << ch;
            slots = (ch as u32) + 1;
        }
    }
    if mask == 0 {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    // Header (+0x00..+0x30): type=1, class=0x28, PMGR_PWR_MONITOR_TYPE_2X (0x02),
    // samplingPeriodms=100, sampleCount=1, physical & readable masks = active channels.
    le::idx::copy(&mut out[..4], &[0x01, 0xff, PMGR_CLASS_PWR_CHANNEL, 0x00]);
    le::idx::put_u32(out, 0x04, slots);
    le::idx::put_u32(out, 0x08, mask);
    out[0x0c] = 0x02;
    le::idx::put_u16(out, 0x12, 100);
    le::idx::put_u32(out, 0x14, 1);
    le::idx::put_u32(out, 0x18, mask);
    le::idx::put_u32(out, 0x1c, mask);
    le::idx::copy(&mut out[0x20..0x25], &[0xff; 5]);

    const RAILS: [u8; 3] = [0xff, 0xfc, 0xfa];
    for (ch, &mohm) in cfg.shunt_mohm.iter().enumerate() {
        if mohm == 0 {
            continue;
        }
        let base = 0x30 + ch * 0x150;
        out[base] = 0x03; // PWR_CHANNEL_TYPE_SENSOR
        out[base + 0x04] = RAILS[ch];
        le::idx::put_u32(out, base + 0x0c, 0x0000_1000); // pwrCorrSlope = 1.0
        le::idx::put_u32(out, base + 0x18, 0x0000_1000); // currCorrSlope = 1.0
        out[base + 0x30] = 0; // pwrDevIdx = 0 (INA3221)
        out[base + 0x31] = ch as u8; // pwrDevProvIdx = 0/1/2
    }
    // Empty PWR_CHRELATIONSHIP E32 sub-group at +0x2a30.
    le::idx::copy(&mut out[0x2a30..0x2a34], &[0x01, 0xff, 0xff, 0x00]);
    Ok(())
}

/// Build `PMGR_LOAD` (`unit 0x18 fn 0x02`, mmiotrace L871022).
pub fn build_pmgr_load_rpc() -> [u8; PMGR_RPC_BYTES] {
    let mut rpc = [0u8; PMGR_RPC_BYTES];
    rpc[1] = UNIT_PMGR;
    rpc[2] = FUNC_PMGR_LOAD;
    rpc
}

/// Build `PMGR_UNLOAD` (`unit 0x18 fn 0x03`, mmiotrace L1108993).
pub fn build_pmgr_unload_rpc() -> [u8; PMGR_RPC_BYTES] {
    let mut rpc = [0u8; PMGR_RPC_BYTES];
    rpc[1] = UNIT_PMGR;
    rpc[2] = FUNC_PMGR_UNLOAD;
    rpc
}

/// Tracks whether the PMU currently owns an active `PMGR` instance (and its INA3221 polling).
///
/// Ownership begins once `PMGR_LOAD` is acknowledged (or published without a negative reply) and
/// is cleared only on an acknowledged `PMGR_UNLOAD` or a verified PMU Falcon reset.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PmgrOwnership {
    #[default]
    Unloaded,
    Owned,
}

impl PmgrOwnership {
    /// True while the PMU may still own a loaded `PMGR` instance.
    pub const fn is_owned(self) -> bool {
        matches!(self, Self::Owned)
    }

    /// True when `Session::stop` must perform a verified Falcon reset rather than a clean detach
    /// so PMGR (and its INA3221 polling) cannot remain active across teardown.
    pub const fn requires_falcon_reset(self) -> bool {
        self.is_owned()
    }

    /// Record the outcome of executing `PMGR_LOAD`.
    ///
    /// Clean firmware rejection without transport failure leaves PMGR unloaded. An acknowledged
    /// load, or a load published to the PMU whose outcome cannot be confirmed (transport failure
    /// or unretired reply), marks PMGR owned so cleanup/teardown must unload or reset the Falcon.
    pub fn record_load(
        &mut self,
        result: Result<NvStatus, NvStatus>,
        published: bool,
        transport_unhealthy: bool,
    ) -> Result<(), NvStatus> {
        match result {
            Ok(NvStatus::OK) => {
                *self = Self::Owned;
                Ok(())
            }
            Ok(status) => {
                if published && transport_unhealthy {
                    *self = Self::Owned;
                }
                Err(status)
            }
            Err(err) => {
                if published || transport_unhealthy {
                    *self = Self::Owned;
                }
                Err(err)
            }
        }
    }

    /// Record the outcome of attempting `PMGR_UNLOAD`.
    ///
    /// Ownership is released only on `Ok(())` (acknowledged unload). A rejected unload or dead
    /// transport leaves PMGR owned and returns `Err`.
    pub fn record_unload(&mut self, result: Result<(), NvStatus>) -> Result<(), NvStatus> {
        if !self.is_owned() {
            return Ok(());
        }
        match result {
            Ok(()) => {
                *self = Self::Unloaded;
                Ok(())
            }
            Err(err) => Err(err),
        }
    }

    /// Record a completed `Session::stop`.
    ///
    /// Only a verified Falcon reset (`falcon_reset_verified == true`) clears remaining ownership;
    /// a clean detach without reset never clears an owned PMGR state.
    pub fn record_stop_completed(&mut self, falcon_reset_verified: bool) {
        if falcon_reset_verified {
            *self = Self::Unloaded;
        }
    }

    /// Decide whether Boost 3.0 setup may fall back to the legacy runtime (`Ok(())`) or must
    /// fail setup (`Err(error)`) after a non-Boost-3.0 exit and cleanup attempt.
    ///
    /// Fallback is permitted only when PMGR is not owned and the PMU transport is healthy.
    pub const fn resolve_setup_fallback(
        self,
        transport_unhealthy: bool,
        error: NvStatus,
    ) -> Result<(), NvStatus> {
        if self.is_owned() || transport_unhealthy {
            Err(error)
        } else {
            Ok(())
        }
    }
}

/// Initialize the `PMGR` class `0x28` `GET_STATUS` super-surface request buffer (`0x038690`).
pub fn init_pmgr_channel_status_request(
    cfg: Ina3221Config,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    if out.len() != PMGR_PWR_CHANNEL_STATUS_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    le::idx::zero(out);
    let mut mask = 0u32;
    let mut slots = 0u32;
    for (ch, &mohm) in cfg.shunt_mohm.iter().enumerate() {
        if mohm > 0 {
            mask |= 1 << ch;
            slots = (ch as u32) + 1;
        }
    }
    le::idx::copy(&mut out[..4], &[0x01, 0xff, PMGR_CLASS_PWR_CHANNEL, 0x00]);
    le::idx::put_u32(out, 0x04, slots);
    le::idx::put_u32(out, 0x08, mask);
    le::idx::copy(&mut out[0x0c10..0x0c14], &[0x01, 0xff, 0xff, 0x00]);
    Ok(())
}

/// Parse total board power in milliwatts from a completed `PMGR` class `0x28` `GET_STATUS` buffer.
/// Verifies at least one INA3221 channel reports a sane 12 V bus voltage (`9..=15 V`) so an
/// uninitialized or dead I2C sensor cannot pass as 0 W.
pub fn parse_pmgr_channel_status_mw(cfg: Ina3221Config, status: &[u8]) -> Option<u32> {
    if status.len() != PMGR_PWR_CHANNEL_STATUS_BYTES {
        return None;
    }
    let mut total_mw = 0u32;
    let mut valid_bus = false;
    for (ch, &mohm) in cfg.shunt_mohm.iter().enumerate() {
        if mohm == 0 {
            continue;
        }
        let base = 0x10 + ch * 0x60;
        let pwrmw = le::idx::u32(status, base + 0x0c);
        let volt_uv = le::idx::u32(status, base + 0x14);
        if (9_000_000..=15_000_000).contains(&volt_uv) {
            valid_bus = true;
        }
        total_mw = total_mw.saturating_add(pwrmw);
    }
    if valid_bus && (5_000..=500_000).contains(&total_mw) {
        Some(total_mw)
    } else {
        None
    }
}

/// Sorted ladder of PMU-evaluated Boost 3.0 operating points, anchored at entry 0 = rated boost.
pub struct Boost3Ladder {
    points: [OperatingPoint; MAX_LADDER_POINTS],
    len: usize,
    rated_idx: usize,
}

impl Boost3Ladder {
    pub const fn empty() -> Self {
        let zero_point = OperatingPoint {
            clocks: FllClocks {
                gpc_khz: 0,
                xbar_khz: 0,
                sys_khz: 0,
            },
            rail: LogicRail {
                target_uv: 0,
                minimum_uv: 0,
            },
        };
        Self {
            points: [zero_point; MAX_LADDER_POINTS],
            len: 0,
            rated_idx: 0,
        }
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn rated_idx(&self) -> usize {
        self.rated_idx
    }

    /// The validated rated operating point anchored in this ladder, if populated.
    pub fn rated_point(&self) -> Option<OperatingPoint> {
        self.get(self.rated_idx)
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn get(&self, idx: usize) -> Option<OperatingPoint> {
        if idx < self.len {
            Some(self.points[idx])
        } else {
            None
        }
    }

    /// Highest ladder index whose core clock is at or below `gpc_khz`: where a point that
    /// is already running sits in this ladder. 0 when every point is above it, so the
    /// index never names a faster point than the running one.
    pub fn index_at_or_below(&self, gpc_khz: u32) -> usize {
        self.points
            .iter()
            .take(self.len)
            .rposition(|point| point.clocks.gpc_khz <= gpc_khz)
            .unwrap_or(0)
    }

    /// Highest ladder index at or above the rated index whose target voltage is
    /// `<= min(vrel_uv, MAX_BOOST3_VOLTAGE_UV)`, floored at the rated index (`rated_idx` clamped
    /// to the last populated entry, or `0` if empty).
    ///
    /// The rated index is returned even when its target voltage exceeds the `V_rel` limit
    /// (`min(vrel_uv, MAX_BOOST3_VOLTAGE_UV)`), including when sub-rated entries below it fall
    /// within the limit.
    pub fn cap_index_for_voltage(&self, vrel_uv: u32) -> usize {
        let limit = vrel_uv.min(MAX_BOOST3_VOLTAGE_UV);
        let floor = self.rated_idx.min(self.len.saturating_sub(1));
        let mut best = floor;
        for (idx, pt) in self
            .points
            .iter()
            .enumerate()
            .take(self.len)
            .skip(floor + 1)
        {
            if pt.rail.target_uv <= limit {
                best = idx;
            } else {
                break;
            }
        }
        best
    }

    #[inline(never)]
    pub fn populate_from_curve(
        &mut self,
        rom: &[u8],
        fll: &[u8],
        status: &[u8],
        rated_peak: OperatingPoint,
        factory_delta_khz: i32,
        vrel_uv: u32,
    ) -> Result<usize, NvStatus> {
        let pstates = ClockPstates::from_rom(rom)?;
        let active = pstates.state_by_id(0).ok_or(NvStatus::NOT_SUPPORTED)?;
        let domains = ClockDomains::from_rom(rom)?;
        let programs = ClockPrograms::from_rom(rom)?;
        let gpc_scale = gp107_clock_fll::frequency_scale(fll, GPC2CLK, None)?;
        let (first_prog, last_prog) = domains
            .domains()
            .find(|d| d.index == GPC_DOMAIN)
            .and_then(|d| d.program_range)
            .ok_or(NvStatus::NOT_SUPPORTED)?;

        let delta_mhz = u16::try_from(factory_delta_khz / 1000).unwrap_or(0);
        let gpc_bounds = active.clocks[usize::from(GPC_DOMAIN)];
        let floor_gpc_mhz = gpc_bounds
            .nominal_mhz
            .max(gpc_bounds.min_mhz)
            .max(MIN_SUBRATED_GPC2_MHZ);
        let max_gpc_mhz = gpc_bounds
            .max_mhz
            .saturating_add(delta_mhz)
            .min(MAX_BOOST3_GPC2_MHZ);
        let max_uv = vrel_uv.min(MAX_BOOST3_VOLTAGE_UV);
        let min_uv = rated_peak.rail.minimum_uv;
        let sub_rated_cap = MAX_LADDER_POINTS / 2;

        self.len = 0;
        self.rated_idx = 0;
        let mut len = 0usize;

        programs.visit_vf_programs(&domains, LUT_POINTS, |program| {
            if !(first_prog..=last_prog).contains(&program.program_index) {
                return Ok(());
            }
            let xbar_ratio = programs
                .slave_ratio(program.program_index, XBAR_DOMAIN)
                .ok_or(NvStatus::NOT_SUPPORTED)?;
            let sys_ratio = programs
                .slave_ratio(program.program_index, SYS_DOMAIN)
                .ok_or(NvStatus::NOT_SUPPORTED)?;
            for index in program.first..=program.last {
                let pt = evaluated_point(status, usize::from(index))?;
                if pt.frequency_mhz < floor_gpc_mhz || pt.voltage_uv > rated_peak.rail.target_uv {
                    continue;
                }
                let rounded_gpc_mhz = gpc_scale.round_down(pt.frequency_mhz);
                let gpc_khz = rounded_gpc_mhz.saturating_mul(1000);
                if gpc_khz == 0 || gpc_khz >= rated_peak.clocks.gpc_khz {
                    continue;
                }
                if len > 0 && gpc_khz <= self.points[len - 1].clocks.gpc_khz {
                    continue;
                }
                if len >= sub_rated_cap {
                    break;
                }
                let prev_uv = if len > 0 {
                    self.points[len - 1].rail.target_uv
                } else {
                    min_uv
                };
                let target_uv = pt
                    .voltage_uv
                    .max(min_uv)
                    .max(prev_uv)
                    .min(rated_peak.rail.target_uv);
                let Ok(rounded_u16) = u16::try_from(rounded_gpc_mhz) else {
                    continue;
                };
                let Ok(xbar_khz) = slave_frequency(
                    fll,
                    XBAR2CLK,
                    rounded_u16,
                    xbar_ratio,
                    active.clocks[usize::from(XBAR_DOMAIN)],
                ) else {
                    continue;
                };
                let Ok(sys_khz) = slave_frequency(
                    fll,
                    SYS2CLK,
                    rounded_u16,
                    sys_ratio,
                    active.clocks[usize::from(SYS_DOMAIN)],
                ) else {
                    continue;
                };
                self.points[len] = OperatingPoint {
                    clocks: FllClocks {
                        gpc_khz,
                        xbar_khz,
                        sys_khz,
                    },
                    rail: LogicRail {
                        target_uv,
                        minimum_uv: min_uv,
                    },
                };
                len += 1;
            }
            Ok(())
        })?;

        let rated_idx = len;
        self.points[len] = rated_peak;
        len += 1;

        programs.visit_vf_programs(&domains, LUT_POINTS, |program| {
            if !(first_prog..=last_prog).contains(&program.program_index) {
                return Ok(());
            }
            let xbar_ratio = programs
                .slave_ratio(program.program_index, XBAR_DOMAIN)
                .ok_or(NvStatus::NOT_SUPPORTED)?;
            let sys_ratio = programs
                .slave_ratio(program.program_index, SYS_DOMAIN)
                .ok_or(NvStatus::NOT_SUPPORTED)?;
            for index in program.first..=program.last {
                let pt = evaluated_point(status, usize::from(index))?;
                let target_uv = pt.voltage_uv.max(min_uv);
                if target_uv > max_uv || target_uv < rated_peak.rail.target_uv {
                    continue;
                }
                let eff_mhz = pt.frequency_mhz.saturating_add(delta_mhz).min(max_gpc_mhz);
                let rounded_gpc_mhz = gpc_scale.round_down(eff_mhz);
                let gpc_khz = rounded_gpc_mhz.saturating_mul(1000);
                if gpc_khz <= self.points[len - 1].clocks.gpc_khz {
                    continue;
                }
                if len >= MAX_LADDER_POINTS {
                    break;
                }
                let rounded_u16 =
                    u16::try_from(rounded_gpc_mhz).map_err(|_| NvStatus::INVALID_ARGUMENT)?;
                let xbar_khz = slave_frequency(
                    fll,
                    XBAR2CLK,
                    rounded_u16,
                    xbar_ratio,
                    active.clocks[usize::from(XBAR_DOMAIN)],
                )?;
                let sys_khz = slave_frequency(
                    fll,
                    SYS2CLK,
                    rounded_u16,
                    sys_ratio,
                    active.clocks[usize::from(SYS_DOMAIN)],
                )?;
                self.points[len] = OperatingPoint {
                    clocks: FllClocks {
                        gpc_khz,
                        xbar_khz,
                        sys_khz,
                    },
                    rail: LogicRail {
                        target_uv,
                        minimum_uv: min_uv,
                    },
                };
                len += 1;
            }
            Ok(())
        })?;
        self.len = len;
        self.rated_idx = rated_idx;
        Ok(self.len)
    }
}

/// Validate a candidate live rated operating point against the boot-time frequency bound
/// (`peak_gpc_khz`), the Boost 3.0 voltage ceiling, and the board's VID grid (`vid_valid`).
///
/// The boot-time peak is kept only as a frequency bound; its cold-boot voltage is never
/// substituted back in. Returns `candidate` when valid, or retains `current_rated`.
pub fn select_refreshed_rated_point(
    current_rated: OperatingPoint,
    candidate: Option<OperatingPoint>,
    peak_gpc_khz: u32,
    vid_valid: impl FnOnce(u32) -> bool,
) -> OperatingPoint {
    match candidate {
        Some(live)
            if live.clocks.gpc_khz != 0
                && live.clocks.gpc_khz <= peak_gpc_khz
                && live.clocks.xbar_khz != 0
                && live.clocks.sys_khz != 0
                && live.rail.minimum_uv != 0
                && live.rail.target_uv >= live.rail.minimum_uv
                && live.rail.target_uv <= MAX_BOOST3_VOLTAGE_UV
                && vid_valid(live.rail.target_uv) =>
        {
            live
        }
        _ => current_rated,
    }
}

/// Select the single validated rated operating point shared by acquire, voltage-cap
/// validation, and fail-closed recovery.
///
/// When Boost 3.0 is present, returns the ladder's anchored rated entry (falling back to
/// `stored_rated` only when the ladder is empty), never reverting to the cold-boot
/// `peak_bound`. When Boost 3.0 is absent, returns `peak_bound`.
pub fn select_rated_operating_point(
    peak_bound: OperatingPoint,
    boost3: Option<(&Boost3Ladder, OperatingPoint)>,
) -> OperatingPoint {
    match boost3 {
        Some((ladder, stored_rated)) => ladder.rated_point().unwrap_or(stored_rated),
        None => peak_bound,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PowerHold {
    window: [u64; POWER_HOLD_WINDOW],
    filled: usize,
    next: usize,
    ceiling_khz: u32,
    calm_ticks: u32,
    average_off: bool,
    average_announced: bool,
    steady_ticks: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum AverageFallback {
    OverCeiling = 1,
    SensorFailed = 2,
}

impl Default for PowerHold {
    fn default() -> Self {
        Self::new()
    }
}

impl PowerHold {
    pub const fn new() -> Self {
        Self {
            window: [0; POWER_HOLD_WINDOW],
            filled: 0,
            next: 0,
            ceiling_khz: 0,
            calm_ticks: 0,
            average_off: false,
            average_announced: false,
            steady_ticks: 0,
        }
    }

    pub fn start_session(&mut self) {
        self.window = [0; POWER_HOLD_WINDOW];
        self.filled = 0;
        self.next = 0;
        self.calm_ticks = 0;
        self.steady_ticks = 0;
    }

    pub const fn ceiling_khz(&self) -> u32 {
        self.ceiling_khz
    }

    fn weight(ladder: &Boost3Ladder, idx: usize) -> u64 {
        ladder.get(idx).map_or(0, |point| {
            let mhz = u64::from(point.clocks.gpc_khz / 1000);
            let mv = u64::from(point.rail.target_uv / 1000);
            mhz * mv * mv
        })
    }

    pub fn adjust(
        &mut self,
        ladder: &Boost3Ladder,
        power_mw: u32,
        limit_mw: u32,
        cur_idx: usize,
        target_idx: usize,
        floor_idx: usize,
    ) -> usize {
        self.observe(ladder, power_mw, cur_idx);
        self.decide_peak(ladder, power_mw, limit_mw, cur_idx, target_idx, floor_idx)
    }

    pub fn observe(&mut self, ladder: &Boost3Ladder, power_mw: u32, cur_idx: usize) {
        let here = Self::weight(ladder, cur_idx);
        self.window[self.next] = (u64::from(power_mw) << 32)
            .checked_div(here)
            .unwrap_or(u64::MAX);
        self.next = (self.next + 1) % POWER_HOLD_WINDOW;
        self.filled = (self.filled + 1).min(POWER_HOLD_WINDOW);
        let mean_mw = Self::scaled(ladder, self.mean(), cur_idx);
        if u64::from(power_mw) > mean_mw.saturating_add(u64::from(AVERAGE_HOLD_STEADY_SWING_MW)) {
            self.steady_ticks = 0;
        } else {
            self.steady_ticks = self.steady_ticks.saturating_add(1);
        }
    }

    pub const fn average_steady(&self) -> bool {
        self.steady_ticks >= AVERAGE_HOLD_STEADY_TICKS
    }

    fn peak(&self) -> u64 {
        self.window[..self.filled]
            .iter()
            .copied()
            .max()
            .unwrap_or(u64::MAX)
    }

    fn mean(&self) -> u64 {
        if self.filled == 0 {
            return u64::MAX;
        }
        let sum = self.window[..self.filled]
            .iter()
            .fold(0u64, |sum, &value| sum.saturating_add(value));
        if sum == u64::MAX {
            u64::MAX
        } else {
            sum / self.filled as u64
        }
    }

    fn scaled(ladder: &Boost3Ladder, value: u64, idx: usize) -> u64 {
        let there = Self::weight(ladder, idx);
        if there == 0 {
            u64::MAX
        } else {
            value.saturating_mul(there) >> 32
        }
    }

    fn decide_peak(
        &mut self,
        ladder: &Boost3Ladder,
        power_mw: u32,
        limit_mw: u32,
        cur_idx: usize,
        target_idx: usize,
        floor_idx: usize,
    ) -> usize {
        let peak = self.peak();
        let bound = u64::from(limit_mw.saturating_sub(POWER_HOLD_GUARD_MW));
        let over_now = u64::from(power_mw) > bound;
        self.decide(ladder, over_now, cur_idx, target_idx, floor_idx, |idx| {
            Self::scaled(ladder, peak, idx) <= bound
        })
    }

    fn decide(
        &mut self,
        ladder: &Boost3Ladder,
        over_now: bool,
        cur_idx: usize,
        target_idx: usize,
        floor_idx: usize,
        fits: impl Fn(usize) -> bool,
    ) -> usize {
        let khz = |idx: usize| ladder.get(idx).map_or(0, |point| point.clocks.gpc_khz);
        let mut target = target_idx;
        if over_now {
            if target >= cur_idx && cur_idx > floor_idx {
                target = cur_idx - 1;
            }
            if target < cur_idx {
                self.ceiling_khz = khz(target);
                self.calm_ticks = 0;
            }
            return target;
        }
        let ceiling_idx = if self.ceiling_khz == 0 {
            usize::MAX
        } else {
            ladder.index_at_or_below(self.ceiling_khz)
        };
        if target > cur_idx {
            let mut allowed = target.min(ceiling_idx).max(cur_idx);
            while allowed > cur_idx && !fits(allowed) {
                allowed -= 1;
            }
            target = allowed;
        }
        if self.ceiling_khz != 0 && cur_idx >= ceiling_idx && fits(ceiling_idx.saturating_add(1)) {
            self.calm_ticks = self.calm_ticks.saturating_add(1);
            if self.calm_ticks >= POWER_HOLD_RELAX_TICKS {
                self.calm_ticks = 0;
                self.ceiling_khz = khz(ceiling_idx.saturating_add(1));
            }
        } else {
            self.calm_ticks = 0;
        }
        target
    }

    pub const fn average_active(&self, enabled: bool) -> bool {
        enabled && !self.average_off
    }

    pub fn announce_average(&mut self) -> bool {
        !core::mem::replace(&mut self.average_announced, true)
    }

    pub fn average_sensor_failed(&mut self) -> Option<AverageFallback> {
        (!core::mem::replace(&mut self.average_off, true)).then_some(AverageFallback::SensorFailed)
    }

    pub fn mean_mw(&self, ladder: &Boost3Ladder, cur_idx: usize) -> u32 {
        Self::scaled(ladder, self.mean(), cur_idx).min(u64::from(u32::MAX)) as u32
    }

    pub fn governor_input_mw(&self, ladder: &Boost3Ladder, cur_idx: usize, power_mw: u32) -> u32 {
        self.mean_mw(ladder, cur_idx)
            .max(power_mw.saturating_sub(AVERAGE_HOLD_STEP_DOWN_OVER_MW))
    }

    pub fn decide_average(
        &mut self,
        ladder: &Boost3Ladder,
        power_mw: u32,
        limit_mw: u32,
        cur_idx: usize,
        target_idx: usize,
        floor_idx: usize,
    ) -> (usize, Option<AverageFallback>) {
        if self.average_off {
            let idx = self.decide_peak(ladder, power_mw, limit_mw, cur_idx, target_idx, floor_idx);
            return (idx, None);
        }
        if power_mw > limit_mw.saturating_add(AVERAGE_HOLD_CEILING_OVER_MW) {
            self.average_off = true;
            let idx = self.decide_peak(ladder, power_mw, limit_mw, cur_idx, target_idx, floor_idx);
            return (idx, Some(AverageFallback::OverCeiling));
        }
        if !self.average_steady() {
            let idx = self.decide_peak(ladder, power_mw, limit_mw, cur_idx, target_idx, floor_idx);
            return (idx, None);
        }
        let (peak, mean) = (self.peak(), self.mean());
        let limit = u64::from(limit_mw);
        let over_now = power_mw > limit_mw.saturating_add(AVERAGE_HOLD_STEP_DOWN_OVER_MW)
            || Self::scaled(ladder, mean, cur_idx) > limit;
        let one_bin = target_idx.min(cur_idx.saturating_add(1));
        let idx = self.decide(ladder, over_now, cur_idx, one_bin, floor_idx, |idx| {
            Self::scaled(ladder, mean, idx) <= limit
                && Self::scaled(ladder, peak, idx) <= limit + u64::from(AVERAGE_HOLD_PEAK_OVER_MW)
        });
        (idx, None)
    }
}

/// Closed-loop Boost 3.0 index governor respecting VBIOS voltage, power, and thermal caps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boost3Governor {
    current_idx: usize,
    consecutive_failures: u32,
    session_failures: u32,
    good_since_failure: u32,
    in_recovery: bool,
    latched_rated: bool,
    floor_over_limit_ticks: u32,
    power_limit_unmet: bool,
    retry_at_ns: u64,
    transition_retries: u32,
    step_up_headroom_mw: u32,
}

impl Default for Boost3Governor {
    fn default() -> Self {
        Self::new()
    }
}

impl Boost3Governor {
    pub const fn new() -> Self {
        Self {
            current_idx: 0,
            consecutive_failures: 0,
            session_failures: 0,
            good_since_failure: 0,
            in_recovery: false,
            latched_rated: false,
            floor_over_limit_ticks: 0,
            power_limit_unmet: false,
            retry_at_ns: 0,
            transition_retries: 0,
            step_up_headroom_mw: BOOST3_STEP_UP_HEADROOM_MW,
        }
    }

    pub fn set_step_up_headroom_mw(&mut self, headroom_mw: u32) {
        self.step_up_headroom_mw = headroom_mw.min(BOOST3_STEP_UP_HEADROOM_MW);
    }

    pub const fn current_idx(&self) -> usize {
        self.current_idx
    }

    pub const fn is_latched(&self) -> bool {
        self.latched_rated
    }

    pub const fn consecutive_failures(&self) -> u32 {
        self.consecutive_failures
    }

    pub const fn session_failures(&self) -> u32 {
        self.session_failures
    }

    pub const fn is_power_limit_unmet(&self) -> bool {
        self.power_limit_unmet
    }

    pub fn reset(&mut self) {
        self.reset_at(0);
    }

    pub fn reset_at(&mut self, rated_idx: usize) {
        self.current_idx = rated_idx;
        self.consecutive_failures = 0;
        self.session_failures = 0;
        self.good_since_failure = 0;
        self.in_recovery = false;
        self.latched_rated = false;
        self.floor_over_limit_ticks = 0;
        self.power_limit_unmet = false;
        self.retry_at_ns = 0;
        self.transition_retries = 0;
    }

    pub fn arm_transition_retry(&mut self, now_ns: u64) -> bool {
        if !self.latched_rated
            || self.transition_retries >= BOOST3_MAX_TRANSITION_RETRIES
            || self.session_failures >= BOOST3_MAX_SESSION_FAILURES
        {
            return false;
        }
        self.retry_at_ns = now_ns
            .wrapping_add(BOOST3_TRANSITION_RETRY_COOLOFF_NS)
            .max(1);
        true
    }

    pub const fn transition_retry_armed(&self) -> bool {
        self.retry_at_ns != 0
    }

    pub const fn transition_retries(&self) -> u32 {
        self.transition_retries
    }

    pub fn transition_retry_due(&mut self, now_ns: u64, rated_idx: usize) -> bool {
        if !self.latched_rated || self.retry_at_ns == 0 {
            return false;
        }
        if now_ns.wrapping_sub(self.retry_at_ns) >= u64::MAX / 2 {
            return false;
        }
        self.retry_at_ns = 0;
        self.transition_retries = self.transition_retries.saturating_add(1);
        self.latched_rated = false;
        self.in_recovery = true;
        self.good_since_failure = 0;
        self.consecutive_failures = 0;
        self.current_idx = rated_idx;
        self.floor_over_limit_ticks = 0;
        self.power_limit_unmet = false;
        true
    }

    /// Update the governor when hardware raises to the rated point (`rated_idx`).
    ///
    /// Returns `true` when the fast governor tick should be enabled (fresh unlatched session).
    /// When the governor is already latched for the active CUDA reference (for example, a
    /// demand tick re-raising after `FailClosedOutcome::RestoredToBaseline` while the
    /// permanent CUDA reference is still held), keeps the latch and fault history intact,
    /// aligns `current_idx` with `rated_idx`, and returns `false` so the fast tick stays off
    /// until the explicit release boundary (`reset_at`).
    pub fn on_raise_at(&mut self, rated_idx: usize) -> bool {
        if self.latched_rated {
            self.current_idx = rated_idx;
            return false;
        }
        self.reset_at(rated_idx);
        true
    }

    /// The ladder was rebuilt: `idx` is where the running point now sits. Indices are only
    /// meaningful within one ladder, so the governor's position has to follow a rebuild
    /// or its next step starts from a different point than the hardware is at. The fault
    /// and recovery history is kept.
    pub fn rebase(&mut self, idx: usize) {
        self.current_idx = idx;
    }

    /// Record a clock/voltage transition RPC error and latch the current context at rated.
    pub fn record_transition_failure(&mut self) {
        self.record_transition_failure_at(0);
    }

    pub fn record_transition_failure_at(&mut self, rated_idx: usize) {
        self.current_idx = self.current_idx.min(rated_idx);
        self.consecutive_failures = self.consecutive_failures.saturating_add(1);
        self.session_failures = self.session_failures.saturating_add(1);
        self.good_since_failure = 0;
        self.in_recovery = true;
        self.latched_rated = true;
        self.floor_over_limit_ticks = 0;
        self.power_limit_unmet = false;
        self.retry_at_ns = 0;
    }

    /// Advance one Boost 3.0 tick with explicit fail-closed fault tracking and bounded recovery.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_floor(
        &mut self,
        temp_c: Option<u32>,
        power_mw: Option<u32>,
        fault: Boost3FaultKind,
        ladder_len: usize,
        rated_idx: usize,
        floor_idx: usize,
        cap_idx: usize,
        power_limit_mw: u32,
        thermal_target_c: u32,
        thermal_denied: bool,
    ) -> Boost3StepOutcome {
        let max_idx = ladder_len.saturating_sub(1);
        let rated = rated_idx.min(max_idx);
        let floor = floor_idx.min(rated);
        let safe_idx = self.current_idx.min(rated);
        if self.latched_rated {
            self.current_idx = safe_idx;
            self.floor_over_limit_ticks = 0;
            self.power_limit_unmet = false;
            return Boost3StepOutcome {
                target_idx: safe_idx,
                fail_closed: true,
                latched: true,
                newly_latched: false,
                recovered: false,
                power_limit_unmet: false,
                power_limit_unmet_entered: false,
            };
        }
        let has_fault = fault != Boost3FaultKind::None || temp_c.is_none() || power_mw.is_none();
        if has_fault {
            self.current_idx = safe_idx;
            self.consecutive_failures = self.consecutive_failures.saturating_add(1);
            self.session_failures = self.session_failures.saturating_add(1);
            self.good_since_failure = 0;
            self.in_recovery = true;
            self.floor_over_limit_ticks = 0;
            self.power_limit_unmet = false;
            let newly_latched = self.consecutive_failures >= BOOST3_MAX_CONSECUTIVE_FAILURES
                || self.session_failures >= BOOST3_MAX_SESSION_FAILURES
                || fault == Boost3FaultKind::TransitionError;
            if newly_latched {
                self.latched_rated = true;
            }
            return Boost3StepOutcome {
                target_idx: safe_idx,
                fail_closed: true,
                latched: self.latched_rated,
                newly_latched,
                recovered: false,
                power_limit_unmet: false,
                power_limit_unmet_entered: false,
            };
        }
        // After the fault accounting above: a fault seen while the ladder has one point, or
        // while the thermal guard denies boost, still counts toward the latch. A clean tick
        // is not one of those faults, so it breaks the consecutive streak. The session
        // total and the denial are left as they are.
        if ladder_len <= 1 || thermal_denied {
            self.consecutive_failures = 0;
            self.current_idx = safe_idx;
            self.floor_over_limit_ticks = 0;
            self.power_limit_unmet = false;
            return Boost3StepOutcome {
                target_idx: safe_idx,
                fail_closed: thermal_denied,
                latched: self.latched_rated,
                newly_latched: false,
                recovered: false,
                power_limit_unmet: false,
                power_limit_unmet_entered: false,
            };
        }

        let (Some(temp_c), Some(power_mw)) = (temp_c, power_mw) else {
            self.current_idx = safe_idx;
            self.floor_over_limit_ticks = 0;
            self.power_limit_unmet = false;
            return Boost3StepOutcome {
                target_idx: safe_idx,
                fail_closed: true,
                latched: self.latched_rated,
                newly_latched: false,
                recovered: false,
                power_limit_unmet: false,
                power_limit_unmet_entered: false,
            };
        };

        self.consecutive_failures = 0;
        let mut recovered = false;
        if self.in_recovery {
            self.good_since_failure = self.good_since_failure.saturating_add(1);
            if self.good_since_failure < BOOST3_RECOVERY_GOOD_SAMPLES {
                self.current_idx = safe_idx;
                self.floor_over_limit_ticks = 0;
                self.power_limit_unmet = false;
                return Boost3StepOutcome {
                    target_idx: safe_idx,
                    fail_closed: false,
                    latched: false,
                    newly_latched: false,
                    recovered: false,
                    power_limit_unmet: false,
                    power_limit_unmet_entered: false,
                };
            }
            self.in_recovery = false;
            recovered = true;
        }

        let cap = cap_idx.clamp(rated, max_idx);
        let cur = self.current_idx.min(max_idx);

        let next = if power_mw > power_limit_mw.saturating_add(25_000) {
            if cur > rated {
                rated
            } else {
                let over_mw = power_mw - power_limit_mw;
                let drop_bins = ((over_mw / 8_000) as usize).clamp(4, 8);
                cur.saturating_sub(drop_bins).max(floor).min(cap)
            }
        } else if power_mw > power_limit_mw {
            let over_mw = power_mw - power_limit_mw;
            let drop_bins = ((over_mw / 8_000) as usize).clamp(1, 6);
            cur.saturating_sub(drop_bins).max(floor).min(cap)
        } else if temp_c >= thermal_target_c {
            cur.saturating_sub(2).max(floor).min(cap)
        } else if cur > cap {
            cap
        } else if cur < floor {
            floor
        } else if power_mw <= power_limit_mw.saturating_sub(self.step_up_headroom_mw)
            && temp_c <= thermal_target_c.saturating_sub(2)
            && cur < cap
        {
            let headroom = power_limit_mw - power_mw;
            let mut step_up = if headroom >= 80_000 {
                6
            } else if headroom >= 35_000 {
                2
            } else {
                1
            };
            if cur < rated && temp_c.saturating_add(4) > thermal_target_c {
                step_up = step_up.min(2);
            }
            cur.saturating_add(step_up).min(cap)
        } else {
            cur
        };

        let (power_limit_unmet, power_limit_unmet_entered) =
            if cur == floor && next == floor && power_mw > power_limit_mw {
                self.floor_over_limit_ticks = self.floor_over_limit_ticks.saturating_add(1);
                let unmet = self.floor_over_limit_ticks >= BOOST3_FLOOR_LIMIT_UNMET_TICKS;
                let entered = unmet && !self.power_limit_unmet;
                self.power_limit_unmet = unmet;
                (unmet, entered)
            } else {
                self.floor_over_limit_ticks = 0;
                self.power_limit_unmet = false;
                (false, false)
            };

        self.current_idx = next;
        Boost3StepOutcome {
            target_idx: next,
            fail_closed: false,
            latched: false,
            newly_latched: false,
            recovered,
            power_limit_unmet,
            power_limit_unmet_entered,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_checked(
        &mut self,
        temp_c: Option<u32>,
        power_mw: Option<u32>,
        fault: Boost3FaultKind,
        ladder_len: usize,
        cap_idx: usize,
        power_limit_mw: u32,
        thermal_target_c: u32,
        thermal_denied: bool,
    ) -> Boost3StepOutcome {
        self.step_with_floor(
            temp_c,
            power_mw,
            fault,
            ladder_len,
            0,
            0,
            cap_idx,
            power_limit_mw,
            thermal_target_c,
            thermal_denied,
        )
    }

    /// Advance one Boost 3.0 tick and return the target ladder index (`0` = rated boost).
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        temp_c: Option<u32>,
        power_mw: Option<u32>,
        ladder_len: usize,
        cap_idx: usize,
        power_limit_mw: u32,
        thermal_target_c: u32,
        thermal_denied: bool,
    ) -> usize {
        self.step_checked(
            temp_c,
            power_mw,
            Boost3FaultKind::None,
            ladder_len,
            cap_idx,
            power_limit_mw,
            thermal_target_c,
            thermal_denied,
        )
        .target_idx
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    fn test_point(gpc_khz: u32, target_uv: u32) -> OperatingPoint {
        OperatingPoint {
            clocks: FllClocks {
                gpc_khz,
                xbar_khz: gpc_khz - 100_000,
                sys_khz: gpc_khz - 300_000,
            },
            rail: LogicRail {
                target_uv,
                minimum_uv: 775_000,
            },
        }
    }

    #[test]
    fn a_half_applied_raise_is_stepped_down_for_real() {
        let rated = test_point(3_164_000, 843_750);
        let boosted = test_point(3_746_000, 1_050_000);

        // The rail is raised, then the FLL request fails: the cache must not stay at rated.
        let mut cur = rated;
        let mut log = std::vec::Vec::new();
        let failed = track_transition(&mut log, &mut cur, boosted, |log, from, to| {
            assert_eq!((from, to), (rated, boosted));
            log.push("raise rail");
            Err(NvStatus::NOT_SUPPORTED)
        });
        assert_eq!(failed, Err(NvStatus::NOT_SUPPORTED));
        assert_eq!(cur, boosted);
        assert!(above_rated(cur, rated));

        // So the fail-closed step-down issues a real transition instead of "already at rated".
        let out = execute_fail_closed_step_down(
            &mut log,
            &mut cur,
            rated,
            |_| false,
            |log, to| {
                assert_eq!(to, rated);
                log.push("transition to rated");
                Ok(())
            },
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_| unreachable!(),
        );
        assert_eq!(out, FailClosedOutcome::SteppedToRated);
        assert_eq!(cur, rated);
        assert_eq!(log, std::vec!["raise rail", "transition to rated"]);

        // A failed step down keeps the higher point; success records the target.
        let mut cur = boosted;
        assert!(track_transition(&mut (), &mut cur, rated, |_, _, _| Err(NvStatus(0x40))).is_err());
        assert_eq!(cur, boosted);
        assert_eq!(
            track_transition(&mut (), &mut cur, rated, |_, _, _| Ok(())),
            Ok(())
        );
        assert_eq!(cur, rated);

        // Mixed fields: each takes the higher value.
        let mixed = unverified_point(
            test_point(3_746_000, 843_750),
            test_point(3_164_000, 1_050_000),
        );
        assert_eq!(mixed, test_point(3_746_000, 1_050_000));
    }

    #[test]
    fn an_unconfirmed_step_down_asks_for_retirement() {
        let rated = test_point(3_164_000, 843_750);
        let boosted = test_point(3_746_000, 1_050_000);
        let dead = |_: &mut ()| -> Result<(), NvStatus> { Err(NvStatus(0x40)) };

        // Every request is rejected with the transport alive: nothing was confirmed.
        let mut cur = boosted;
        let out = execute_fail_closed_step_down(
            &mut (),
            &mut cur,
            rated,
            |_| false,
            |_, _| Err(NvStatus::NOT_SUPPORTED),
            |_, _| Err(NvStatus::NOT_SUPPORTED),
            |_, _| unreachable!(),
            dead,
        );
        assert_eq!(out.unconfirmed(), Some(NvStatus::NOT_SUPPORTED));
        assert_eq!(cur, boosted);

        // The transport dies above rated: no request can be issued at all.
        let mut cur = boosted;
        let out = execute_fail_closed_step_down(
            &mut (),
            &mut cur,
            rated,
            |_| true,
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_| unreachable!(),
        );
        assert_eq!(out.unconfirmed(), Some(NvStatus(0x40)));

        // The transport dies at rated: nothing to step down, no retirement.
        let mut cur = rated;
        let out = execute_fail_closed_step_down(
            &mut (),
            &mut cur,
            rated,
            |_| true,
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_| unreachable!(),
        );
        assert_eq!(out, FailClosedOutcome::AlreadyAtRated);
        assert_eq!(out.unconfirmed(), None);

        // Confirmed outcomes, including the baseline restore, ask for nothing.
        for confirmed in [
            FailClosedOutcome::SteppedToRated,
            FailClosedOutcome::SteppedToRatedTwoPhase(NvStatus::NOT_SUPPORTED),
            FailClosedOutcome::RestoredToBaseline(NvStatus::NOT_SUPPORTED),
        ] {
            assert_eq!(confirmed.unconfirmed(), None);
        }
    }

    fn eight_point_ladder() -> (Boost3Ladder, usize) {
        let mut ladder = Boost3Ladder::empty();
        let khz = [
            3_189_000u32,
            3_518_000,
            3_720_000,
            3_872_000,
            3_898_000,
            3_923_000,
            3_948_000,
            3_974_000,
        ];
        let uv = [
            831_250u32, 881_250, 943_750, 1_025_000, 1_031_250, 1_043_750, 1_050_000, 1_050_000,
        ];
        for i in 0..khz.len() {
            ladder.points[i] = test_point(khz[i], uv[i]);
        }
        ladder.len = khz.len();
        ladder.rated_idx = 0;
        (ladder, 0)
    }

    #[test]
    fn governor_retries_after_one_failed_step_and_a_cool_off() {
        let (ladder, rated_idx) = eight_point_ladder();
        let len = ladder.len();
        let cap = len - 1;
        let limit = 250_000;
        let mut gov = Boost3Governor::new();
        assert!(gov.on_raise_at(rated_idx));
        gov.rebase(5);
        let step = |gov: &mut Boost3Governor, mw: u32| {
            gov.step_with_floor(
                Some(60),
                Some(mw),
                Boost3FaultKind::None,
                len,
                rated_idx,
                rated_idx,
                cap,
                limit,
                83,
                false,
            )
        };
        assert!(step(&mut gov, 137_000).target_idx > 5);
        gov.rebase(6);
        assert_eq!(step(&mut gov, 252_000).target_idx, 5);

        let t_fail = 53_375_700_000_000u64;
        gov.record_transition_failure_at(rated_idx);
        assert!(gov.is_latched());
        assert_eq!(gov.current_idx(), rated_idx);
        assert!(!gov.transition_retry_armed());
        assert!(!gov.transition_retry_due(t_fail + 3_600_000_000_000, rated_idx));
        assert!(gov.arm_transition_retry(t_fail));

        let outcome = step(&mut gov, 137_000);
        assert!(outcome.fail_closed && outcome.latched);
        assert_eq!(outcome.target_idx, rated_idx);
        assert!(!gov.transition_retry_due(t_fail + 1_000_000_000, rated_idx));
        assert!(
            !gov.transition_retry_due(t_fail + BOOST3_TRANSITION_RETRY_COOLOFF_NS - 1, rated_idx)
        );
        assert!(gov.is_latched());

        assert!(gov.transition_retry_due(t_fail + BOOST3_TRANSITION_RETRY_COOLOFF_NS, rated_idx));
        assert!(!gov.is_latched());
        assert_eq!(gov.transition_retries(), 1);
        assert_eq!(gov.current_idx(), rated_idx);
        let first = step(&mut gov, 137_000);
        assert!(!first.fail_closed);
        assert_eq!(first.target_idx, rated_idx);
        let second = step(&mut gov, 137_000);
        assert!(second.recovered);
        assert!(second.target_idx > rated_idx);
        let mut top = second.target_idx;
        for _ in 0..20 {
            top = step(&mut gov, 137_000).target_idx;
            assert!(top <= cap);
        }
        assert_eq!(top, cap);
        assert!(step(&mut gov, 258_000).target_idx < cap);

        let mut now = t_fail;
        for retry in 1..BOOST3_MAX_TRANSITION_RETRIES {
            now += 60_000_000_000;
            gov.record_transition_failure_at(rated_idx);
            assert!(gov.arm_transition_retry(now), "retry {retry}");
            assert!(gov.transition_retry_due(now + BOOST3_TRANSITION_RETRY_COOLOFF_NS, rated_idx));
        }
        gov.record_transition_failure_at(rated_idx);
        assert!(!gov.arm_transition_retry(now + 120_000_000_000));
        assert!(!gov.transition_retry_due(u64::MAX / 4, rated_idx));
        assert!(gov.is_latched());
        assert!(!gov.on_raise_at(rated_idx));
        gov.reset_at(rated_idx);
        assert_eq!(gov.transition_retries(), 0);
        assert!(!gov.is_latched());
    }

    #[test]
    fn governor_retry_is_only_for_a_latched_transition_failure() {
        let mut gov = Boost3Governor::new();
        gov.reset_at(0);
        assert!(!gov.arm_transition_retry(1_000));
        assert!(!gov.transition_retry_due(u64::MAX / 4, 0));
        for _ in 0..BOOST3_MAX_SESSION_FAILURES {
            gov.record_transition_failure_at(0);
        }
        assert!(!gov.arm_transition_retry(1_000));
        assert!(gov.is_latched());
    }

    fn loaded_mw(ladder: &Boost3Ladder, at_5_mw: u64, idx: usize) -> u32 {
        let w = |i: usize| {
            let p = ladder.get(i).unwrap();
            u64::from(p.clocks.gpc_khz / 1000) * u64::from(p.rail.target_uv / 1000).pow(2)
        };
        (at_5_mw * w(idx) / w(5)) as u32
    }

    fn hold_governor_step(gov: &mut Boost3Governor, len: usize, mw: u32) -> usize {
        gov.step_with_floor(
            Some(60),
            Some(mw),
            Boost3FaultKind::None,
            len,
            0,
            0,
            len - 1,
            250_000,
            83,
            false,
        )
        .target_idx
    }

    fn hold_tick(gov: &mut Boost3Governor, hold: &mut PowerHold, ladder: &Boost3Ladder, mw: u32) {
        let cur = gov.current_idx();
        let chosen = hold_governor_step(gov, ladder.len(), mw);
        let held = hold.adjust(ladder, mw, 250_000, cur, chosen, 0);
        assert!(held <= chosen, "the hold never raises");
        if held < chosen {
            gov.rebase(held);
        }
    }

    #[test]
    fn power_hold_does_not_climb_on_the_lulls_of_a_pulsing_load() {
        let (ladder, rated_idx) = eight_point_ladder();
        let limit = 250_000u32;
        let on_mw = |idx: usize| loaded_mw(&ladder, 244_000, idx);
        assert!(on_mw(6) > limit - POWER_HOLD_GUARD_MW && on_mw(7) > limit);

        let mut bare = Boost3Governor::new();
        bare.reset_at(rated_idx);
        let mut bare_over = 0;
        for n in 0..300 {
            let on = n % 2 == 1;
            let mw = if on {
                on_mw(bare.current_idx())
            } else {
                137_000
            };
            bare_over += u32::from(on && mw > limit);
            hold_governor_step(&mut bare, ladder.len(), mw);
        }
        assert!(
            bare_over > 20,
            "the governor alone goes over again and again: {bare_over}"
        );

        let mut gov = Boost3Governor::new();
        gov.reset_at(rated_idx);
        let mut hold = PowerHold::new();
        let mut worst = 0;
        for n in 0..300 {
            let on = n % 2 == 1;
            let mw = if on {
                on_mw(gov.current_idx())
            } else {
                137_000
            };
            if on {
                worst = worst.max(mw);
            }
            hold_tick(&mut gov, &mut hold, &ladder, mw);
        }
        assert!(
            worst <= limit - POWER_HOLD_GUARD_MW,
            "worst sample {worst} mW"
        );
        assert_eq!(gov.current_idx(), 5);
    }

    fn ten_point_ladder() -> Boost3Ladder {
        let mut ladder = Boost3Ladder::empty();
        let points = [
            (3_720_000u32, 950_000u32),
            (3_746_000, 962_000),
            (3_770_000, 975_000),
            (3_796_000, 981_000),
            (3_822_000, 993_000),
            (3_846_000, 1_000_000),
            (3_872_000, 1_012_000),
            (3_898_000, 1_031_000),
            (3_922_000, 1_043_000),
            (3_948_000, 1_050_000),
        ];
        for (i, (khz, uv)) in points.into_iter().enumerate() {
            ladder.points[i] = test_point(khz, uv);
        }
        ladder.len = points.len();
        ladder.rated_idx = 0;
        ladder
    }

    fn burn_mw(ladder: &Boost3Ladder, at_0_mw: u64, idx: usize) -> u32 {
        let w = |i: usize| {
            let p = ladder.get(i).unwrap();
            u64::from(p.clocks.gpc_khz / 1000) * u64::from(p.rail.target_uv / 1000).pow(2)
        };
        (at_0_mw * w(idx) / w(0)) as u32
    }

    fn average_tick(
        gov: &mut Boost3Governor,
        hold: &mut PowerHold,
        ladder: &Boost3Ladder,
        mw: u32,
    ) -> Option<AverageFallback> {
        let cur = gov.current_idx();
        hold.observe(ladder, mw, cur);
        let active = hold.average_active(true) && hold.average_steady();
        gov.set_step_up_headroom_mw(if active {
            0
        } else {
            BOOST3_STEP_UP_HEADROOM_MW
        });
        let input = if active {
            hold.governor_input_mw(ladder, cur, mw)
        } else {
            mw
        };
        let chosen = hold_governor_step(gov, ladder.len(), input);
        let (held, fallback) = hold.decide_average(ladder, mw, 250_000, cur, chosen, 0);
        assert!(held <= chosen, "the hold never raises");
        if held < chosen {
            gov.rebase(held);
        }
        fallback
    }

    #[test]
    fn average_hold_takes_the_bin_the_peak_hold_refuses_on_a_steady_load() {
        let ladder = ten_point_ladder();
        assert!((248_000..249_000).contains(&burn_mw(&ladder, 240_500, 1)));
        assert!(burn_mw(&ladder, 240_500, 2) > 250_000);

        let mut gov = Boost3Governor::new();
        let mut hold = PowerHold::new();
        for _ in 0..300 {
            let mw = burn_mw(&ladder, 240_500, gov.current_idx());
            hold_tick(&mut gov, &mut hold, &ladder, mw);
        }
        assert_eq!(gov.current_idx(), 0, "the peak hold is unchanged");

        let mut gov = Boost3Governor::new();
        let mut hold = PowerHold::new();
        let mut worst = 0;
        for _ in 0..600 {
            let mw = burn_mw(&ladder, 240_500, gov.current_idx());
            worst = worst.max(mw);
            assert_eq!(average_tick(&mut gov, &mut hold, &ladder, mw), None);
        }
        assert_eq!(gov.current_idx(), 1);
        assert!(
            worst <= 250_000,
            "a steady load never reads over the limit: {worst}"
        );
    }

    #[test]
    fn average_hold_tolerates_readings_over_the_limit_while_the_mean_is_under_it() {
        let ladder = ten_point_ladder();
        let mut gov = Boost3Governor::new();
        let mut hold = PowerHold::new();
        let (mut over, mut worst, mut sum, mut count) = (0u32, 0u32, 0u64, 0u64);
        for n in 0..900u32 {
            let base = burn_mw(&ladder, 240_500, gov.current_idx());
            let mw = if n % 2 == 0 {
                base + 4_000
            } else {
                base - 4_000
            };
            assert_eq!(average_tick(&mut gov, &mut hold, &ladder, mw), None);
            if n >= 400 {
                over += u32::from(mw > 250_000);
                worst = worst.max(mw);
                sum += u64::from(mw);
                count += 1;
            }
        }
        assert_eq!(gov.current_idx(), 1);
        assert!(over > 100, "readings over the limit: {over}");
        assert!(sum / count <= 250_000, "mean {}", sum / count);
        assert!(
            worst <= 250_000 + AVERAGE_HOLD_STEP_DOWN_OVER_MW,
            "worst {worst}"
        );
    }

    #[test]
    fn average_hold_bounds_the_peaks_of_a_pulsing_load() {
        let ladder = ten_point_ladder();
        let run = |average: bool| {
            let mut gov = Boost3Governor::new();
            let mut hold = PowerHold::new();
            let mut worst = 0;
            let mut fallbacks = 0;
            for n in 0..600 {
                let mw = if n % 2 == 1 {
                    burn_mw(&ladder, 232_000, gov.current_idx())
                } else {
                    137_000
                };
                if n >= 50 {
                    worst = worst.max(mw);
                }
                if average {
                    let over = mw > 250_000 + AVERAGE_HOLD_CEILING_OVER_MW;
                    match average_tick(&mut gov, &mut hold, &ladder, mw) {
                        Some(AverageFallback::OverCeiling) => {
                            assert!(over && fallbacks == 0, "tick {n}: {mw}");
                            fallbacks += 1;
                        }
                        other => assert_eq!(other, None),
                    }
                    assert_eq!(hold.average_active(true), fallbacks == 0);
                    assert!(
                        !over || fallbacks == 1,
                        "tick {n}: {mw} did not end averaging"
                    );
                } else {
                    hold_tick(&mut gov, &mut hold, &ladder, mw);
                }
            }
            (gov.current_idx(), worst, fallbacks)
        };
        let (peak_idx, peak_worst, _) = run(false);
        let (average_idx, average_worst, fallbacks) = run(true);
        assert_eq!(fallbacks, 1, "the overshoot at the start ends averaging");
        assert!(peak_worst <= 250_000 - POWER_HOLD_GUARD_MW);
        assert_eq!(average_idx, peak_idx);
        assert_eq!(average_worst, peak_worst);
    }

    #[test]
    fn average_hold_does_not_average_on_a_load_with_bursts() {
        let ladder = ten_point_ladder();
        let mut gov = Boost3Governor::new();
        let mut hold = PowerHold::new();
        let mut worst = 0;
        for n in 0..3_000u32 {
            let base = burn_mw(&ladder, 236_000, gov.current_idx());
            let mw = if n % 25 == 24 { base + 10_000 } else { base };
            assert_eq!(average_tick(&mut gov, &mut hold, &ladder, mw), None);
            assert!(!hold.average_steady());
            if n >= 50 {
                worst = worst.max(mw);
            }
        }
        assert!(worst <= 250_000, "worst {worst}");
    }

    #[test]
    fn average_hold_starts_after_30_s_steady_and_a_swing_puts_it_back() {
        let ladder = ten_point_ladder();
        let mut gov = Boost3Governor::new();
        let mut hold = PowerHold::new();
        for n in 0..AVERAGE_HOLD_STEADY_TICKS - 1 {
            let mw = burn_mw(&ladder, 240_500, gov.current_idx());
            average_tick(&mut gov, &mut hold, &ladder, mw);
            assert!(!hold.average_steady(), "tick {n}");
        }
        assert_eq!(gov.current_idx(), 0);
        for _ in 0..200 {
            let mw = burn_mw(&ladder, 240_500, gov.current_idx());
            average_tick(&mut gov, &mut hold, &ladder, mw);
        }
        assert!(hold.average_steady());
        assert_eq!(gov.current_idx(), 1);
        let mw = burn_mw(&ladder, 240_500, 1) + 7_000;
        assert!(mw <= 257_000);
        assert_eq!(average_tick(&mut gov, &mut hold, &ladder, mw), None);
        assert!(!hold.average_steady() && hold.average_active(true));
        assert_eq!(gov.current_idx(), 0);
    }

    #[test]
    fn average_hold_falls_back_to_the_peak_hold_above_the_ceiling() {
        let ladder = ten_point_ladder();
        let settled = || {
            let mut gov = Boost3Governor::new();
            let mut hold = PowerHold::new();
            for _ in 0..400 {
                let mw = burn_mw(&ladder, 240_500, gov.current_idx());
                average_tick(&mut gov, &mut hold, &ladder, mw);
            }
            assert_eq!(gov.current_idx(), 1);
            assert!(hold.average_steady());
            (gov, hold)
        };
        let (mut gov, mut hold) = settled();
        assert_eq!(
            average_tick(&mut gov, &mut hold, &ladder, 257_000),
            None,
            "exactly the ceiling is not over it"
        );
        assert!(hold.average_active(true));
        let (mut gov, mut hold) = settled();
        assert_eq!(
            average_tick(&mut gov, &mut hold, &ladder, 257_001),
            Some(AverageFallback::OverCeiling)
        );
        assert_eq!(gov.current_idx(), 0, "the tick that trips steps down");
        assert!(!hold.average_active(true));
        let mut worst = 0;
        for _ in 0..300 {
            let mw = burn_mw(&ladder, 240_500, gov.current_idx());
            worst = worst.max(mw);
            assert_eq!(average_tick(&mut gov, &mut hold, &ladder, mw), None);
        }
        assert_eq!(gov.current_idx(), 0, "the peak hold's answer");
        assert!(worst <= 250_000 - POWER_HOLD_GUARD_MW);
        hold.start_session();
        assert!(!hold.average_active(true));
    }

    #[test]
    fn average_hold_ends_on_a_reading_over_the_ceiling_before_it_ever_averaged() {
        let ladder = ten_point_ladder();
        let mut gov = Boost3Governor::new();
        let mut hold = PowerHold::new();
        for _ in 0..5 {
            assert_eq!(average_tick(&mut gov, &mut hold, &ladder, 200_000), None);
        }
        assert!(!hold.average_steady());
        assert_eq!(
            average_tick(&mut gov, &mut hold, &ladder, 257_001),
            Some(AverageFallback::OverCeiling)
        );
        assert!(!hold.average_active(true));
        for _ in 0..400 {
            let mw = burn_mw(&ladder, 240_500, gov.current_idx());
            assert_eq!(average_tick(&mut gov, &mut hold, &ladder, mw), None);
        }
        assert_eq!(
            gov.current_idx(),
            0,
            "the peak hold's point, never the extra bin"
        );
    }

    #[test]
    fn average_hold_ends_on_a_failed_sensor_and_reports_each_thing_once() {
        let mut hold = PowerHold::new();
        assert!(!hold.average_active(false));
        assert!(hold.average_active(true));
        assert!(hold.announce_average());
        assert!(!hold.announce_average());
        assert_eq!(
            hold.average_sensor_failed(),
            Some(AverageFallback::SensorFailed)
        );
        assert_eq!(hold.average_sensor_failed(), None);
        assert!(!hold.average_active(true));
    }

    #[test]
    fn governor_step_up_headroom_defaults_to_12_w_and_cannot_be_widened() {
        let ladder = ten_point_ladder();
        let mut gov = Boost3Governor::new();
        assert_eq!(hold_governor_step(&mut gov, ladder.len(), 238_001), 0);
        assert_eq!(hold_governor_step(&mut gov, ladder.len(), 238_000), 1);
        gov.rebase(0);
        gov.set_step_up_headroom_mw(0);
        assert_eq!(hold_governor_step(&mut gov, ladder.len(), 250_000), 1);
        gov.rebase(0);
        gov.set_step_up_headroom_mw(50_000);
        assert_eq!(hold_governor_step(&mut gov, ladder.len(), 238_000), 1);
    }

    #[test]
    fn power_hold_remembers_the_ceiling_for_the_next_job() {
        let (ladder, rated_idx) = eight_point_ladder();
        let limit = 250_000u32;
        let mut hold = PowerHold::new();
        let run_job = |hold: &mut PowerHold| {
            let mut gov = Boost3Governor::new();
            gov.reset_at(rated_idx);
            hold.start_session();
            let mut over = 0;
            for n in 0..150 {
                let full = loaded_mw(&ladder, 244_000, gov.current_idx());
                let mw = if n < 5 { full / 5 } else { full };
                over += u32::from(mw > limit);
                hold_tick(&mut gov, hold, &ladder, mw);
            }
            (over, gov.current_idx())
        };
        let (first_over, first_idx) = run_job(&mut hold);
        assert_eq!(
            first_over, 1,
            "the first job meets the load at the top once"
        );
        assert_eq!(first_idx, 5);
        assert_eq!(hold.ceiling_khz(), 3_923_000);
        let (second_over, second_idx) = run_job(&mut hold);
        assert_eq!(second_over, 0);
        assert_eq!(second_idx, 5);
    }

    #[test]
    fn power_hold_relaxes_slowly_and_steps_down_in_the_guard_band() {
        let (ladder, rated_idx) = eight_point_ladder();
        let limit = 250_000u32;
        let mut hold = PowerHold::new();
        assert_eq!(hold.adjust(&ladder, 247_000, limit, 6, 6, rated_idx), 5);
        assert_eq!(hold.ceiling_khz(), 3_923_000);
        let mut at_floor = PowerHold::new();
        assert_eq!(at_floor.adjust(&ladder, 247_000, limit, 0, 0, 0), 0);
        assert_eq!(at_floor.ceiling_khz(), 0);
        for _ in 0..POWER_HOLD_WINDOW - 1 {
            assert_eq!(hold.adjust(&ladder, 100_000, limit, 5, 7, rated_idx), 5);
        }
        for _ in 0..POWER_HOLD_RELAX_TICKS - 1 {
            assert_eq!(hold.adjust(&ladder, 100_000, limit, 5, 7, rated_idx), 5);
            assert_eq!(hold.ceiling_khz(), 3_923_000);
        }
        assert_eq!(hold.adjust(&ladder, 100_000, limit, 5, 7, rated_idx), 5);
        assert_eq!(hold.ceiling_khz(), 3_948_000);
        assert_eq!(hold.adjust(&ladder, 100_000, limit, 5, 7, rated_idx), 6);
        assert_eq!(hold.adjust(&ladder, 100_000, limit, 6, 2, rated_idx), 2);
        let mut fresh = PowerHold::new();
        assert_eq!(fresh.adjust(&ladder, 189_000, limit, 2, 7, rated_idx), 5);
    }

    #[test]
    fn governor_follows_the_running_point_through_a_ladder_rebuild() {
        let rated_idx = 2;
        let mut ladder = Boost3Ladder::empty();
        for (i, khz) in [
            2_700_000, 2_900_000, 3_164_000, 3_300_000, 3_400_000, 3_500_000,
        ]
        .into_iter()
        .enumerate()
        {
            ladder.points[i] = test_point(khz, 800_000 + 25_000 * i as u32);
        }
        ladder.len = 6;
        ladder.rated_idx = rated_idx;
        let mut gov = Boost3Governor::new();
        gov.reset_at(rated_idx);
        gov.rebase(4);
        let running = ladder.get(4).unwrap();
        assert_eq!(ladder.index_at_or_below(running.clocks.gpc_khz), 4);

        // A warmer refresh drops the two lowest sub-rated points: every index shifts by 2.
        ladder.points.copy_within(2..6, 0);
        ladder.len = 4;
        ladder.rated_idx = 0;
        // Without a rebase, index 4 is past the end and a "hold" would name another point.
        assert_eq!(ladder.get(gov.current_idx()), None);
        gov.rebase(ladder.index_at_or_below(running.clocks.gpc_khz));
        assert_eq!(gov.current_idx(), 2);
        assert_eq!(ladder.get(gov.current_idx()), Some(running));

        // The running point itself was dropped: the next lower one, never a faster one.
        ladder.points[2] = test_point(3_450_000, 900_000);
        assert_eq!(ladder.index_at_or_below(running.clocks.gpc_khz), 1);
        // Every point is faster than the running one: the lowest.
        assert_eq!(ladder.index_at_or_below(1_000_000), 0);
    }

    #[test]
    fn faults_count_while_the_ladder_has_one_point_or_boost_is_thermally_denied() {
        for (ladder_len, thermal_denied) in [(1, false), (6, true)] {
            let mut gov = Boost3Governor::new();
            gov.reset_at(0);
            let step = |gov: &mut Boost3Governor, fault| {
                gov.step_with_floor(
                    Some(70),
                    Some(200_000),
                    fault,
                    ladder_len,
                    0,
                    0,
                    ladder_len - 1,
                    250_000,
                    84,
                    thermal_denied,
                )
            };
            // A clean tick in this state is not a fault and holds the safe index.
            let clean = step(&mut gov, Boost3FaultKind::None);
            assert_eq!((clean.target_idx, clean.latched), (0, false));
            assert_eq!(gov.consecutive_failures(), 0);
            for seen in 1..BOOST3_MAX_CONSECUTIVE_FAILURES {
                let out = step(&mut gov, Boost3FaultKind::PowerRpcError);
                assert!(out.fail_closed && !out.latched);
                assert_eq!(gov.consecutive_failures(), seen);
            }
            let out = step(&mut gov, Boost3FaultKind::PowerRpcError);
            assert!(out.newly_latched && out.latched && gov.is_latched());
            assert_eq!(out.target_idx, 0);
        }
    }

    #[test]
    fn thermal_denied_valid_ticks_break_the_consecutive_fault_streak() {
        // F, V(thermal_denied), F, V, F. Both valid ticks take the early return
        // (thermal denial, or a one-point ladder). They are not faults, so the
        // three faults are not consecutive and must not latch. The session total
        // and the denial stay.
        for (ladder_len, thermal_denied) in [(6usize, true), (1, false)] {
            let mut gov = Boost3Governor::new();
            gov.reset_at(0);
            let step = |gov: &mut Boost3Governor, fault, denied: bool| {
                gov.step_with_floor(
                    Some(70),
                    Some(200_000),
                    fault,
                    ladder_len,
                    0,
                    0,
                    ladder_len - 1,
                    250_000,
                    84,
                    denied,
                )
            };

            let f1 = step(&mut gov, Boost3FaultKind::PowerRpcError, false);
            assert!(f1.fail_closed && !f1.latched);
            assert_eq!(gov.consecutive_failures(), 1);
            assert_eq!(gov.session_failures(), 1);

            let v1 = step(&mut gov, Boost3FaultKind::None, thermal_denied);
            assert_eq!(v1.fail_closed, thermal_denied);
            assert!(!v1.latched && !v1.newly_latched && !v1.recovered);
            assert_eq!(v1.target_idx, 0);
            assert_eq!(gov.consecutive_failures(), 0);
            assert_eq!(gov.session_failures(), 1);

            let f2 = step(&mut gov, Boost3FaultKind::PowerRpcError, false);
            assert!(f2.fail_closed && !f2.latched);
            assert_eq!(gov.consecutive_failures(), 1);
            assert_eq!(gov.session_failures(), 2);

            let v2 = step(&mut gov, Boost3FaultKind::None, thermal_denied);
            assert_eq!(v2.fail_closed, thermal_denied);
            assert!(!v2.latched && !v2.newly_latched && !v2.recovered);
            assert_eq!(v2.target_idx, 0);
            assert_eq!(gov.consecutive_failures(), 0);
            assert_eq!(gov.session_failures(), 2);

            let f3 = step(&mut gov, Boost3FaultKind::PowerRpcError, false);
            assert!(f3.fail_closed && !f3.latched && !f3.newly_latched);
            assert!(!gov.is_latched());
            assert_eq!(f3.target_idx, 0);
            assert_eq!(gov.consecutive_failures(), 1);
            assert_eq!(gov.session_failures(), 3);
        }
    }

    #[test]
    fn power_envelope_refuses_a_minimum_above_the_rated_cap() {
        assert_eq!(
            power_envelope_mw(125_000, 250_000, 300_000),
            Some((125_000, 250_000, 300_000))
        );
        // Rated above the cap is capped; the minimum is still inside the envelope.
        assert_eq!(
            power_envelope_mw(250_000, 280_000, 300_000),
            Some((250_000, 250_000, 300_000))
        );
        // A minimum above the cap used to be lowered to 250 W, below the table's own minimum.
        assert_eq!(power_envelope_mw(260_000, 280_000, 300_000), None);
        assert_eq!(power_envelope_mw(260_000, 250_000, 300_000), None);
        assert_eq!(power_envelope_mw(90_000, 100_000, 300_000), None);
        assert_eq!(power_envelope_mw(125_000, 360_000, 400_000), None);
        assert_eq!(power_envelope_mw(125_000, 250_000, 200_000), None);
    }

    #[test]
    fn power_envelope_narrows_a_wider_vendor_range() {
        assert_eq!(
            power_envelope_mw(125_000, 250_000, 375_000),
            Some((125_000, 250_000, MAX_POWER_LIMIT_MW))
        );
        assert_eq!(
            power_envelope_mw(100_000, 250_000, 300_000),
            Some((MIN_POWER_LIMIT_MW, 250_000, 300_000))
        );
        assert_eq!(
            power_envelope_mw(100_000, 280_000, 400_000),
            Some((MIN_POWER_LIMIT_MW, MAX_RATED_POWER_MW, MAX_POWER_LIMIT_MW))
        );
    }

    #[test]
    fn power_policy_fault_names_the_failing_check() {
        let good = make_synthetic_gp102_rom(0, 250_000, 84, 5);
        assert_eq!(power_policy_fault(&good), None);
        let pp = 0x0500 + 38;

        let mut rom = good.clone();
        rom[0x0500] = 0x31;
        assert_eq!(
            power_policy_fault(&rom),
            Some(PowerPolicyFault::Header {
                ver: 0x31,
                hsz: 38,
                esz: 46,
                cnt: 1
            })
        );
        assert_eq!(
            Boost3VbiosConfig::from_rom(&rom, 0x1320_00a1, PCI_ID_GTX_1080_TI),
            Err(Boost3Refusal::PowerPolicyTable)
        );

        let mut rom = good.clone();
        rom[pp] = 0x22;
        let fault = power_policy_fault(&rom).unwrap();
        assert_eq!(
            fault,
            PowerPolicyFault::NoTotalGpuEntry {
                cnt: 1,
                types: 0x22
            }
        );
        assert_eq!(fault.words(), [5, 1, 0x22, 0]);

        let mut rom = good.clone();
        rom[pp + 2..pp + 6].copy_from_slice(&260_000u32.to_le_bytes());
        rom[pp + 6..pp + 10].copy_from_slice(&280_000u32.to_le_bytes());
        let fault = power_policy_fault(&rom).unwrap();
        assert_eq!(fault.words(), [6, 260_000, 280_000, 300_000]);

        let mut rom = good.clone();
        rom[pp + 10..pp + 14].copy_from_slice(&375_000u32.to_le_bytes());
        assert_eq!(power_policy_fault(&rom), None);
        let cfg = Boost3VbiosConfig::from_rom(&rom, 0x1320_00a1, PCI_ID_GTX_1080_TI).unwrap();
        assert_eq!(
            (cfg.min_power_mw, cfg.rated_power_mw, cfg.max_power_mw),
            (125_000, 250_000, MAX_POWER_LIMIT_MW)
        );
    }

    #[test]
    fn scope_guard_accepts_only_gp102_1080ti() {
        assert!(gp102_boost3_in_scope(0x1320_00a1, PCI_ID_GTX_1080_TI));
        assert!(!gp102_boost3_in_scope(0x1370_00a1, PCI_ID_GTX_1080_TI));
        assert!(!gp102_boost3_in_scope(0x1320_00a1, 0x1b00_10de));
        assert!(!gp102_boost3_in_scope(0x1340_00a1, 0x1b80_10de));
    }

    #[test]
    fn clk_load_fll_and_vfe_monitor_rpcs_match_traced_layout() {
        let fll = build_clk_load_fll_rpc();
        assert_eq!(fll[1], 0x0d);
        assert_eq!(fll[2], 0x0a);
        assert_eq!(fll[0x10], 4);
        assert_eq!(fll[0x14], 4);

        let mut set_buf = [0xffu8; VFE_MONITOR_SET_BYTES];
        init_vfe_monitor_set_rpc(&mut set_buf, 0);
        assert_eq!(set_buf[1], 0x13);
        assert_eq!(set_buf[2], 0x0d);
        assert_eq!(
            u32::from_le_bytes(set_buf[0x10..0x14].try_into().unwrap()),
            1
        );
        assert_eq!(set_buf[0x14], 0);
        assert_eq!(set_buf[0x17], 2);

        let mut get_buf = [0xffu8; VFE_MONITOR_GET_BYTES];
        init_vfe_monitor_get_rpc(&mut get_buf);
        assert_eq!(get_buf[1], 0x13);
        assert_eq!(get_buf[2], 0x0e);
        assert_eq!(
            u32::from_le_bytes(get_buf[0x50..0x54].try_into().unwrap()),
            1
        );

        // Simulate mmiotrace L809692 reply: 0x00104ece = 1,068,750 uV.
        get_buf[0x10..0x14].copy_from_slice(&0x0010_4eceu32.to_le_bytes());
        assert_eq!(parse_vfe_monitor_get_uv(&get_buf), Some(1_068_750));

        // Higher-than-stock voltage is clamped to MAX_BOOST3_VOLTAGE_UV.
        get_buf[0x10..0x14].copy_from_slice(&1_093_750u32.to_le_bytes());
        assert_eq!(
            parse_vfe_monitor_get_uv(&get_buf),
            Some(MAX_BOOST3_VOLTAGE_UV)
        );

        // Out-of-range values fail closed.
        get_buf[0x10..0x14].copy_from_slice(&500_000u32.to_le_bytes());
        assert_eq!(parse_vfe_monitor_get_uv(&get_buf), None);
        get_buf[0x10..0x14].copy_from_slice(&1_500_000u32.to_le_bytes());
        assert_eq!(parse_vfe_monitor_get_uv(&get_buf), None);
    }

    #[test]
    fn governor_ramps_caps_power_thermal_and_fails_closed() {
        let mut gov = Boost3Governor::new();
        // Light compute (120 W, 48 C): ramps +6 bins per tick up to cap 20.
        assert_eq!(
            gov.step(Some(48), Some(120_000), 25, 20, 250_000, 84, false),
            6
        );
        assert_eq!(
            gov.step(Some(48), Some(120_000), 25, 20, 250_000, 84, false),
            12
        );
        assert_eq!(
            gov.step(Some(48), Some(120_000), 25, 20, 250_000, 84, false),
            18
        );
        assert_eq!(
            gov.step(Some(48), Some(120_000), 25, 20, 250_000, 84, false),
            20
        );
        // Deadband (245 W, 60 C): holds 20.
        assert_eq!(
            gov.step(Some(60), Some(245_000), 25, 20, 250_000, 84, false),
            20
        );
        // Power overshoot (268 W = +18 W -> drop 2 bins).
        assert_eq!(
            gov.step(Some(60), Some(268_000), 25, 20, 250_000, 84, false),
            18
        );
        // V_rel(T) lowers cap from 20 to 16 -> clamps immediately to 16.
        assert_eq!(
            gov.step(Some(70), Some(200_000), 25, 16, 250_000, 84, false),
            16
        );
        // Thermal target reached (84 C) -> drops 2 bins.
        assert_eq!(
            gov.step(Some(84), Some(200_000), 25, 16, 250_000, 84, false),
            14
        );
        // Emergency power spike (> 275 W) -> drops straight to rated boost (0).
        assert_eq!(
            gov.step(Some(70), Some(280_000), 25, 16, 250_000, 84, false),
            0
        );
        // Ramp back up, then test thermal_denied and missing sensor fail-closed.
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, false),
            6
        );
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, true),
            0
        );
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, false),
            6
        );
        assert_eq!(gov.step(Some(50), None, 25, 20, 250_000, 84, false), 0);
        // Recovery requires BOOST3_RECOVERY_GOOD_SAMPLES consecutive valid readings before boosting again.
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, false),
            0
        );
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, false),
            6
        );
        assert_eq!(gov.step(None, Some(120_000), 25, 20, 250_000, 84, false), 0);
    }

    #[test]
    fn governor_fail_closed_power_rpc_implausible_repeated_and_recovery() {
        let mut gov = Boost3Governor::new();
        // Ramp to boosted bin 12.
        assert_eq!(
            gov.step_checked(
                Some(55),
                Some(140_000),
                Boost3FaultKind::None,
                25,
                20,
                250_000,
                84,
                false
            )
            .target_idx,
            6
        );
        assert_eq!(
            gov.step_checked(
                Some(55),
                Some(140_000),
                Boost3FaultKind::None,
                25,
                20,
                250_000,
                84,
                false
            )
            .target_idx,
            12
        );

        // Single PMGR RPC failure -> drops immediately to rated (0), not latched yet.
        let r1 = gov.step_checked(
            Some(55),
            None,
            Boost3FaultKind::PowerRpcError,
            25,
            20,
            250_000,
            84,
            false,
        );
        assert_eq!(r1.target_idx, 0);
        assert!(r1.fail_closed);
        assert!(!r1.latched);
        assert_eq!(gov.consecutive_failures(), 1);
        assert_eq!(gov.session_failures(), 1);

        // 1st valid reading holds rated while confirming recovery; 2nd resumes boosting.
        let rec1 = gov.step_checked(
            Some(55),
            Some(140_000),
            Boost3FaultKind::None,
            25,
            20,
            250_000,
            84,
            false,
        );
        assert_eq!(rec1.target_idx, 0);
        assert!(!rec1.fail_closed);
        assert!(!rec1.recovered);
        let rec2 = gov.step_checked(
            Some(55),
            Some(140_000),
            Boost3FaultKind::None,
            25,
            20,
            250_000,
            84,
            false,
        );
        assert_eq!(rec2.target_idx, 6);
        assert!(rec2.recovered);
        assert!(!rec2.latched);

        // Implausible power reading (None) -> immediate drop to rated (0).
        let imp = gov.step_checked(
            Some(58),
            None,
            Boost3FaultKind::PowerImplausible,
            25,
            20,
            250_000,
            84,
            false,
        );
        assert_eq!(imp.target_idx, 0);
        assert!(imp.fail_closed);
        assert!(!imp.latched);

        // Consecutive failures reach BOOST3_MAX_CONSECUTIVE_FAILURES -> latches context at rated.
        let f2 = gov.step_checked(
            Some(58),
            None,
            Boost3FaultKind::PowerRpcError,
            25,
            20,
            250_000,
            84,
            false,
        );
        assert!(!f2.latched);
        let f3 = gov.step_checked(
            Some(58),
            None,
            Boost3FaultKind::PowerRpcError,
            25,
            20,
            250_000,
            84,
            false,
        );
        assert_eq!(f3.target_idx, 0);
        assert!(f3.latched);
        assert!(f3.newly_latched);
        assert!(gov.is_latched());

        // Even with subsequent valid readings, stays strictly rated until context close (reset).
        for _ in 0..5 {
            let held = gov.step_checked(
                Some(50),
                Some(120_000),
                Boost3FaultKind::None,
                25,
                20,
                250_000,
                84,
                false,
            );
            assert_eq!(held.target_idx, 0);
            assert!(held.latched);
            assert!(!held.newly_latched);
        }

        // Context close resets the per-context latch.
        gov.reset();
        assert!(!gov.is_latched());
        assert_eq!(gov.session_failures(), 0);
        assert_eq!(
            gov.step_checked(
                Some(50),
                Some(120_000),
                Boost3FaultKind::None,
                25,
                20,
                250_000,
                84,
                false
            )
            .target_idx,
            6
        );
    }

    #[test]
    fn governor_latches_on_flapping_session_failures_and_transition_error() {
        let mut gov = Boost3Governor::new();
        // Alternating fail / good / good never hits 3 consecutive, but hits BOOST3_MAX_SESSION_FAILURES (5).
        for n in 1..=BOOST3_MAX_SESSION_FAILURES {
            let out = gov.step_checked(
                Some(55),
                None,
                Boost3FaultKind::PowerRpcError,
                25,
                20,
                250_000,
                84,
                false,
            );
            assert_eq!(out.target_idx, 0);
            if n < BOOST3_MAX_SESSION_FAILURES {
                assert!(!out.latched);
                // One good reading resets consecutive_failures, holds rated.
                let g = gov.step_checked(
                    Some(55),
                    Some(130_000),
                    Boost3FaultKind::None,
                    25,
                    20,
                    250_000,
                    84,
                    false,
                );
                assert_eq!(g.target_idx, 0);
            } else {
                assert!(out.latched);
                assert!(out.newly_latched);
            }
        }
        assert!(gov.is_latched());

        // Transition error (e.g. RPC 0x56) immediately latches context at rated.
        gov.reset();
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, false),
            6
        );
        gov.record_transition_failure();
        assert!(gov.is_latched());
        assert_eq!(gov.current_idx(), 0);
        assert_eq!(
            gov.step(Some(50), Some(120_000), 25, 20, 250_000, 84, false),
            0
        );
    }

    #[test]
    fn fail_closed_step_down_handles_rpc_56_via_two_phase_and_restore_fallback() {
        let rated = OperatingPoint {
            clocks: FllClocks {
                gpc_khz: 3_164_000,
                xbar_khz: 3_062_000,
                sys_khz: 2_835_000,
            },
            rail: LogicRail {
                target_uv: 843_750,
                minimum_uv: 775_000,
            },
        };
        let boosted = OperatingPoint {
            clocks: FllClocks {
                gpc_khz: 3_746_000,
                xbar_khz: 3_620_000,
                sys_khz: 3_360_000,
            },
            rail: LogicRail {
                target_uv: 1_050_000,
                minimum_uv: 775_000,
            },
        };

        // 1. Direct transition to rated succeeds immediately.
        let mut cur = boosted;
        let mut log = std::vec::Vec::new();
        let out = execute_fail_closed_step_down(
            &mut log,
            &mut cur,
            rated,
            |_| false,
            |log, pt| {
                log.push(("transition", pt.clocks.gpc_khz, pt.rail.target_uv));
                Ok(())
            },
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_| unreachable!(),
        );
        assert_eq!(out, FailClosedOutcome::SteppedToRated);
        assert_eq!(cur, rated);
        assert_eq!(log, std::vec![("transition", 3_164_000, 843_750)]);

        // 2. Direct transition returns RPC 0x56 (gdevenyi's fault) -> two-phase fallback
        // lowers clocks at current rail (1050 mV), then lowers rail to rated (843.75 mV).
        let mut cur = boosted;
        let mut log = std::vec::Vec::new();
        let out = execute_fail_closed_step_down(
            &mut log,
            &mut cur,
            rated,
            |_| false,
            |log, pt| {
                log.push(("transition", pt.clocks.gpc_khz, pt.rail.target_uv));
                Err(NvStatus::NOT_SUPPORTED) // 0x56
            },
            |log, pt| {
                log.push(("fll_cur_rail", pt.clocks.gpc_khz, pt.rail.target_uv));
                Ok(())
            },
            |log, rail| {
                log.push(("volt_rated", 0, rail.target_uv));
                Ok(())
            },
            |_| unreachable!(),
        );
        assert_eq!(
            out,
            FailClosedOutcome::SteppedToRatedTwoPhase(NvStatus::NOT_SUPPORTED)
        );
        assert_eq!(cur, rated);
        assert_eq!(
            log,
            std::vec![
                ("transition", 3_164_000, 843_750),
                ("fll_cur_rail", 3_164_000, 1_050_000),
                ("volt_rated", 0, 843_750),
            ]
        );

        // 3. Both direct and two-phase rated transitions return 0x56 -> falls back to baseline restore.
        let mut cur = boosted;
        let mut log = std::vec::Vec::new();
        let out = execute_fail_closed_step_down(
            &mut log,
            &mut cur,
            rated,
            |_| false,
            |log, pt| {
                log.push(("transition", pt.clocks.gpc_khz, pt.rail.target_uv));
                Err(NvStatus::NOT_SUPPORTED)
            },
            |log, pt| {
                log.push(("fll_cur_rail", pt.clocks.gpc_khz, pt.rail.target_uv));
                Err(NvStatus::NOT_SUPPORTED)
            },
            |_, _| unreachable!(),
            |log| {
                log.push(("restore_baseline", 0, 0));
                Ok(())
            },
        );
        assert_eq!(
            out,
            FailClosedOutcome::RestoredToBaseline(NvStatus::NOT_SUPPORTED)
        );
        assert_eq!(
            log,
            std::vec![
                ("transition", 3_164_000, 843_750),
                ("fll_cur_rail", 3_164_000, 1_050_000),
                ("restore_baseline", 0, 0),
            ]
        );

        // 4. Already at rated is a no-op.
        let mut cur = rated;
        let mut log: std::vec::Vec<&str> = std::vec::Vec::new();
        let out = execute_fail_closed_step_down(
            &mut log,
            &mut cur,
            rated,
            |_| false,
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_| unreachable!(),
        );
        assert_eq!(out, FailClosedOutcome::AlreadyAtRated);
    }

    #[test]
    fn parse_pmgr_channel_status_rejects_implausible_values() {
        let cfg = Ina3221Config {
            port: 2,
            addr_7bit: 0x40,
            shunt_mohm: [5, 5, 5],
        };
        let mut status = std::vec![0u8; PMGR_PWR_CHANNEL_STATUS_BYTES];
        init_pmgr_channel_status_request(cfg, &mut status).unwrap();
        // Zero power + zero voltage -> None.
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), None);

        // Valid bus voltage (12 V) but 0 W total -> None (below 5 W floor).
        status[0x10 + 0x14..0x10 + 0x18].copy_from_slice(&12_000_000u32.to_le_bytes());
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), None);

        // Implausibly high power (600 W) -> None.
        status[0x10 + 0x0c..0x10 + 0x10].copy_from_slice(&600_000u32.to_le_bytes());
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), None);

        // Plausible power (150 W) but bogus bus voltage (3 V) -> None.
        status[0x10 + 0x0c..0x10 + 0x10].copy_from_slice(&150_000u32.to_le_bytes());
        status[0x10 + 0x14..0x10 + 0x18].copy_from_slice(&3_000_000u32.to_le_bytes());
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), None);

        // Valid bus voltage + plausible power -> Some(150_000).
        status[0x10 + 0x14..0x10 + 0x18].copy_from_slice(&12_000_000u32.to_le_bytes());
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), Some(150_000));
    }

    #[test]
    fn thermal_vid_live_decode_rejects_bus_errors_and_trigger() {
        // GP102 typical PWM: period=160, base=450mV, scale=1000mV -> 6.25mV/step.
        assert_eq!(
            gp107_voltage::decode_vid_uv(160, 450_000, 1_000_000, 160, 64),
            Some(850_000)
        );
        assert_eq!(
            gp107_voltage::decode_vid_uv(160, 450_000, 1_000_000, 160, 96),
            Some(1_050_000)
        );
        // Trigger bit still set -> None (unavailable).
        assert_eq!(
            gp107_voltage::decode_vid_uv(
                160,
                450_000,
                1_000_000,
                160,
                gp107_voltage::VID_TRIGGER | 64
            ),
            None
        );
        // Bus error 0xbad* or 0xffff_ffff -> None.
        assert_eq!(
            gp107_voltage::decode_vid_uv(160, 450_000, 1_000_000, 0xbadf_1100, 64),
            None
        );
        assert_eq!(
            gp107_voltage::decode_vid_uv(160, 450_000, 1_000_000, 160, u32::MAX),
            None
        );
    }

    fn make_synthetic_gp102_rom(
        factory_delta_khz: i32,
        rated_power_mw: u32,
        thermal_target_c: u16,
        shunt_mohm: u8,
    ) -> std::vec::Vec<u8> {
        let mut rom = std::vec![0u8; 0x1000];
        // BIT header @ 0x100 with token 'P' v2 @ 0x200 (0x9c bytes).
        let bit = 0x100usize;
        rom[bit..bit + 6].copy_from_slice(b"\xff\xb8BIT\x00");
        rom[bit + 6..bit + 8].copy_from_slice(&0x0100u16.to_le_bytes());
        rom[bit + 8] = 12;
        rom[bit + 9] = 6;
        rom[bit + 10] = 1;
        let sum = rom[bit..bit + 11]
            .iter()
            .fold(0u8, |acc, &b| acc.wrapping_add(b));
        rom[bit + 11] = 0u8.wrapping_sub(sum);
        let tok = bit + 12;
        rom[tok] = b'P';
        rom[tok + 1] = 2;
        rom[tok + 2..tok + 4].copy_from_slice(&0x9cu16.to_le_bytes());
        rom[tok + 4..tok + 6].copy_from_slice(&0x0200u16.to_le_bytes());

        // BIT 'P' pointers.
        rom[0x200 + BIT_P_ICCSENSE_PTR..0x200 + BIT_P_ICCSENSE_PTR + 4]
            .copy_from_slice(&0x0400u32.to_le_bytes());
        rom[0x200 + BIT_P_POWER_POLICY_PTR..0x200 + BIT_P_POWER_POLICY_PTR + 4]
            .copy_from_slice(&0x0500u32.to_le_bytes());
        rom[0x200 + BIT_P_THERM_POLICY_PTR..0x200 + BIT_P_THERM_POLICY_PTR + 4]
            .copy_from_slice(&0x0700u32.to_le_bytes());
        rom[0x200 + BIT_P_VOLT_RAIL_PTR..0x200 + BIT_P_VOLT_RAIL_PTR + 4]
            .copy_from_slice(&0x0800u32.to_le_bytes());
        rom[0x200 + BIT_P_FACTORY_OC_PTR..0x200 + BIT_P_FACTORY_OC_PTR + 4]
            .copy_from_slice(&0x0880u32.to_le_bytes());

        // DCB 4.1 @ 0x0900, I2C @ 0x0940, EXTDEV @ 0x0980.
        rom[0x36..0x38].copy_from_slice(&0x0900u16.to_le_bytes());
        rom[0x0900] = 0x41;
        rom[0x0901] = 0x23;
        rom[0x0904..0x0906].copy_from_slice(&0x0940u16.to_le_bytes());
        rom[0x0912..0x0914].copy_from_slice(&0x0980u16.to_le_bytes());
        // DCB I2C v4.1: primary idx = 2 -> entry 2 has drive port 2.
        rom[0x0940..0x0946].copy_from_slice(&[0x41, 6, 4, 4, 2, 0x0f]);
        rom[0x0946 + 2 * 4..0x0946 + 2 * 4 + 4].copy_from_slice(&[0xe2, 0x03, 0x00, 0x30]);
        // DCB EXTDEV v4.0: entry 0 = INA3221 @ 0x80 (7-bit 0x40), primary bus (0).
        rom[0x0980..0x0985].copy_from_slice(&[0x40, 5, 2, 4, 1]);
        rom[0x0985..0x0989].copy_from_slice(&[0x4e, 0x80, 0x00, 0x00]);

        // ICCSENSE v2.0 @ 0x0400: mode=1, extdev=0, 3x shunt_mohm.
        rom[0x0400..0x0408].copy_from_slice(&[0x20, 8, 21, 1, 0, 0, 0, 0]);
        rom[0x0408] = 1;
        rom[0x0409] = 0;
        rom[0x0408 + 6] = shunt_mohm;
        rom[0x0408 + 8] = shunt_mohm;
        rom[0x0408 + 10] = shunt_mohm;

        // Power Policy v3.0 @ 0x0500: 1 entry, type=0x21 ch=0.
        rom[0x0500..0x0504].copy_from_slice(&[0x30, 38, 46, 1]);
        let pp = 0x0500 + 38;
        rom[pp] = 0x21;
        rom[pp + 1] = 0;
        rom[pp + 2..pp + 6].copy_from_slice(&125_000u32.to_le_bytes());
        rom[pp + 6..pp + 10].copy_from_slice(&rated_power_mw.to_le_bytes());
        rom[pp + 10..pp + 14].copy_from_slice(&300_000u32.to_le_bytes());

        // Thermal Policy v1.0 @ 0x0700: target_idx=0, active entry target_c << 5.
        rom[0x0700..0x0706].copy_from_slice(&[0x10, 6, 28, 1, 0, 0xff]);
        let tp = 0x0706;
        rom[tp] = 1;
        rom[tp + 2..tp + 4].copy_from_slice(&(thermal_target_c << 5).to_le_bytes());

        // VoltRail v1.0 @ 0x0800: rel_vfe=0.
        rom[0x0800..0x0805].copy_from_slice(&[0x10, 5, 11, 1, 0]);
        rom[0x0805..0x0809].copy_from_slice(&800_000u32.to_le_bytes());
        rom[0x0809] = 0;

        // Factory OC v1.0 @ 0x0880: entry 0 = type 1, delta_khz.
        rom[0x0880..0x0886].copy_from_slice(&[0x10, 6, 5, 1, 5, 0]);
        rom[0x0886] = 1;
        rom[0x0887..0x088b].copy_from_slice(&factory_delta_khz.to_le_bytes());
        rom
    }

    #[test]
    fn vbios_config_parses_valid_and_rejects_bad_limits() {
        let rom = make_synthetic_gp102_rom(152_000, 250_000, 84, 5);
        let cfg = Boost3VbiosConfig::from_rom(&rom, 0x1320_00a1, PCI_ID_GTX_1080_TI).unwrap();
        assert_eq!(cfg.factory_delta_khz, 152_000);
        assert_eq!(cfg.rel_vfe_idx, 0);
        assert_eq!(cfg.min_power_mw, 125_000);
        assert_eq!(cfg.rated_power_mw, 250_000);
        assert_eq!(cfg.max_power_mw, 300_000);
        assert_eq!(cfg.thermal_target_c, 84);
        assert_eq!(
            cfg.ina3221,
            Ina3221Config {
                port: 2,
                addr_7bit: 0x40,
                shunt_mohm: [5, 5, 5],
            }
        );

        // Wrong PCI ID rejected.
        assert_eq!(
            Boost3VbiosConfig::from_rom(&rom, 0x1320_00a1, 0x1b00_10de),
            Err(Boost3Refusal::UnsupportedDevice)
        );
        // Excessive factory OC rejected.
        let bad_oc = make_synthetic_gp102_rom(300_000, 250_000, 84, 5);
        assert_eq!(
            Boost3VbiosConfig::from_rom(&bad_oc, 0x1320_00a1, PCI_ID_GTX_1080_TI),
            Err(Boost3Refusal::FactoryOcTable)
        );
        // Excessive thermal target rejected.
        let bad_th = make_synthetic_gp102_rom(152_000, 250_000, 92, 5);
        assert_eq!(
            Boost3VbiosConfig::from_rom(&bad_th, 0x1320_00a1, PCI_ID_GTX_1080_TI),
            Err(Boost3Refusal::ThermalPolicyTable)
        );
        // Zero shunts rejected.
        let bad_sh = make_synthetic_gp102_rom(152_000, 250_000, 84, 0);
        assert_eq!(
            Boost3VbiosConfig::from_rom(&bad_sh, 0x1320_00a1, PCI_ID_GTX_1080_TI),
            Err(Boost3Refusal::Ina3221Vbios)
        );
    }

    fn make_synthetic_ladder_fixture(
        uv_offset: u32,
    ) -> (std::vec::Vec<u8>, std::vec::Vec<u8>, std::vec::Vec<u8>) {
        // Minimal ROM with PState 5.0 (P8 + P0 max GPC2=3822, XBAR=3695, SYS=3417),
        // VPState 2.0, ClockDomains, ClockPrograms (prog 0 = GPC FLL with XBAR 97% / SYS 90%).
        let mut rom = std::vec![0u8; 0x1000];
        let bit = 0x100usize;
        rom[bit..bit + 6].copy_from_slice(b"\xff\xb8BIT\x00");
        rom[bit + 6..bit + 8].copy_from_slice(&0x0100u16.to_le_bytes());
        rom[bit + 8] = 12;
        rom[bit + 9] = 6;
        rom[bit + 10] = 2;
        let sum = rom[bit..bit + 11]
            .iter()
            .fold(0u8, |acc, &b| acc.wrapping_add(b));
        rom[bit + 11] = 0u8.wrapping_sub(sum);
        // Token 'P' v2 @ 0x200
        let t0 = bit + 12;
        rom[t0] = b'P';
        rom[t0 + 1] = 2;
        rom[t0 + 2..t0 + 4].copy_from_slice(&0x40u16.to_le_bytes());
        rom[t0 + 4..t0 + 6].copy_from_slice(&0x0200u16.to_le_bytes());
        // Token 'C' v2 @ 0x260
        let t1 = t0 + 6;
        rom[t1] = b'C';
        rom[t1 + 1] = 2;
        rom[t1 + 2..t1 + 4].copy_from_slice(&0x20u16.to_le_bytes());
        rom[t1 + 4..t1 + 6].copy_from_slice(&0x0260u16.to_le_bytes());

        // P+0x00 -> PState 5.0 @ 0x300, P+0x38 -> VPState 2.0 @ 0x480
        rom[0x200..0x204].copy_from_slice(&0x0300u32.to_le_bytes());
        rom[0x238..0x23c].copy_from_slice(&0x0480u32.to_le_bytes());
        rom[0x300..0x30a].copy_from_slice(&[0x50, 10, 3, 2, 6, 9, 0, 7, 0, 5]);
        rom[0x30a] = 7; // P8
        rom[0x30a + (3 + 9 * 6)] = 15; // P0
        let mut write_ps_dom = |slot: usize, dom: usize, nom: u16, mn: u16, mx: u16| {
            let co = 0x30a + slot * (3 + 9 * 6) + 3 + dom * 6;
            rom[co..co + 2].copy_from_slice(&nom.to_le_bytes());
            let lim = u32::from(mn) | (u32::from(mx) << 14);
            rom[co + 2..co + 6].copy_from_slice(&lim.to_le_bytes());
        };
        for d in 0..9 {
            write_ps_dom(0, d, 1215, 278, 1215);
            write_ps_dom(1, d, 1215, 278, 3822);
        }
        write_ps_dom(1, 0, 1139, 278, 3822);
        write_ps_dom(1, 1, 1594, 1594, 3695);
        write_ps_dom(1, 3, 1468, 1468, 3417);

        // VPState 2.0 @ 0x480
        rom[0x480..0x490].copy_from_slice(&[
            0x20, 0x10, 1, 1, 4, 10, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        ]);
        rom[0x490] = 15;
        rom[0x493..0x495].copy_from_slice(&(2960u16 / 4).to_le_bytes());

        // C+0x08 -> ClockDomains @ 0x600, C+0x0c -> ClockPrograms @ 0x680, C+0x10 -> FLL @ 0x700
        rom[0x268..0x26c].copy_from_slice(&0x0600u32.to_le_bytes());
        rom[0x26c..0x270].copy_from_slice(&0x0680u32.to_le_bytes());
        rom[0x270..0x274].copy_from_slice(&0x0700u32.to_le_bytes());
        rom[0x600..0x607].copy_from_slice(&[0x10, 7, 9, 9, 2, 0xe8, 0x03]);
        let usages = [1u8, 2, 1, 2, 2, 0, 0, 1, 2];
        for (i, u) in usages.into_iter().enumerate() {
            let o = 0x607 + i * 9;
            rom[o] = u;
            if u != 0 {
                let prog = match i {
                    2 => 1u8,
                    7 => 2u8,
                    _ => 0u8,
                };
                rom[o + 1] = prog;
                rom[o + 2] = prog;
            }
            if i == 0 {
                rom[o + 3..o + 5].copy_from_slice(&(-400i16).to_le_bytes());
                rom[o + 5..o + 7].copy_from_slice(&(2400i16).to_le_bytes());
            }
        }
        // ClockPrograms @ 0x680: 3 entries (prog 0 = GPC FLL master ratio, prog 1/2 = unused VFE)
        rom[0x680..0x688].copy_from_slice(&[0x10, 8, 13, 3, 3, 4, 2, 1]);
        let p0 = 0x688usize;
        rom[p0] = 0xa0; // usage=0 (MASTER_RATIO), src=2 (FLL), oc=1
        rom[p0 + 1..p0 + 3].copy_from_slice(&3822u16.to_le_bytes());
        rom[p0 + 13..p0 + 16].copy_from_slice(&[1, 97, 0]);
        rom[p0 + 16..p0 + 19].copy_from_slice(&[3, 90, 0]);
        rom[p0 + 19..p0 + 25].fill(0xff);
        rom[p0 + 25] = 8; // valid VFE index
        for extra in 1..3usize {
            let pe = p0 + extra * 27;
            rom[pe] = 0x00;
            rom[pe + 1..pe + 3].copy_from_slice(&1215u16.to_le_bytes());
            rom[pe + 13..pe + 25].fill(0xff);
            rom[pe + 25] = 0xff; // no VFE points
        }

        // FLL @ 0x700: 3 controllers (GPC0 id=3, SYS id=0, XBAR id=2), ref=405, div=16
        rom[0x700..0x706].copy_from_slice(&[0x10, 6, 15, 3, 0, 0]);
        for (slot, (dom, id)) in [(0u8, 3u8), (3, 0), (1, 2)].into_iter().enumerate() {
            let o = 0x706 + slot * 15;
            rom[o] = 1;
            rom[o + 1] = dom;
            rom[o + 2] = id;
            rom[o + 3] = 0x29;
            rom[o + 5] = 0;
            rom[o + 6] = 6;
            rom[o + 7] = 16;
            rom[o + 11..o + 13].copy_from_slice(&405u16.to_le_bytes());
        }

        let domains = ClockDomains::from_rom(&rom).unwrap();
        let mut fll_group = std::vec![0u8; gp107_clock_fll::GROUP_BYTES];
        gp107_clock_fll::serialize_group(&rom, &domains, &mut fll_group).unwrap();

        let mut status = std::vec![0u8; super::super::gp107_clock_points::STATUS_BYTES];
        status[0] = 5;
        status[1] = 0xff;
        status[2] = 5;
        status[4..6].copy_from_slice(&(u16::from(LUT_POINTS)).to_le_bytes());
        for i in 0..usize::from(LUT_POINTS) {
            status[8 + i / 8] |= 1 << (i % 8);
            let off = 0x110 + i * 0xa0;
            status[off] = 3;
            // Synthetic VF curve rising up to 3822 MHz and 1243.75 mV (+ warm uv_offset).
            let uv = 450_000u32 + (i as u32) * 10_000 + uv_offset;
            let mhz = (278u32 + (i as u32) * 58).min(3822) as u16;
            status[off + 12..off + 14].copy_from_slice(&mhz.to_le_bytes());
            status[off + 16..off + 20].copy_from_slice(&uv.to_le_bytes());
        }

        (rom, fll_group, status)
    }

    #[test]
    fn ladder_applies_factory_delta_and_enforces_voltage_clock_caps() {
        let (rom, fll_group, status) = make_synthetic_ladder_fixture(0);

        let rated = OperatingPoint {
            clocks: FllClocks {
                gpc_khz: 3_164_000,
                xbar_khz: 3_062_000,
                sys_khz: 2_835_000,
            },
            rail: LogicRail {
                target_uv: 843_750,
                minimum_uv: 781_250,
            },
        };
        let mut ladder = Boost3Ladder::empty();
        // Ask with huge vrel_uv (1.2V) -> must still clamp strictly at MAX_BOOST3_VOLTAGE_UV!
        let n = ladder
            .populate_from_curve(&rom, &fll_group, &status, rated, 152_000, 1_200_000)
            .unwrap();
        let rated_idx = ladder.rated_idx();
        assert!(rated_idx > 0);
        assert!(n > rated_idx + 4);
        assert_eq!(ladder.get(rated_idx), Some(rated));
        let floor = ladder.get(0).unwrap();
        assert!(floor.clocks.gpc_khz >= u32::from(1139u16) * 1000);
        assert!(floor.clocks.gpc_khz < rated.clocks.gpc_khz);
        assert!(floor.rail.target_uv >= rated.rail.minimum_uv);
        assert!(floor.rail.target_uv <= rated.rail.target_uv);
        let top = ladder.get(n - 1).unwrap();
        assert!(top.rail.target_uv <= MAX_BOOST3_VOLTAGE_UV);
        assert!(top.clocks.gpc_khz <= u32::from(MAX_BOOST3_GPC2_MHZ) * 1000);
        assert!(top.clocks.gpc_khz > 3_822_000);
        assert!(top.clocks.xbar_khz <= 3_695_000);
        assert!(top.clocks.sys_khz <= 3_417_000);
        for i in 1..n {
            assert!(
                ladder.get(i).unwrap().clocks.gpc_khz > ladder.get(i - 1).unwrap().clocks.gpc_khz
            );
            assert!(
                ladder.get(i).unwrap().rail.target_uv >= ladder.get(i - 1).unwrap().rail.target_uv
            );
        }
        assert_eq!(ladder.cap_index_for_voltage(850_000), rated_idx);
        assert_eq!(ladder.cap_index_for_voltage(MAX_BOOST3_VOLTAGE_UV), n - 1);
    }

    #[test]
    fn pmgr_ina3221_serialization_and_status_parsing() {
        let cfg = Ina3221Config {
            port: 2,
            addr_7bit: 0x40,
            shunt_mohm: [5, 5, 5],
        };
        let mut i2c = std::vec![0u8; PMGR_I2C_DEVICE_BYTES];
        serialize_pmgr_i2c_device_group(cfg, &mut i2c).unwrap();
        // Exact match to stock mmiotrace L754551 (+0x00..+0x20).
        assert_eq!(
            &i2c[0x00..0x20],
            &[
                0x01, 0xff, 0x2a, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x4e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x28, 0x0c, 0x00, 0x00,
                0x02, 0x00, 0x00, 0x00,
            ]
        );

        let mut pdev = std::vec![0u8; PMGR_PWR_DEVICE_BYTES];
        serialize_pmgr_pwr_device_group(cfg, &mut pdev).unwrap();
        // Entry 0 (+0x20..+0x48) matches stock mmiotrace L759629 INA3221 bytes.
        assert_eq!(
            &pdev[0x20..0x48],
            &[
                0x4e, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                0x01, 0x00, 0x00, 0x05, 0x01, 0x00, 0x00, 0x05, 0x01, 0x00, 0x00, 0x05, 0x07, 0x74,
                0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00,
            ]
        );

        let mut pch = std::vec![0u8; PMGR_PWR_CHANNEL_BYTES];
        serialize_pmgr_pwr_channel_group(cfg, &mut pch).unwrap();
        assert_eq!(pch[0x02], PMGR_CLASS_PWR_CHANNEL);
        assert_eq!(pch[0x08], 0x07);
        assert_eq!(pch[0x30], 0x03);
        assert_eq!(pch[0x30 + 0x31], 0);
        assert_eq!(pch[0x30 + 0x150 + 0x31], 1);
        assert_eq!(pch[0x30 + 2 * 0x150 + 0x31], 2);
        assert_eq!(&pch[0x2a30..0x2a34], &[0x01, 0xff, 0xff, 0x00]);

        let mut status = std::vec![0u8; PMGR_PWR_CHANNEL_STATUS_BYTES];
        init_pmgr_channel_status_request(cfg, &mut status).unwrap();
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), None);
        for (ch, (mw, uv)) in [
            (4_889u32, 11_984_000u32),
            (4_314, 11_984_000),
            (12_734, 11_968_000),
        ]
        .into_iter()
        .enumerate()
        {
            let base = 0x10 + ch * 0x60;
            status[base + 0x0c..base + 0x10].copy_from_slice(&mw.to_le_bytes());
            status[base + 0x14..base + 0x18].copy_from_slice(&uv.to_le_bytes());
        }
        assert_eq!(parse_pmgr_channel_status_mw(cfg, &status), Some(21_937));
    }

    #[test]
    #[ignore = "requires live GP102 PROM dump at GP102_PROM_ROM"]
    fn live_gp102_prom_parses_boost3_vbios_config() {
        let raw = std::fs::read(std::env::var_os("GP102_PROM_ROM").unwrap()).unwrap();
        let mut rom = std::vec![0u8; raw.len()];
        let len = gp107_voltage::assemble_prom_image(&raw, &mut rom).unwrap();
        let cfg =
            Boost3VbiosConfig::from_rom(&rom[..len], 0x1320_00a1, PCI_ID_GTX_1080_TI).unwrap();
        assert_eq!(cfg.factory_delta_khz, 152_000);
        assert_eq!(cfg.rel_vfe_idx, 0);
        assert_eq!(cfg.min_power_mw, 125_000);
        assert_eq!(cfg.rated_power_mw, 250_000);
        assert_eq!(cfg.max_power_mw, 300_000);
        assert_eq!(cfg.thermal_target_c, 84);
        assert_eq!(cfg.ina3221.port, 2);
        assert_eq!(cfg.ina3221.addr_7bit, 0x40);
        assert_eq!(cfg.ina3221.shunt_mohm, [5, 5, 5]);
    }

    #[test]
    fn two_simulated_adapters_isolate_telemetry_and_vid_calibration() {
        const NOW: u64 = 50_000_000_000;
        let table = Gp10xTelemetryTable::new();
        let gpu0 = 0x0000_0100; // 0000:01:00.0
        let gpu1 = 0x0000_0200; // 0000:02:00.0

        assert!(table.publish_vid_calibration(gpu0, 113, 450_000, 625_000));
        assert!(table.publish_vid_calibration(gpu1, 120, 500_000, 700_000));
        assert!(table.publish_power_volt(gpu0, 1_062_500, 248_000, 250_000, NOW));
        assert!(table.publish_power_volt(gpu1, 843_750, 95_000, 0, NOW));

        let s0 = table.snapshot(gpu0, NOW);
        let s1 = table.snapshot(gpu1, NOW);
        assert_eq!(
            s0,
            Gp10xTelemetrySnapshot {
                power_mw: 248_000,
                volt_uv: 1_062_500,
                boost3_active: true,
                vid_period: 113,
                vid_base_uv: 450_000,
                vid_scale_uv: 625_000,
            }
        );
        assert_eq!(
            s1,
            Gp10xTelemetrySnapshot {
                power_mw: 95_000,
                volt_uv: 843_750,
                boost3_active: false,
                vid_period: 120,
                vid_base_uv: 500_000,
                vid_scale_uv: 700_000,
            }
        );

        // Clearing gpu0 (runtime stop/unbind) must not disturb gpu1.
        table.clear(gpu0);
        assert_eq!(table.snapshot(gpu0, NOW), Gp10xTelemetrySnapshot::default());
        assert_eq!(table.snapshot(gpu1, NOW), s1);

        // Updating gpu0 again after clear reuses its slot without disturbing gpu1.
        assert!(table.publish_power_volt(gpu0, 900_000, 120_000, 250_000, NOW));
        assert_eq!(table.snapshot(gpu0, NOW).power_mw, 120_000);
        assert_eq!(table.snapshot(gpu1, NOW), s1);
        assert_eq!(
            table.snapshot(u32::MAX, NOW),
            Gp10xTelemetrySnapshot::default()
        );
    }

    #[test]
    fn a_stopped_gpu_gives_its_telemetry_slot_back() {
        let table = Gp10xTelemetryTable::new();
        // More PCI locations than slots, one runtime at a time (hot-plug renumbering).
        for gpu in 0..(MAX_GP10X_TELEMETRY_GPUS as u32 + 8) {
            let gpu_id = (gpu + 1) << 8;
            assert!(table.publish_vid_calibration(gpu_id, 113, 450_000, 625_000));
            assert!(table.publish_power_volt(gpu_id, 843_750, 61_000, 250_000, 1));
            assert_eq!(table.snapshot(gpu_id, 1).power_mw, 61_000);
            table.clear(gpu_id);
            assert_eq!(table.snapshot(gpu_id, 1), Gp10xTelemetrySnapshot::default());
        }
        // Live GPUs still fill the table and the next one is refused, as before.
        for gpu in 0..MAX_GP10X_TELEMETRY_GPUS as u32 {
            assert!(table.publish_power_volt((gpu + 1) << 8, 843_750, 61_000, 0, 1));
        }
        assert!(!table.publish_power_volt(0x00ff_0000, 843_750, 61_000, 0, 1));
    }

    #[test]
    fn a_power_sample_nobody_refreshes_stops_reading_as_current() {
        const T0: u64 = 50_000_000_000;
        let table = Gp10xTelemetryTable::new();
        let gpu = 0x0000_0100;
        assert!(table.publish_power_volt(gpu, 843_750, 61_000, 250_000, T0));
        assert_eq!(table.snapshot(gpu, T0).power_mw, 61_000);
        assert_eq!(
            table.snapshot(gpu, T0 + POWER_SAMPLE_MAX_AGE_NS).power_mw,
            61_000
        );
        // Sampling stopped (latch, dead transport): the on-demand reader gets no sample.
        let stale = table.snapshot(gpu, T0 + POWER_SAMPLE_MAX_AGE_NS + 1);
        assert_eq!(stale.power_mw, 0);
        assert_eq!(stale.volt_uv, 843_750);
        // A new sample is current again.
        assert!(table.publish_power_volt(gpu, 843_750, 63_000, 250_000, T0 + 9_000_000_000));
        assert_eq!(table.snapshot(gpu, T0 + 9_500_000_000).power_mw, 63_000);
    }

    #[test]
    fn slow_transition_then_snapshot_past_max_age_reads_0() {
        const T0: u64 = 50_000_000_000;
        let table = Gp10xTelemetryTable::new();
        let gpu = 0x0000_0100;
        assert!(table.publish_power_volt(gpu, 843_750, 61_000, 250_000, T0));
        // Inside the sample's life the new rail is published and the acquired power stays.
        assert!(table.publish_transition_volt(gpu, 900_000, 250_000));
        let fresh = table.snapshot(gpu, T0 + POWER_SAMPLE_MAX_AGE_NS);
        assert_eq!(fresh.power_mw, 61_000);
        assert_eq!(fresh.volt_uv, 900_000);
        // The transition does not stamp that power again, so a read past its max age is 0.
        assert!(table.publish_transition_volt(gpu, 1_062_500, 250_000));
        let snap = table.snapshot(gpu, T0 + POWER_SAMPLE_MAX_AGE_NS + 1);
        assert_eq!(snap.power_mw, 0);
        assert_eq!(snap.volt_uv, 1_062_500);
    }

    #[test]
    fn interleaved_power_store_snapshot_rejects_in_progress_publication() {
        const T_OLD: u64 = 50_000_000_000;
        let table = Gp10xTelemetryTable::new();
        let gpu = 0x0000_0100;
        let t_new = T_OLD + POWER_SAMPLE_MAX_AGE_NS + 1;
        assert!(table.publish_power_volt(gpu, 843_750, 50_000, 250_000, T_OLD));
        assert_eq!(table.snapshot(gpu, t_new).power_mw, 0);

        let mut during = u32::MAX;
        assert!(table.publish_power_volt_between(
            gpu,
            900_000,
            90_000,
            250_000,
            t_new,
            |power_mw| during = power_mw,
        ));
        // Timestamp is stored, power is not. Rejecting the in-progress pair reads 0
        // rather than the expired 50_000 mW sample.
        assert_eq!(during, 0);
        assert_eq!(table.snapshot(gpu, t_new).power_mw, 90_000);
        assert_eq!(table.snapshot(gpu, t_new).volt_uv, 900_000);
    }

    #[test]
    fn resolve_power_limit_accepts_up_to_max_and_rejects_outside_range() {
        // Default off (0) -> exact VBIOS rated power.
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 0),
            Ok(250_000)
        );
        // In-range user limits enforce user value; boundary values accepted.
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 125_000),
            Ok(125_000)
        );
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 180_000),
            Ok(180_000)
        );
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 250_000),
            Ok(250_000)
        );
        // Values above rated are honoured up to the VBIOS max; above max is rejected.
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 300_000),
            Ok(300_000)
        );
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 301_000),
            Err(301_000)
        );
        assert_eq!(
            resolve_power_limit_mw(125_000, 220_000, 260_000, 250_000),
            Ok(250_000)
        );
        // Below VBIOS minimum is rejected for warning + fallback.
        assert_eq!(resolve_power_limit_mw(125_000, 250_000, 300_000, 1), Err(1));
        assert_eq!(
            resolve_power_limit_mw(125_000, 250_000, 300_000, 124_999),
            Err(124_999)
        );
    }

    #[test]
    fn governor_enforces_lower_user_power_limit_and_reports_unmet_floor() {
        let mut gov = Boost3Governor::new();
        // With 180 W user limit and 100 W draw (80 W headroom), climbs +6 bins per tick.
        assert_eq!(
            gov.step(Some(55), Some(100_000), 22, 21, 180_000, 84, false),
            6
        );
        assert_eq!(
            gov.step(Some(55), Some(100_000), 22, 21, 180_000, 84, false),
            12
        );
        // Deadband (170..=180 W): holds bin 12.
        assert_eq!(
            gov.step(Some(60), Some(175_000), 22, 21, 180_000, 84, false),
            12
        );
        // Above 180 W (196 W = +16 W -> drop 2 bins): steps down even though well under 250 W rated.
        let o = gov.step_checked(
            Some(60),
            Some(196_000),
            Boost3FaultKind::None,
            22,
            21,
            180_000,
            84,
            false,
        );
        assert_eq!(o.target_idx, 10);
        assert!(!o.power_limit_unmet);
        assert!(!o.power_limit_unmet_entered);
        // Emergency drop (> 180 W + 25 W = 205 W): drops straight to ladder floor (0).
        let o = gov.step_checked(
            Some(60),
            Some(210_000),
            Boost3FaultKind::None,
            22,
            21,
            180_000,
            84,
            false,
        );
        assert_eq!(o.target_idx, 0);
        // Dropping from bin 10 -> 0 is not yet held at floor.
        assert!(!o.power_limit_unmet);

        // User sets 125 W while rated ladder floor draws 155 W: holds index 0, reports unmet on tick 5.
        for tick in 1..BOOST3_FLOOR_LIMIT_UNMET_TICKS {
            let o = gov.step_checked(
                Some(62),
                Some(155_000),
                Boost3FaultKind::None,
                22,
                21,
                125_000,
                84,
                false,
            );
            assert_eq!(o.target_idx, 0, "tick {tick} must hold rated floor");
            assert!(!o.fail_closed);
            assert!(!o.power_limit_unmet, "tick {tick} should not report yet");
            assert!(!o.power_limit_unmet_entered);
        }
        let entered = gov.step_checked(
            Some(62),
            Some(155_000),
            Boost3FaultKind::None,
            22,
            21,
            125_000,
            84,
            false,
        );
        assert_eq!(entered.target_idx, 0);
        assert!(entered.power_limit_unmet);
        assert!(entered.power_limit_unmet_entered);
        assert!(gov.is_power_limit_unmet());

        // Subsequent ticks stay unmet without re-entering (no log spam).
        let steady = gov.step_checked(
            Some(62),
            Some(155_000),
            Boost3FaultKind::None,
            22,
            21,
            125_000,
            84,
            false,
        );
        assert_eq!(steady.target_idx, 0);
        assert!(steady.power_limit_unmet);
        assert!(!steady.power_limit_unmet_entered);

        // Raising the limit above current draw clears the unmet state and allows climbing again.
        let cleared = gov.step_checked(
            Some(62),
            Some(155_000),
            Boost3FaultKind::None,
            22,
            21,
            180_000,
            84,
            false,
        );
        assert!(!cleared.power_limit_unmet);
        assert!(!cleared.power_limit_unmet_entered);
        assert!(!gov.is_power_limit_unmet());
        assert_eq!(cleared.target_idx, 1);
    }

    #[test]
    fn resolve_thermal_target_accepts_lower_in_range_and_rejects_out_of_range() {
        // Default off (0) -> exact VBIOS target.
        assert_eq!(resolve_thermal_target_c(84, 0), Ok(84));
        // Boundary values: floor 60 C and exact VBIOS target 84 C.
        assert_eq!(
            resolve_thermal_target_c(84, MIN_USER_THERMAL_TARGET_C),
            Ok(60)
        );
        assert_eq!(resolve_thermal_target_c(84, 78), Ok(78));
        assert_eq!(resolve_thermal_target_c(84, 84), Ok(84));
        // Below sane floor (< 60 C) -> rejected.
        assert_eq!(
            resolve_thermal_target_c(84, 1),
            Err(ThermalTargetError::BelowFloor)
        );
        assert_eq!(
            resolve_thermal_target_c(84, 59),
            Err(ThermalTargetError::BelowFloor)
        );
        // Above VBIOS target (> 84 C, or > lower 75 C VBIOS) -> rejected.
        assert_eq!(
            resolve_thermal_target_c(84, 85),
            Err(ThermalTargetError::AboveVbios)
        );
        assert_eq!(
            resolve_thermal_target_c(84, 95),
            Err(ThermalTargetError::AboveVbios)
        );
        assert_eq!(
            resolve_thermal_target_c(75, 78),
            Err(ThermalTargetError::AboveVbios)
        );
    }

    #[test]
    fn bdf_u32_param_resolution_is_strict_and_fails_closed_on_bad_match() {
        // Absent BDF falls back to global; matched short/full BDF overrides global (last wins).
        let map = b"0000:01:00.0=78,02:00.0=0,01:00.0=75";
        assert_eq!(
            resolve_bdf_u32_param(80, map, 0, 1, 0, 0),
            (
                BdfU32Resolution::Value {
                    value: 75,
                    from_map: true
                },
                None
            )
        );
        assert_eq!(
            resolve_bdf_u32_param(80, map, 0, 2, 0, 0),
            (
                BdfU32Resolution::Value {
                    value: 0,
                    from_map: true
                },
                None
            )
        );
        assert_eq!(
            resolve_bdf_u32_param(80, map, 0, 3, 0, 0),
            (
                BdfU32Resolution::Value {
                    value: 80,
                    from_map: false
                },
                None
            )
        );

        // Matched BDF with non-numeric RHS fails closed instead of falling back to global.
        let bad_rhs = b"01:00.0=hot,02:00.0=76";
        assert_eq!(
            resolve_bdf_u32_param(78, bad_rhs, 0, 1, 0, 0),
            (BdfU32Resolution::InvalidMapValue(b"hot"), None)
        );
        assert_eq!(
            resolve_bdf_u32_param(78, bad_rhs, 0, 2, 0, 0),
            (
                BdfU32Resolution::Value {
                    value: 76,
                    from_map: true
                },
                Some(&b"01:00.0=hot"[..])
            )
        );

        // Only the GPU whose own value is invalid is told it falls back to stock.
        let (res, bad) = resolve_bdf_u32_param(78, bad_rhs, 0, 1, 0, 0);
        assert_eq!(res.warning(bad), Some((&b"hot"[..], true)));
        let (res, bad) = resolve_bdf_u32_param(78, bad_rhs, 0, 2, 0, 0);
        assert_eq!(res.warning(bad), Some((&b"01:00.0=hot"[..], false)));
        let (res, bad) = resolve_bdf_u32_param(78, b"02:00.0=76", 0, 2, 0, 0);
        assert_eq!(res.warning(bad), None);

        // Malformed entry is reported while valid entries still resolve.
        let bad_bdf = b"garbage,02:00.0=74";
        assert_eq!(
            resolve_bdf_u32_param(0, bad_bdf, 0, 2, 0, 0),
            (
                BdfU32Resolution::Value {
                    value: 74,
                    from_map: true
                },
                Some(&b"garbage"[..])
            )
        );
    }

    #[test]
    fn governor_backs_off_at_thermal_target_override_and_trip_safety_net_keeps_priority() {
        let mut gov = Boost3Governor::new();
        let mut therm = super::super::gp10x_mclk_p0::ThermalGuard::new();

        // Climb to bin 12 at 70 C under 78 C thermal target override (plenty of power headroom).
        assert_eq!(
            gov.step(Some(70), Some(150_000), 22, 21, 250_000, 78, false),
            6
        );
        assert_eq!(
            gov.step(Some(70), Some(150_000), 22, 21, 250_000, 78, false),
            12
        );
        // Deadband (77 C = target - 1): holds bin 12 (does not climb until <= 76 C).
        assert_eq!(
            gov.step(Some(77), Some(150_000), 22, 21, 250_000, 78, false),
            12
        );
        // At 78 C (override target, well below 84 C VBIOS target): steps down 2 bins.
        assert_eq!(
            gov.step(Some(78), Some(150_000), 22, 21, 250_000, 78, false),
            10
        );
        assert_eq!(
            gov.step(Some(79), Some(150_000), 22, 21, 250_000, 78, false),
            8
        );
        // Drops to 76 C (target - 2): resumes climbing.
        assert_eq!(
            gov.step(Some(76), Some(150_000), 22, 21, 250_000, 78, false),
            14
        );

        // Safety-net priority: gp10x_thermal_trip_c (e.g. 72 C) trips ThermalGuard even while
        // temp (73 C) is below thermal_target_c (78 C), forcing Boost 3.0 to rated (0).
        for _ in 0..3 {
            let _ = therm.step(Some(73), true, 72);
        }
        assert!(therm.p0_denied());
        let o = gov.step_checked(
            Some(73),
            Some(150_000),
            Boost3FaultKind::None,
            22,
            21,
            250_000,
            78,
            therm.p0_denied(),
        );
        assert_eq!(o.target_idx, 0);
        assert!(o.fail_closed);
    }

    #[test]
    fn resolve_voltage_cap_accepts_rated_to_stock_and_rejects_out_of_range() {
        let rated_uv = 843_750u32;
        let vrel_uv = 1_068_750u32;
        // Default off (0) -> exact stock V_rel(T).
        assert_eq!(resolve_voltage_cap_uv(vrel_uv, rated_uv, 0), Ok(vrel_uv));
        assert_eq!(
            resolve_voltage_cap_uv(1_012_500, rated_uv, 0),
            Ok(1_012_500)
        );
        assert_eq!(
            resolve_voltage_cap_uv(1_200_000, rated_uv, 0),
            Ok(MAX_BOOST3_VOLTAGE_UV)
        );
        // Exact boundaries: lowest whole mV >= rated (844 mV) and stock max (1068 mV).
        assert_eq!(resolve_voltage_cap_uv(vrel_uv, rated_uv, 844), Ok(844_000));
        assert_eq!(resolve_voltage_cap_uv(vrel_uv, rated_uv, 950), Ok(950_000));
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, 1000),
            Ok(1_000_000)
        );
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, MAX_BOOST3_VOLTAGE_MV),
            Ok(1_068_000)
        );
        // When live V_rel(T) is lower than the user cap, V_rel(T) still wins.
        assert_eq!(resolve_voltage_cap_uv(975_000, rated_uv, 1000), Ok(975_000));
        // A ceiling just above the cold rated voltage stops being valid once the live rated
        // voltage has risen above it: the caller must resolve against the live value.
        assert_eq!(resolve_voltage_cap_uv(vrel_uv, rated_uv, 850), Ok(850_000));
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv + 12_500, 850),
            Err(VoltageCapError::BelowRated)
        );
        // Below rated point -> rejected.
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, 1),
            Err(VoltageCapError::BelowRated)
        );
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, 800),
            Err(VoltageCapError::BelowRated)
        );
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, 843),
            Err(VoltageCapError::BelowRated)
        );
        // Above stock ceiling (or u32 overflow) -> rejected.
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, MAX_BOOST3_VOLTAGE_MV + 1),
            Err(VoltageCapError::AboveStock)
        );
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, 1100),
            Err(VoltageCapError::AboveStock)
        );
        assert_eq!(
            resolve_voltage_cap_uv(vrel_uv, rated_uv, u32::MAX),
            Err(VoltageCapError::AboveStock)
        );
    }

    #[test]
    fn governor_and_ladder_enforce_voltage_cap_together_with_power_and_thermal_controls() {
        // Build a representative 22-point ladder from rated (1582 MHz @ 843.75 mV) to top (1897 MHz @ 1062.5 mV).
        let mut ladder = Boost3Ladder::empty();
        ladder.points[0] = OperatingPoint {
            clocks: FllClocks {
                gpc_khz: 3_164_000,
                xbar_khz: 3_062_000,
                sys_khz: 2_835_000,
            },
            rail: LogicRail {
                target_uv: 843_750,
                minimum_uv: 781_250,
            },
        };
        for (i, slot) in ladder.points.iter_mut().enumerate().take(22).skip(1) {
            *slot = OperatingPoint {
                clocks: FllClocks {
                    gpc_khz: 3_164_000 + (i as u32) * 30_000,
                    xbar_khz: 3_062_000 + (i as u32) * 28_000,
                    sys_khz: 2_835_000 + (i as u32) * 25_000,
                },
                rail: LogicRail {
                    target_uv: 850_000 + ((i - 1) as u32) * 10_000,
                    minimum_uv: 781_250,
                },
            };
        }
        ladder.len = 22;

        // 950 mV cap selects entry 11 (950_000 uV) and refuses higher bins even with plenty of headroom.
        let cap_950_uv = resolve_voltage_cap_uv(1_068_750, 843_750, 950).unwrap();
        let cap_950_idx = ladder.cap_index_for_voltage(cap_950_uv);
        assert_eq!(cap_950_idx, 11);
        assert!(ladder.get(cap_950_idx).unwrap().rail.target_uv <= 950_000);
        assert!(ladder.get(cap_950_idx + 1).unwrap().rail.target_uv > 950_000);

        let mut gov = Boost3Governor::new();
        for _ in 0..5 {
            let idx = gov.step(
                Some(55),
                Some(120_000),
                ladder.len(),
                cap_950_idx,
                200_000,
                78,
                false,
            );
            assert!(idx <= cap_950_idx);
        }
        assert_eq!(gov.current_idx(), cap_950_idx);

        // Live lowering of the cap to 900 mV (entry 6) immediately clamps on the very next tick.
        let cap_900_uv = resolve_voltage_cap_uv(1_068_750, 843_750, 900).unwrap();
        let cap_900_idx = ladder.cap_index_for_voltage(cap_900_uv);
        assert_eq!(cap_900_idx, 6);
        assert_eq!(
            gov.step(
                Some(55),
                Some(120_000),
                ladder.len(),
                cap_900_idx,
                200_000,
                78,
                false
            ),
            cap_900_idx
        );

        // Combined: thermal target 78 C still steps down below the 900 mV cap when temp hits 78 C.
        assert_eq!(
            gov.step(
                Some(78),
                Some(160_000),
                ladder.len(),
                cap_900_idx,
                200_000,
                78,
                false
            ),
            4
        );
        // Combined: power limit 180 W still steps down below the cap when draw hits 196 W.
        assert_eq!(
            gov.step(
                Some(65),
                Some(196_000),
                ladder.len(),
                cap_900_idx,
                180_000,
                78,
                false
            ),
            2
        );

        // Cap at exact lower boundary (844 mV) holds rated index 0 (never below rated).
        let cap_floor_uv = resolve_voltage_cap_uv(1_068_750, 843_750, 844).unwrap();
        let cap_floor_idx = ladder.cap_index_for_voltage(cap_floor_uv);
        assert_eq!(cap_floor_idx, 0);
        assert_eq!(
            gov.step(
                Some(55),
                Some(120_000),
                ladder.len(),
                cap_floor_idx,
                200_000,
                78,
                false
            ),
            0
        );
    }

    #[test]
    fn effective_floor_idx_keeps_rated_default_and_unlocks_on_user_limit_or_target() {
        assert_eq!(effective_floor_idx(25, 250_000, 250_000, 84, 84), 25);
        assert_eq!(effective_floor_idx(25, 250_000, 200_000, 84, 84), 0);
        assert_eq!(effective_floor_idx(25, 250_000, 125_000, 84, 84), 0);
        assert_eq!(effective_floor_idx(25, 250_000, 250_000, 84, 78), 0);
        assert_eq!(effective_floor_idx(25, 250_000, 250_000, 84, 68), 0);
        assert_eq!(effective_floor_idx(25, 250_000, 200_000, 84, 78), 0);
        assert_eq!(effective_floor_idx(0, 250_000, 250_000, 84, 84), 0);
    }

    #[test]
    fn governor_default_floor_matches_legacy_behavior_tick_for_tick() {
        let rated_idx = 25usize;
        let boost_bins = 22usize;
        let full_len = rated_idx + boost_bins;
        let mut legacy = Boost3Governor::new();
        let mut shifted = Boost3Governor::new();
        shifted.reset_at(rated_idx);

        let trace = [
            (
                Some(50),
                Some(120_000),
                Boost3FaultKind::None,
                20usize,
                250_000u32,
                84u32,
                false,
            ),
            (
                Some(50),
                Some(120_000),
                Boost3FaultKind::None,
                20,
                250_000,
                84,
                false,
            ),
            (
                Some(55),
                Some(245_000),
                Boost3FaultKind::None,
                20,
                250_000,
                84,
                false,
            ),
            (
                Some(60),
                Some(268_000),
                Boost3FaultKind::None,
                20,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(200_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(84),
                Some(200_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(280_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(260_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(260_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(260_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(260_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(70),
                Some(260_000),
                Boost3FaultKind::None,
                16,
                250_000,
                84,
                false,
            ),
            (
                Some(55),
                None,
                Boost3FaultKind::PowerRpcError,
                20,
                250_000,
                84,
                false,
            ),
            (
                Some(55),
                Some(140_000),
                Boost3FaultKind::None,
                20,
                250_000,
                84,
                false,
            ),
            (
                Some(55),
                Some(140_000),
                Boost3FaultKind::None,
                20,
                250_000,
                84,
                false,
            ),
            (
                Some(55),
                Some(140_000),
                Boost3FaultKind::None,
                20,
                250_000,
                84,
                true,
            ),
        ];

        for (temp, pwr, fault, rel_cap, limit, target, denied) in trace {
            let l =
                legacy.step_checked(temp, pwr, fault, boost_bins, rel_cap, limit, target, denied);
            let s = shifted.step_with_floor(
                temp,
                pwr,
                fault,
                full_len,
                rated_idx,
                rated_idx,
                rated_idx + rel_cap,
                limit,
                target,
                denied,
            );
            assert_eq!(s.target_idx, l.target_idx + rated_idx);
            assert_eq!(s.fail_closed, l.fail_closed);
            assert_eq!(s.latched, l.latched);
            assert_eq!(s.newly_latched, l.newly_latched);
            assert_eq!(s.recovered, l.recovered);
            assert_eq!(s.power_limit_unmet, l.power_limit_unmet);
            assert_eq!(s.power_limit_unmet_entered, l.power_limit_unmet_entered);
        }
    }

    #[test]
    fn governor_steps_below_rated_for_power_limit_and_thermal_target_with_hysteresis() {
        let rated_idx = 25usize;
        let full_len = 47usize;
        let cap_idx = 46usize;
        let mut gov = Boost3Governor::new();
        gov.reset_at(rated_idx);

        let o1 = gov.step_with_floor(
            Some(70),
            Some(258_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            200_000,
            84,
            false,
        );
        assert_eq!(o1.target_idx, 18);
        assert!(!o1.power_limit_unmet);

        let o2 = gov.step_with_floor(
            Some(70),
            Some(218_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            200_000,
            84,
            false,
        );
        assert_eq!(o2.target_idx, 16);

        let hold = gov.step_with_floor(
            Some(70),
            Some(195_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            200_000,
            84,
            false,
        );
        assert_eq!(hold.target_idx, 16);

        let climb = gov.step_with_floor(
            Some(68),
            Some(185_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            200_000,
            84,
            false,
        );
        assert_eq!(climb.target_idx, 17);

        let th_drop = gov.step_with_floor(
            Some(68),
            Some(185_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            250_000,
            68,
            false,
        );
        assert_eq!(th_drop.target_idx, 15);

        let th_hold = gov.step_with_floor(
            Some(67),
            Some(150_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            250_000,
            68,
            false,
        );
        assert_eq!(th_hold.target_idx, 15);

        let th_climb = gov.step_with_floor(
            Some(66),
            Some(150_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            250_000,
            68,
            false,
        );
        assert_eq!(th_climb.target_idx, 17);

        let fault_below = gov.step_with_floor(
            Some(66),
            None,
            Boost3FaultKind::PowerRpcError,
            full_len,
            rated_idx,
            0,
            cap_idx,
            200_000,
            84,
            false,
        );
        assert!(fault_below.fail_closed);
        assert_eq!(fault_below.target_idx, 17);

        let denied_below = gov.step_with_floor(
            Some(90),
            Some(180_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            0,
            cap_idx,
            200_000,
            84,
            true,
        );
        assert!(denied_below.fail_closed);
        assert_eq!(denied_below.target_idx, 17);

        gov.reset_at(10);
        let restored = gov.step_with_floor(
            Some(65),
            Some(245_000),
            Boost3FaultKind::None,
            full_len,
            rated_idx,
            rated_idx,
            cap_idx,
            250_000,
            84,
            false,
        );
        assert_eq!(restored.target_idx, rated_idx);

        gov.reset_at(2);
        let mut entered_count = 0u32;
        for _ in 0..8 {
            let out = gov.step_with_floor(
                Some(65),
                Some(140_000),
                Boost3FaultKind::None,
                full_len,
                rated_idx,
                0,
                cap_idx,
                125_000,
                84,
                false,
            );
            if out.power_limit_unmet_entered {
                entered_count += 1;
            }
        }
        assert_eq!(gov.current_idx(), 0);
        assert_eq!(entered_count, 1);
        assert!(gov.is_power_limit_unmet());
    }

    fn test_vid_grid_ok(uv: u32) -> bool {
        uv >= 450_000 && (uv - 450_000).is_multiple_of(6_250)
    }

    #[test]
    fn warm_reacquire_uses_refreshed_ladder_rated_point_for_acquire_cap_and_recovery() {
        let (rom, fll_group, cold_status) = make_synthetic_ladder_fixture(0);
        let (_, _, warm_status) = make_synthetic_ladder_fixture(18_750);

        // Cold boot rated operating point (kept as `peak`, frequency bound only once Boost 3.0 is active).
        let boot_peak = OperatingPoint {
            clocks: FllClocks {
                gpc_khz: 3_164_000,
                xbar_khz: 3_062_000,
                sys_khz: 2_835_000,
            },
            rail: LogicRail {
                target_uv: 843_750,
                minimum_uv: 781_250,
            },
        };
        let mut ladder = Boost3Ladder::empty();
        ladder
            .populate_from_curve(
                &rom,
                &fll_group,
                &cold_status,
                boot_peak,
                152_000,
                1_068_750,
            )
            .unwrap();
        let mut stored_rated = boot_peak;
        let mut gov = Boost3Governor::new();
        gov.reset_at(ladder.rated_idx());

        // First (cold) acquire programs the cold rated point.
        let first_acquire = select_rated_operating_point(boot_peak, Some((&ladder, stored_rated)));
        assert_eq!(first_acquire, boot_peak);

        // Warm curve refresh raises VID at the exact same rated frequency (+18.75 mV = 3 VID steps).
        let warm_live = OperatingPoint {
            clocks: boot_peak.clocks,
            rail: LogicRail {
                target_uv: 862_500,
                minimum_uv: 781_250,
            },
        };
        let refreshed_rated = select_refreshed_rated_point(
            stored_rated,
            Some(warm_live),
            boot_peak.clocks.gpc_khz,
            test_vid_grid_ok,
        );
        assert_eq!(refreshed_rated, warm_live);
        ladder
            .populate_from_curve(
                &rom,
                &fll_group,
                &warm_status,
                refreshed_rated,
                152_000,
                1_068_750,
            )
            .unwrap();
        stored_rated = refreshed_rated;
        let ladder_rated = ladder.rated_point().unwrap();
        assert_eq!(ladder_rated, warm_live);

        // CUDA release resets governor to the ladder's rated index while hardware returns to P8.
        gov.reset_at(ladder.rated_idx());

        // Warm CUDA re-acquire must program the refreshed ladder rated rail, NOT cold `boot_peak`.
        let reacquire = select_rated_operating_point(boot_peak, Some((&ladder, stored_rated)));
        assert_eq!(reacquire, ladder_rated);
        assert_eq!(reacquire.rail, ladder_rated.rail);
        assert_eq!(reacquire.rail.target_uv, 862_500);
        assert_eq!(reacquire.clocks.gpc_khz, boot_peak.clocks.gpc_khz);

        // Voltage cap and fail-closed recovery use the same validated rated point as the ladder.
        assert_eq!(
            resolve_voltage_cap_uv(1_068_750, reacquire.rail.target_uv, 850),
            Err(VoltageCapError::BelowRated)
        );
        let boosted = ladder.get(ladder.len() - 1).unwrap();
        let mut cur = boosted;
        let mut stepped_to = None;
        let out = execute_fail_closed_step_down(
            &mut stepped_to,
            &mut cur,
            reacquire,
            |_| false,
            |dst, pt| {
                *dst = Some(pt);
                Ok(())
            },
            |_, _| unreachable!(),
            |_, _| unreachable!(),
            |_| unreachable!(),
        );
        assert_eq!(out, FailClosedOutcome::SteppedToRated);
        assert_eq!(stepped_to, Some(ladder_rated));
        assert_eq!(cur, ladder_rated);

        // Empty ladder falls back to stored_rated (still not cold boot_peak); absent Boost 3.0 uses boot_peak.
        let empty = Boost3Ladder::empty();
        assert_eq!(
            select_rated_operating_point(boot_peak, Some((&empty, stored_rated))),
            stored_rated
        );
        assert_eq!(select_rated_operating_point(boot_peak, None), boot_peak);
    }

    #[test]
    fn select_refreshed_rated_point_enforces_peak_frequency_bound_and_vid_validity() {
        let peak = test_point(3_164_000, 843_750);
        let current = test_point(3_164_000, 850_000);

        // Higher VID at same frequency on grid -> accepted.
        let warmer = test_point(3_164_000, 862_500);
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(warmer),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            warmer
        );

        // Frequency above boot-time peak -> rejected (peak acts as frequency bound).
        let faster = test_point(3_177_000, 862_500);
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(faster),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            current
        );

        // Voltage above Boost 3.0 ceiling -> rejected.
        let over_volt = test_point(3_164_000, MAX_BOOST3_VOLTAGE_UV + 6_250);
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(over_volt),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            current
        );

        // Off-grid VID voltage -> rejected so acquire/recovery never fail set_verified_voltage.
        let off_grid = test_point(3_164_000, 860_000);
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(off_grid),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            current
        );

        // Zero clocks or invalid rail bounds -> rejected.
        let mut zero_clk = warmer;
        zero_clk.clocks.gpc_khz = 0;
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(zero_clk),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            current
        );
        let mut zero_min = warmer;
        zero_min.rail.minimum_uv = 0;
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(zero_min),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            current
        );
        let mut inverted_rail = warmer;
        inverted_rail.rail.minimum_uv = inverted_rail.rail.target_uv + 6_250;
        assert_eq!(
            select_refreshed_rated_point(
                current,
                Some(inverted_rail),
                peak.clocks.gpc_khz,
                test_vid_grid_ok
            ),
            current
        );
        assert_eq!(
            select_refreshed_rated_point(current, None, peak.clocks.gpc_khz, test_vid_grid_ok),
            current
        );
    }

    #[test]
    fn on_raise_preserves_latch_until_explicit_release_reset() {
        let rated_idx = 3;
        let mut gov = Boost3Governor::new();

        // Fresh unlatched raise resets at rated_idx and enables fast tick.
        assert!(gov.on_raise_at(rated_idx));
        assert!(!gov.is_latched());
        assert_eq!(gov.current_idx(), rated_idx);

        // Transition failure latches at rated; a re-raise while still latched keeps the latch
        // and fault counters and keeps fast tick off.
        gov.record_transition_failure_at(rated_idx);
        assert!(gov.is_latched());
        assert!(!gov.on_raise_at(rated_idx));
        assert!(gov.is_latched());
        assert_eq!(gov.current_idx(), rated_idx);
        assert_eq!(gov.session_failures(), 1);
        assert_eq!(gov.consecutive_failures(), 1);

        // Explicit release boundary clears the latch; the next acquire re-enables fast tick.
        gov.reset_at(rated_idx);
        assert!(!gov.is_latched());
        assert!(gov.on_raise_at(rated_idx));
        assert!(!gov.is_latched());
        assert_eq!(gov.current_idx(), rated_idx);

        // Repeated telemetry failures also latch and survive a re-raise.
        for _ in 0..BOOST3_MAX_CONSECUTIVE_FAILURES {
            let _ = gov.step_with_floor(
                Some(60),
                None,
                Boost3FaultKind::PowerRpcError,
                10,
                rated_idx,
                rated_idx,
                9,
                250_000,
                84,
                false,
            );
        }
        assert!(gov.is_latched());
        assert!(!gov.on_raise_at(rated_idx));
        assert!(gov.is_latched());
        assert_eq!(gov.consecutive_failures(), BOOST3_MAX_CONSECUTIVE_FAILURES);
        assert_eq!(gov.session_failures(), BOOST3_MAX_CONSECUTIVE_FAILURES);
    }

    #[test]
    fn demand_tick_raise_after_fail_closed_latch_keeps_latch_and_fast_tick_off() {
        use super::super::gp107_boost::{
            self, Admission, Demand, Owner, Policy, ACQUIRE_CUDA, CLEAR_CUDA, PERMANENT,
        };

        struct MockClockPolicy {
            rated_idx: usize,
            rated: OperatingPoint,
            baseline: OperatingPoint,
            current: OperatingPoint,
            raised: bool,
            fast_tick_on: bool,
            gov: Boost3Governor,
        }

        impl MockClockPolicy {
            fn restore_to_baseline(&mut self) {
                self.fast_tick_on = false;
                self.raised = false;
                self.current = self.baseline;
            }

            fn raise_to_rated(&mut self) {
                if self.raised {
                    return;
                }
                // Mirrors ClockHardware::raise calling restore() before raising.
                self.restore_to_baseline();
                self.raised = true;
                self.current = self.rated;
                self.fast_tick_on = self.gov.on_raise_at(self.rated_idx);
            }
        }

        impl Policy for MockClockPolicy {
            fn admit_cuda(&mut self) -> Result<Admission, NvStatus> {
                Ok(Admission {
                    cuda_selector: 0x13,
                    highest_target: 1,
                })
            }

            fn acquire_cuda(&mut self, _target: u32) -> Result<(), NvStatus> {
                self.raise_to_rated();
                Ok(())
            }

            fn update_demand(&mut self, demand: Demand) -> Result<(), gp107_boost::DemandError> {
                if demand.highest_target.is_some() {
                    self.raise_to_rated();
                } else {
                    self.restore_to_baseline();
                    self.gov.reset_at(self.rated_idx);
                }
                Ok(())
            }
        }

        let rated_idx = 2;
        let baseline = test_point(1_215_000, 775_000);
        let rated = test_point(3_164_000, 843_750);
        let boosted = test_point(3_746_000, 1_050_000);

        let mut boost = gp107_boost::State::default();
        let mut owner = Owner::default();
        let mut policy = MockClockPolicy {
            rated_idx,
            rated,
            baseline,
            current: baseline,
            raised: false,
            fast_tick_on: false,
            gov: Boost3Governor::new(),
        };
        policy.gov.reset_at(rated_idx);

        // 1. Acquire permanent CUDA reference -> raised at rated, unlatched, fast tick on.
        boost
            .control(&mut owner, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        assert!(policy.raised);
        assert!(policy.fast_tick_on);
        assert!(!policy.gov.is_latched());

        // 2. Boost above rated, then fail closed via RestoredToBaseline while permanent ref is held.
        policy.current = boosted;
        let mut cur = policy.current;
        let out = execute_fail_closed_step_down(
            &mut policy,
            &mut cur,
            rated,
            |_| false,
            |_, _| Err(NvStatus::NOT_SUPPORTED),
            |_, _| Err(NvStatus::NOT_SUPPORTED),
            |_, _| unreachable!(),
            |p| {
                p.restore_to_baseline();
                Ok(())
            },
        );
        assert_eq!(
            out,
            FailClosedOutcome::RestoredToBaseline(NvStatus::NOT_SUPPORTED)
        );
        policy.gov.record_transition_failure_at(rated_idx);
        policy.fast_tick_on = false;
        assert!(!policy.raised);
        assert!(policy.gov.is_latched());
        assert!(!policy.fast_tick_on);

        // 3. Next demand tick calls raise() while permanent CUDA ref is still held:
        //    must keep the latch set and fast tick off.
        let demand = boost.tick(&mut policy).unwrap();
        assert!(demand.highest_target.is_some());
        assert!(policy.raised);
        assert_eq!(policy.current, rated);
        assert!(policy.gov.is_latched());
        assert!(!policy.fast_tick_on);

        // Governor tick still refuses to boost above rated.
        let held = policy.gov.step_with_floor(
            Some(50),
            Some(120_000),
            Boost3FaultKind::None,
            10,
            rated_idx,
            rated_idx,
            9,
            250_000,
            84,
            false,
        );
        assert!(held.latched);
        assert_eq!(held.target_idx, rated_idx);

        // 4. Release the permanent CUDA reference: final linger tick stays latched, then
        //    zero-demand tick restores to baseline and clears the latch.
        boost
            .control(&mut owner, &mut policy, CLEAR_CUDA, 0)
            .unwrap();
        assert!(boost.tick(&mut policy).unwrap().highest_target.is_some());
        assert!(policy.gov.is_latched());
        assert!(!policy.fast_tick_on);

        assert!(boost.tick(&mut policy).unwrap().highest_target.is_none());
        assert!(!policy.raised);
        assert!(!policy.gov.is_latched());
        assert!(!policy.fast_tick_on);

        // 5. New acquire after release starts a fresh unlatched session with fast tick on.
        boost
            .control(&mut owner, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        assert!(policy.raised);
        assert!(!policy.gov.is_latched());
        assert!(policy.fast_tick_on);

        // 6. SteppedToRatedTwoPhase latch + demand tick also keeps latch set and fast tick off.
        policy.current = boosted;
        let mut cur = policy.current;
        let out = execute_fail_closed_step_down(
            &mut policy,
            &mut cur,
            rated,
            |_| false,
            |_, _| Err(NvStatus::NOT_SUPPORTED),
            |_, _| Ok(()),
            |_, _| Ok(()),
            |_| unreachable!(),
        );
        assert_eq!(
            out,
            FailClosedOutcome::SteppedToRatedTwoPhase(NvStatus::NOT_SUPPORTED)
        );
        policy.current = cur;
        policy.gov.record_transition_failure_at(rated_idx);
        policy.fast_tick_on = false;
        assert!(boost.tick(&mut policy).unwrap().highest_target.is_some());
        assert!(policy.gov.is_latched());
        assert!(!policy.fast_tick_on);
    }

    #[test]
    fn pmgr_ownership_unload_rejected_keeps_ownership_and_fails_setup() {
        let mut pmgr = PmgrOwnership::default();
        assert!(!pmgr.is_owned());
        assert!(!pmgr.requires_falcon_reset());

        // PMGR_LOAD acknowledged -> PMGR is owned.
        assert_eq!(pmgr.record_load(Ok(NvStatus::OK), true, false), Ok(()));
        assert!(pmgr.is_owned());
        assert!(pmgr.requires_falcon_reset());

        // First sample is unusable and PMGR_UNLOAD is rejected without poisoning transport.
        let rejected = NvStatus::NOT_SUPPORTED;
        assert_eq!(pmgr.record_unload(Err(rejected)), Err(rejected));
        assert!(pmgr.is_owned());
        assert!(pmgr.requires_falcon_reset());

        // Setup must fail instead of falling back to the legacy runtime with an orphaned PMGR.
        assert_eq!(pmgr.resolve_setup_fallback(false, rejected), Err(rejected));

        // A clean detach without a verified Falcon reset must not clear ownership.
        pmgr.record_stop_completed(false);
        assert!(pmgr.is_owned());

        // Only a verified Falcon reset clears remaining PMGR ownership.
        pmgr.record_stop_completed(true);
        assert!(!pmgr.is_owned());
        assert!(!pmgr.requires_falcon_reset());
    }

    #[test]
    fn pmgr_ownership_unload_acked_releases_and_allows_legacy_fallback() {
        let mut pmgr = PmgrOwnership::default();
        assert_eq!(pmgr.record_load(Ok(NvStatus::OK), true, false), Ok(()));
        assert!(pmgr.is_owned());

        // Acknowledged PMGR_UNLOAD releases ownership and allows fallback on a healthy transport.
        let invalid_state = NvStatus(0x40);
        assert_eq!(pmgr.record_unload(Ok(())), Ok(()));
        assert!(!pmgr.is_owned());
        assert!(!pmgr.requires_falcon_reset());
        assert_eq!(pmgr.resolve_setup_fallback(false, invalid_state), Ok(()));

        // Even after release, an unhealthy transport still fails setup.
        assert_eq!(
            pmgr.resolve_setup_fallback(true, invalid_state),
            Err(invalid_state)
        );

        // Repeated unload when already released is a no-op.
        assert_eq!(pmgr.record_unload(Err(NvStatus::NOT_SUPPORTED)), Ok(()));
        assert!(!pmgr.is_owned());
    }

    #[test]
    fn pmgr_ownership_load_rejection_vs_ambiguous_publish() {
        let invalid_state = NvStatus(0x40);
        // Clean firmware rejection without poisoning leaves PMGR unloaded -> fallback allowed.
        let mut pmgr = PmgrOwnership::default();
        assert_eq!(
            pmgr.record_load(Ok(NvStatus::NOT_SUPPORTED), true, false),
            Err(NvStatus::NOT_SUPPORTED)
        );
        assert!(!pmgr.is_owned());
        assert_eq!(
            pmgr.resolve_setup_fallback(false, NvStatus::NOT_SUPPORTED),
            Ok(())
        );

        // Pre-publish I/O failure leaves PMGR unloaded.
        let mut pmgr = PmgrOwnership::default();
        assert_eq!(
            pmgr.record_load(Err(invalid_state), false, false),
            Err(invalid_state)
        );
        assert!(!pmgr.is_owned());

        // Published PMGR_LOAD that times out (transport unhealthy) may have loaded PMGR.
        let mut pmgr = PmgrOwnership::default();
        let timeout = NvStatus(0x65);
        assert_eq!(pmgr.record_load(Ok(timeout), true, true), Err(timeout));
        assert!(pmgr.is_owned());
        assert!(pmgr.requires_falcon_reset());
        assert_eq!(pmgr.resolve_setup_fallback(true, timeout), Err(timeout));

        // Published PMGR_LOAD with an unretired reply error also tracks ownership.
        let mut pmgr = PmgrOwnership::default();
        assert_eq!(
            pmgr.record_load(Err(invalid_state), true, true),
            Err(invalid_state)
        );
        assert!(pmgr.is_owned());
        assert_eq!(
            pmgr.resolve_setup_fallback(true, invalid_state),
            Err(invalid_state)
        );
    }

    #[test]
    fn pmgr_ownership_retry_unload_on_stop_after_setup_rejection() {
        let mut pmgr = PmgrOwnership::default();
        assert_eq!(pmgr.record_load(Ok(NvStatus::OK), true, false), Ok(()));

        // Unload rejected during setup cleanup -> still owned, setup fails.
        assert_eq!(
            pmgr.record_unload(Err(NvStatus::NOT_SUPPORTED)),
            Err(NvStatus::NOT_SUPPORTED)
        );
        assert!(pmgr.is_owned());
        assert_eq!(
            pmgr.resolve_setup_fallback(false, NvStatus::NOT_SUPPORTED),
            Err(NvStatus::NOT_SUPPORTED)
        );

        // Retried unload on teardown acknowledged -> released.
        assert_eq!(pmgr.record_unload(Ok(())), Ok(()));
        assert!(!pmgr.is_owned());
        assert!(!pmgr.requires_falcon_reset());
    }

    #[test]
    fn cap_index_for_voltage_returns_rated_index_even_above_vrel_limit() {
        // precedence not decided; needs REA/bench
        let mut ladder = Boost3Ladder::empty();
        let voltages_uv = [790_000, 820_000, 850_000, 900_000, 950_000];
        for (i, &target_uv) in voltages_uv.iter().enumerate() {
            ladder.points[i] = OperatingPoint {
                clocks: FllClocks {
                    gpc_khz: 2_800_000 + (i as u32) * 150_000,
                    xbar_khz: 2_700_000 + (i as u32) * 140_000,
                    sys_khz: 2_500_000 + (i as u32) * 120_000,
                },
                rail: LogicRail {
                    target_uv,
                    minimum_uv: 781_250,
                },
            };
        }
        ladder.len = voltages_uv.len();
        ladder.rated_idx = 2; // 850_000 uV

        // Even when vrel_uv is below the rated point (and sub-rated points fit under vrel_uv),
        // cap_index_for_voltage currently returns rated_idx rather than stepping below rated.
        assert_eq!(ladder.cap_index_for_voltage(825_000), ladder.rated_idx());
        assert!(ladder.get(ladder.rated_idx()).unwrap().rail.target_uv > 825_000);
        assert_eq!(ladder.cap_index_for_voltage(750_000), ladder.rated_idx());

        // Above the rated point, it selects the highest index at or below min(vrel_uv, MAX).
        assert_eq!(ladder.cap_index_for_voltage(910_000), 3);

        // Even when the rated point itself exceeds MAX_BOOST3_VOLTAGE_UV (with a monotonic
        // ladder), rated_idx is still returned.
        ladder.points[2].rail.target_uv = MAX_BOOST3_VOLTAGE_UV + 25_000;
        ladder.points[3].rail.target_uv = MAX_BOOST3_VOLTAGE_UV + 50_000;
        ladder.points[4].rail.target_uv = MAX_BOOST3_VOLTAGE_UV + 75_000;
        assert_eq!(
            ladder.cap_index_for_voltage(MAX_BOOST3_VOLTAGE_UV + 50_000),
            ladder.rated_idx()
        );
    }
}
