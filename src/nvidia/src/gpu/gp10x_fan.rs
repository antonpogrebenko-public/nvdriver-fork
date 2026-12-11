//! GP102 PMU fan cooler and fan policy payloads (`UNIT_FAN = 0x12`), built from VBIOS tables.
//!
//! Evidence:
//! - `NVIDIA/open-gpu-doc` `BIOS-Information-Table.html`: BIT `P` v2 `+0x58` (Fan Cooler), `+0x5c` (Fan Policy)
//! - `CTCaer/switch-l4t-kernel-nvgpu@1ae0167` `gpmuifboardobj.h`: `NV_PMU_RPC_ID_FAN_BOARD_OBJ_GRP_CMD`, E32 headers
//! - Nouveau `nvkm/subdev/bios/{fan,gpio}.c` & `nvkm/subdev/therm/gm107.c`: Fan Cooler v1.0, DCB GPIO v4.1, `0x10eb10`
//! - Original-driver mmiotrace (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt`:
//!   L177261-L177264 register preconditions; L779229-L779518 class 0x16; L780056-L780353 class 0x17;
//!   L780420-L780690 load; L1110730-L1110995 unload)

use super::{gp10x_mclk_p0::PCI_ID_GTX_1080_TI, pmu_pmgr::write_boardobjgrp_e32_header, rom_bit};
use crate::le;
use nv_rs_abi::NvStatus;

pub const UNIT_FAN: u8 = 0x12;
pub const FUNC_LOAD: u8 = 0x01;
pub const LOAD_RPC_BYTES: usize = 0x14;

pub const CLASS_COOLER: u8 = 0x16;
pub const COOLER_SURFACE_OFFSET: u32 = 0x01_0650;
pub const COOLER_HEADER_BYTES: usize = 0x10;
pub const COOLER_OBJECT_BYTES: usize = 0x50;
pub const COOLER_GROUP_BYTES: usize = COOLER_HEADER_BYTES + 32 * COOLER_OBJECT_BYTES;
pub const COOLER_SCRATCH_BYTES: usize = COOLER_OBJECT_BYTES;

pub const CLASS_POLICY: u8 = 0x17;
pub const POLICY_SURFACE_OFFSET: u32 = 0x01_1060;
pub const POLICY_HEADER_BYTES: usize = 0x10;
pub const POLICY_OBJECT_BYTES: usize = 0x70;
pub const POLICY_GROUP_BYTES: usize = POLICY_HEADER_BYTES + 32 * POLICY_OBJECT_BYTES;
pub const POLICY_SCRATCH_BYTES: usize = POLICY_OBJECT_BYTES;

pub const PWM_CONFIG_REG: u32 = 0x0010_eb10;
pub const EXPECTED_PWM_CONFIG: u32 = 0x1900_03e8;
pub const PWM_PERIOD_MASK: u32 = 0x1fff;
pub const PWM_CONFIG_FLAGS_MASK: u32 = !PWM_PERIOD_MASK;
pub const EXPECTED_PWM_CONFIG_FLAGS: u32 = EXPECTED_PWM_CONFIG & PWM_CONFIG_FLAGS_MASK;
/// Plausible live SCI fan PWM period bounds at 27 MHz XTAL: 540..=2700 (50 kHz..=10 kHz),
/// bracketing the 21-28 kHz 4-wire PWM spec and both observed 1000 (27 kHz) and 1080 (25 kHz)
/// periods while rejecting 0, coarse dividers, and saturated 0x1fff.
pub const MIN_PWM_PERIOD: u32 = 540;
pub const MAX_PWM_PERIOD: u32 = 2700;
pub const THERM_REF_REG: u32 = 0x0002_04b0;
pub const EXPECTED_THERM_REF: u32 = 0x0000_0060;

const BIT_P_FAN_COOLER_PTR: usize = 0x58;
const BIT_P_FAN_POLICY_PTR: usize = 0x5c;
const VBIOS_COOLER_VERSION: u8 = 0x10;
const VBIOS_COOLER_HEADER_BYTES: usize = 4;
const VBIOS_COOLER_ENTRY_BYTES: usize = 0x1a;
const VBIOS_POLICY_VERSION: u8 = 0x10;
const VBIOS_POLICY_HEADER_BYTES: usize = 5;
const VBIOS_POLICY_ENTRY_BYTES: usize = 0x35;

const COOLER_TYPE_NONE: u8 = 0x00;
const COOLER_TYPE_ACTIVE_PWM_TACH_CORR: u8 = 0x02;
const POLICY_TYPE_NONE: u8 = 0x00;
const POLICY_TYPE_IIR_TJ_FIXED_DUAL_SLOPE_PWM: u8 = 0x01;

const DCB_GPIO_FUNC_FAN: u8 = 0x09;
const PWM_SOURCE_SCI_FAN: u32 = 0x0a;
const COOLER_SCALING_UNITY_SFXP4_12: u16 = 0x1000;
const CUSTOM_IIR_GAIN_MIN: u16 = 0x199a;
const CUSTOM_IIR_LONG_TERM_SAMPLING_RATIO: u8 = 1;
const CUSTOM_IIR_WIDTH_LOWER_24_8: i32 = 0x0080;
const CUSTOM_IIR_WIDTH_UPPER_24_8: i32 = 0x0400;

/// Operating mode selected by the `gp10x_fan_pmu` module parameter:
/// - `0`: off (do not touch PMU unit `0x12`)
/// - `1`: parse VBIOS, build cooler/policy payloads, and upload/load via PMU unit `0x12`
/// - `2`: dry-run (parse VBIOS, build and log both payloads in full hex; send nothing to unit `0x12`)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FanPmuMode {
    Off,
    Enable,
    DryRun,
}

impl FanPmuMode {
    pub fn from_param(value: u32) -> Self {
        match value {
            1 => Self::Enable,
            2 => Self::DryRun,
            _ => Self::Off,
        }
    }
}

/// Diagnostic code emitted via `io.note(0x4c47_0220, reason as u32)` on clean refusal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum FanRefusal {
    UnsupportedDevice = 1,
    RegisterMismatch = 2,
    BitOrTableHeader = 3,
    CoolerEntry = 4,
    DcbGpio = 5,
    PolicyEntry = 6,
    FanStopUnsupported = 7,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CoolerEntry {
    cooler_type: u8,
    pwm_min_pct: u8,
    pwm_max_pct: u8,
    tach_rate: u8,
    tach_pin: u8,
    pwm_inverted: bool,
    pwm_period: u32,
    therm_ref: u32,
    rpm_min: u16,
    rpm_max: u16,
    prop_gain: u16,
    max_fan_hold_ms: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct PolicyEntry {
    policy_type: u8,
    cooler_idx: u8,
    sampling_period_ms: u16,
    iir_gain_min: u16,
    iir_gain_max: u16,
    iir_gain_short_term: u16,
    iir_long_term_sampling_ratio: u8,
    iir_filter_power: u8,
    iir_filter_width_upper: i16,
    iir_filter_width_lower: i16,
    pwm_low_pct: u8,
    pwm_mid_pct: u8,
    pwm_high_pct: u8,
    tj_low: i16,
    rpm_low: u16,
    tj_mid: i16,
    rpm_mid: u16,
    tj_high: i16,
    rpm_high: u16,
    fan_stop_power_topology_idx: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FanTables {
    cooler: CoolerEntry,
    policy: PolicyEntry,
    custom_override: Option<EffectiveCurve>,
}

pub const MIN_CURVE_POINTS: usize = 2;
pub const MAX_CURVE_POINTS: usize = 8;
pub const MAX_CURVE_TEMP_C: u8 = 105;
pub const FAN_CURVE_SUMMARY_SAMPLES: usize = 10;

/// One `(temp_c, pwm_pct)` knot of a user-supplied fan curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FanCurvePoint {
    pub temp_c: u8,
    pub pwm_pct: u8,
}

/// Validated user-supplied fan curve (`2..=8` strictly increasing temperature knots,
/// monotonically non-decreasing PWM percentages in `0..=100`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FanCurve {
    points: [FanCurvePoint; MAX_CURVE_POINTS],
    len: usize,
}

/// Rejection reason for an invalid `gp10x_fan_curve` / `gp10x_fan_curve_map` entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum FanCurveError {
    Empty = 1,
    TooFewPoints = 2,
    TooManyPoints = 3,
    MalformedPoint = 4,
    TempOutOfRange = 5,
    NonMonotonicTemp = 6,
    PctOutOfRange = 7,
    DecreasingPct = 8,
}

/// Effective PMU dual-slope curve parameters encoded into `CLASS_COOLER` and `CLASS_POLICY`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EffectiveCurve {
    pub is_custom: bool,
    pub responsive_iir: bool,
    pub pwm_min_pct: u8,
    pub pwm_max_pct: u8,
    pub rpm_min: u16,
    pub rpm_max: u16,
    pub tj_mid_24_8: i32,
    pub pwm_mid_16_16: u32,
    pub pwm_slope0_8_24: u32,
    pub pwm_slope1_8_24: u32,
    pub rpm_mid: u32,
    pub rpm_slope0_24_8: u32,
    pub rpm_slope1_24_8: u32,
}

/// ABI-stable summary of the active/dry-run GP102 fan curve shared with C logging and hwmon.
/// Must match `struct nv_rs_fan_curve_info` in `kernel-open/nvidia/hwmon_adapter.h` (44 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct FanCurveInfo {
    pub is_custom: u8,
    pub pwm_min_pct: u8,
    pub pwm_max_pct: u8,
    pub pwm_mid_pct: u8,
    pub rpm_min: u16,
    pub rpm_max: u16,
    pub rpm_mid: u16,
    pub sample_count: u8,
    pub _pad: u8,
    pub tj_mid_c10: i32,
    pub pwm_slope0_c100: u32,
    pub pwm_slope1_c100: u32,
    pub sample_temps: [u8; FAN_CURVE_SUMMARY_SAMPLES],
    pub sample_pwms: [u8; FAN_CURVE_SUMMARY_SAMPLES],
}

/// Result of resolving `gp10x_fan_curve` + `gp10x_fan_curve_map` for a PCI BDF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FanCurveResolution<'a> {
    /// No custom curve configured (or explicitly disabled via `off`/`vbios`/empty BDF override).
    Vbios,
    /// Valid custom curve to merge (`max(vbios, custom)`) into the PMU tables.
    Custom(FanCurve),
    /// Invalid custom curve specification; caller logs a warning and falls back to VBIOS.
    Invalid {
        err: FanCurveError,
        from_map: bool,
        raw: &'a [u8],
    },
}

pub fn is_supported_device(pci_id: u32) -> bool {
    pci_id == PCI_ID_GTX_1080_TI
}

pub fn is_sane_pwm_period(pwm_period: u32) -> bool {
    pwm_period != 0
        && (pwm_period & !PWM_PERIOD_MASK) == 0
        && (MIN_PWM_PERIOD..=MAX_PWM_PERIOD).contains(&pwm_period)
}

pub fn registers_match(pwm_cfg0: u32, therm_ref: u32) -> bool {
    let therm_bus_err = therm_ref == u32::MAX || (therm_ref & 0xfff0_0000) == 0xbad0_0000;
    let flags_ok = (pwm_cfg0 & PWM_CONFIG_FLAGS_MASK) == EXPECTED_PWM_CONFIG_FLAGS;
    let period = pwm_cfg0 & PWM_PERIOD_MASK;
    flags_ok && is_sane_pwm_period(period) && !therm_bus_err && (1..=0xff).contains(&therm_ref)
}

/// A 24-bit field; `le` has no three-byte reader.
fn le24(bytes: &[u8], off: usize) -> u32 {
    u32::from(le::idx::u16(bytes, off)) | u32::from(bytes[off + 2]) << 16
}

fn pct_to_ufxp16_16(pct: u8) -> u32 {
    ((u32::from(pct) << 16) + 50) / 100
}

fn sfxp11_5_to_24_8(raw: i16) -> i32 {
    i32::from(raw) << 3
}

fn dcb_gpio_entries(rom: &[u8]) -> Result<&[[u8; 5]], FanRefusal> {
    let dcb_off = usize::from(le::get::u16(rom, 0x36).ok_or(FanRefusal::DcbGpio)?);
    let dcb_hdr = rom
        .get(dcb_off..dcb_off.saturating_add(12))
        .filter(|_| dcb_off != 0)
        .ok_or(FanRefusal::DcbGpio)?;
    if dcb_hdr[0] != 0x41 || dcb_hdr[1] < 12 || dcb_hdr[6..10] != [0xcb, 0xbd, 0xdc, 0x4e] {
        return Err(FanRefusal::DcbGpio);
    }
    let gpio_off = usize::from(le::idx::u16(dcb_hdr, 10));
    let gpio_tbl = rom
        .get(gpio_off..)
        .filter(|_| gpio_off != 0)
        .ok_or(FanRefusal::DcbGpio)?;
    let &[0x41, hdr_len, count, 5, ..] = gpio_tbl else {
        return Err(FanRefusal::DcbGpio);
    };
    if hdr_len < 4 || count == 0 || count > 64 {
        return Err(FanRefusal::DcbGpio);
    }
    let start = usize::from(hdr_len);
    let end = start + usize::from(count) * 5;
    let body = gpio_tbl.get(start..end).ok_or(FanRefusal::DcbGpio)?;
    Ok(body.as_chunks::<5>().0)
}

fn lookup_dcb_gpio(entries: &[[u8; 5]], target_func: u8) -> Result<(u8, bool), FanRefusal> {
    for row in entries {
        if row[1] == target_func {
            let pin = row[0] & 0x3f;
            let log0 = (row[4] & 0x30) >> 4;
            return Ok((pin, (log0 & 1) != 0));
        }
    }
    Err(FanRefusal::DcbGpio)
}

fn bit_perf_table<'a>(rom: &'a [u8], token: &[u8], ptr_off: usize) -> Result<&'a [u8], FanRefusal> {
    if ptr_off + 4 > token.len() {
        return Err(FanRefusal::BitOrTableHeader);
    }
    let offset = le::idx::u32(token, ptr_off) as usize;
    rom.get(offset..)
        .filter(|_| offset != 0)
        .ok_or(FanRefusal::BitOrTableHeader)
}

impl FanTables {
    #[inline(never)]
    pub fn from_rom(
        rom: &[u8],
        pci_id: u32,
        pwm_cfg0: u32,
        therm_ref: u32,
    ) -> Result<Self, FanRefusal> {
        if !is_supported_device(pci_id) {
            return Err(FanRefusal::UnsupportedDevice);
        }
        if !registers_match(pwm_cfg0, therm_ref) {
            return Err(FanRefusal::RegisterMismatch);
        }

        let bit = rom_bit::locate(rom, 0).map_err(|_| FanRefusal::BitOrTableHeader)?;
        if bit.status != NvStatus::OK {
            return Err(FanRefusal::BitOrTableHeader);
        }
        let perf = rom_bit::find_bit_token(rom, bit.offset, rom_bit::BitTokenId::Perf)
            .map_err(|_| FanRefusal::BitOrTableHeader)?
            .filter(|t| t.data_version == 2 && usize::from(t.data_size) >= BIT_P_FAN_POLICY_PTR + 4)
            .ok_or(FanRefusal::BitOrTableHeader)?;
        let perf_start = perf.data_ptr as usize;
        let perf_end = perf_start.saturating_add(usize::from(perf.data_size));
        let perf_bytes = rom
            .get(perf_start..perf_end)
            .ok_or(FanRefusal::BitOrTableHeader)?;

        let cooler_tbl = bit_perf_table(rom, perf_bytes, BIT_P_FAN_COOLER_PTR)?;
        let policy_tbl = bit_perf_table(rom, perf_bytes, BIT_P_FAN_POLICY_PTR)?;

        let cooler = Self::parse_cooler(rom, cooler_tbl, pwm_cfg0 & PWM_PERIOD_MASK, therm_ref)?;
        let policy = Self::parse_policy(policy_tbl)?;
        Ok(Self {
            cooler,
            policy,
            custom_override: None,
        })
    }

    fn parse_cooler(
        rom: &[u8],
        table: &[u8],
        pwm_period: u32,
        therm_ref: u32,
    ) -> Result<CoolerEntry, FanRefusal> {
        let &[VBIOS_COOLER_VERSION, hdr_size, entry_size, count, ..] = table else {
            return Err(FanRefusal::BitOrTableHeader);
        };
        if usize::from(hdr_size) != VBIOS_COOLER_HEADER_BYTES
            || usize::from(entry_size) != VBIOS_COOLER_ENTRY_BYTES
            || count == 0
            || count > 32
        {
            return Err(FanRefusal::BitOrTableHeader);
        }
        let body_end = VBIOS_COOLER_HEADER_BYTES + usize::from(count) * VBIOS_COOLER_ENTRY_BYTES;
        let body = table
            .get(VBIOS_COOLER_HEADER_BYTES..body_end)
            .ok_or(FanRefusal::BitOrTableHeader)?;
        let rows = body.as_chunks::<VBIOS_COOLER_ENTRY_BYTES>().0;
        let row = &rows[0];
        if row[0] != COOLER_TYPE_ACTIVE_PWM_TACH_CORR
            || rows[1..].iter().any(|r| r[0] != COOLER_TYPE_NONE)
        {
            return Err(FanRefusal::CoolerEntry);
        }

        // Gate unexercised or ambiguous cooler fields to the traced card's values so boards
        // with unmapped flags, non-unity scaling, or non-100% maxFanPwm refuse cleanly.
        let flags0 = row[1];
        let pwm_min_pct = row[2];
        let pwm_max_pct = row[3];
        let tach_func = row[4];
        let tach_rate = row[5];
        let scaling = le::idx::u16(row, 6);
        let offset = le::idx::u16(row, 8);
        let pwm_func = row[0x0a];
        let pwm_freq = le24(row, 0x0b);
        let rpm_min = le::idx::u16(row, 0x0e);
        let rpm_max = le::idx::u16(row, 0x10);
        let prop_gain = le::idx::u16(row, 0x12);
        let max_fan_hold_ms = le::idx::u16(row, 0x14);
        let flags1 = row[0x16];
        let max_fan_pwm_pct = row[0x17];
        let trailing = le::idx::u16(row, 0x18);

        if flags0 != 0
            || pwm_min_pct > pwm_max_pct
            || pwm_max_pct > 100
            || tach_func == u8::MAX
            || tach_rate == 0
            || scaling != COOLER_SCALING_UNITY_SFXP4_12
            || offset != 0
            || pwm_func != DCB_GPIO_FUNC_FAN
            || pwm_freq == 0
            || !is_sane_pwm_period(pwm_period)
            || rpm_min > rpm_max
            || rpm_max == 0
            || flags1 != 0
            || max_fan_pwm_pct != 100
            || trailing != 0
        {
            return Err(FanRefusal::CoolerEntry);
        }

        let gpio = dcb_gpio_entries(rom)?;
        let (tach_pin, _) = lookup_dcb_gpio(gpio, tach_func)?;
        let (_, pwm_inverted) = lookup_dcb_gpio(gpio, pwm_func)?;

        Ok(CoolerEntry {
            cooler_type: row[0],
            pwm_min_pct,
            pwm_max_pct,
            tach_rate,
            tach_pin,
            pwm_inverted,
            pwm_period,
            therm_ref,
            rpm_min,
            rpm_max,
            prop_gain,
            max_fan_hold_ms,
        })
    }

    fn parse_policy(table: &[u8]) -> Result<PolicyEntry, FanRefusal> {
        let &[VBIOS_POLICY_VERSION, hdr_size, entry_size, count, hdr_extra, ..] = table else {
            return Err(FanRefusal::BitOrTableHeader);
        };
        if usize::from(hdr_size) != VBIOS_POLICY_HEADER_BYTES
            || usize::from(entry_size) != VBIOS_POLICY_ENTRY_BYTES
            || count == 0
            || count > 32
            || hdr_extra != 0
        {
            return Err(FanRefusal::BitOrTableHeader);
        }
        let body_end = VBIOS_POLICY_HEADER_BYTES + usize::from(count) * VBIOS_POLICY_ENTRY_BYTES;
        let body = table
            .get(VBIOS_POLICY_HEADER_BYTES..body_end)
            .ok_or(FanRefusal::BitOrTableHeader)?;
        let rows = body.as_chunks::<VBIOS_POLICY_ENTRY_BYTES>().0;
        let row = &rows[0];
        if row[0] != POLICY_TYPE_IIR_TJ_FIXED_DUAL_SLOPE_PWM
            || rows[1..].iter().any(|r| r[0] != POLICY_TYPE_NONE)
        {
            return Err(FanRefusal::PolicyEntry);
        }

        let flags0 = row[1];
        let cooler_idx = row[2];
        let sampling_period_ms = le::idx::u16(row, 3);
        let iir_gain_min = le::idx::u16(row, 5);
        let iir_gain_max = le::idx::u16(row, 7);
        let iir_gain_short_term = le::idx::u16(row, 9);
        let iir_long_term_sampling_ratio = row[0x0b];
        let iir_filter_power = row[0x0c];
        let iir_filter_width_upper = le::idx::u16(row, 0x0d) as i16;
        let iir_filter_width_lower = le::idx::u16(row, 0x0f) as i16;
        let pwm_low_pct = row[0x11];
        let pwm_mid_pct = row[0x12];
        let pwm_high_pct = row[0x13];
        let curve_flags = row[0x14];
        let tj_low = le::idx::u16(row, 0x15) as i16;
        let rpm_low = le::idx::u16(row, 0x17);
        let tj_mid = le::idx::u16(row, 0x19) as i16;
        let rpm_mid = le::idx::u16(row, 0x1b);
        let tj_high = le::idx::u16(row, 0x1d) as i16;
        let rpm_high = le::idx::u16(row, 0x1f);
        let fan_stop_power_topology_idx = row[0x31];

        if flags0 != 1
            || cooler_idx != 0
            || sampling_period_ms == 0
            || pwm_low_pct > pwm_mid_pct
            || pwm_mid_pct > pwm_high_pct
            || pwm_high_pct > 100
            || curve_flags != 0
            || tj_low >= tj_mid
            || tj_mid >= tj_high
            || rpm_low > rpm_mid
            || rpm_mid > rpm_high
        {
            return Err(FanRefusal::PolicyEntry);
        }

        // Unexercised fan-stop fields (`+0x21..+0x30`, `+0x32..+0x34`) and power topology index:
        // refuse cleanly rather than guessing bit layouts for semi-passive boards.
        if row[0x21..0x31].iter().any(|&b| b != 0)
            || fan_stop_power_topology_idx != u8::MAX
            || row[0x32..0x35].iter().any(|&b| b != 0)
        {
            return Err(FanRefusal::FanStopUnsupported);
        }

        Ok(PolicyEntry {
            policy_type: row[0],
            cooler_idx,
            sampling_period_ms,
            iir_gain_min,
            iir_gain_max,
            iir_gain_short_term,
            iir_long_term_sampling_ratio,
            iir_filter_power,
            iir_filter_width_upper,
            iir_filter_width_lower,
            pwm_low_pct,
            pwm_mid_pct,
            pwm_high_pct,
            tj_low,
            rpm_low,
            tj_mid,
            rpm_mid,
            tj_high,
            rpm_high,
            fan_stop_power_topology_idx,
        })
    }

    /// Computes the unmodified VBIOS dual-slope curve parameters.
    pub fn vbios_curve(&self) -> EffectiveCurve {
        let c = &self.cooler;
        let p = &self.policy;
        let tj_low = sfxp11_5_to_24_8(p.tj_low);
        let tj_mid = sfxp11_5_to_24_8(p.tj_mid);
        let tj_high = sfxp11_5_to_24_8(p.tj_high);
        let dt0 = (tj_mid - tj_low) as u64;
        let dt1 = (tj_high - tj_mid) as u64;

        let pwm_low = pct_to_ufxp16_16(p.pwm_low_pct);
        let pwm_mid = pct_to_ufxp16_16(p.pwm_mid_pct);
        let pwm_high = pct_to_ufxp16_16(p.pwm_high_pct);

        // RM computes SFXP16.16 PWM slope then shifts << 8 to SFXP8.24 for PMU.
        let pwm_slope0 = ((((u64::from(pwm_mid - pwm_low) << 8) + dt0 / 2) / dt0) as u32) << 8;
        let pwm_slope1 = ((((u64::from(pwm_high - pwm_mid) << 8) + dt1 / 2) / dt1) as u32) << 8;
        let rpm_slope0 = (((u64::from(p.rpm_mid - p.rpm_low) << 16) + dt0 / 2) / dt0) as u32;
        let rpm_slope1 = (((u64::from(p.rpm_high - p.rpm_mid) << 16) + dt1 / 2) / dt1) as u32;

        EffectiveCurve {
            is_custom: false,
            responsive_iir: false,
            pwm_min_pct: c.pwm_min_pct,
            pwm_max_pct: c.pwm_max_pct,
            rpm_min: c.rpm_min,
            rpm_max: c.rpm_max,
            tj_mid_24_8: tj_mid,
            pwm_mid_16_16: pwm_mid,
            pwm_slope0_8_24: pwm_slope0,
            pwm_slope1_8_24: pwm_slope1,
            rpm_mid: u32::from(p.rpm_mid),
            rpm_slope0_24_8: rpm_slope0,
            rpm_slope1_24_8: rpm_slope1,
        }
    }

    /// Returns the active effective curve (merged custom curve if applied, else VBIOS curve).
    pub fn effective_curve(&self) -> EffectiveCurve {
        match self.custom_override {
            Some(eff) => eff,
            None => self.vbios_curve(),
        }
    }

    /// Applies a validated user fan curve by computing the tightest PMU dual-slope upper envelope
    /// that stays at or above `max(vbios(T), custom(T))` for both PWM and RPM at every
    /// temperature, clamped to the VBIOS cooler's `[pwm_min_pct, pwm_max_pct]` and
    /// `[rpm_min, rpm_max]`.
    ///
    /// The fit samples `0..=MAX_SAMPLE_C` and any hotter degree where the VBIOS PWM or
    /// RPM curve is still rising, so a slope that continues past the last knot cannot
    /// undercut the envelope. A VBIOS knot above `MAX_SAMPLE_C`, or a tail that is still
    /// rising where that stop cannot be shown, applies nothing: the VBIOS curve stays
    /// and `false` is returned.
    #[inline(never)]
    pub fn apply_custom_curve(&mut self, curve: &FanCurve) -> bool {
        let vbios = self.vbios_curve();
        let vbios_knots = [
            sfxp11_5_to_24_8(self.policy.tj_low),
            sfxp11_5_to_24_8(self.policy.tj_mid),
            sfxp11_5_to_24_8(self.policy.tj_high),
        ];
        // The knots are ordered (`parse_policy`), so the last one decides.
        if vbios_knots[2] > (MAX_SAMPLE_C << 8) {
            return false;
        }
        let Some(eff) = merge_custom_with_vbios(&vbios, &vbios_knots, curve) else {
            return false;
        };
        self.custom_override = Some(eff);
        true
    }

    /// Returns a copy of `self` with `curve` merged in (unchanged when
    /// [`Self::apply_custom_curve`] refuses).
    pub fn with_custom_curve(&self, curve: &FanCurve) -> Self {
        let mut out = *self;
        out.apply_custom_curve(curve);
        out
    }

    #[inline(never)]
    pub fn serialize_cooler(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != COOLER_GROUP_BYTES {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        le::idx::zero(out);
        write_boardobjgrp_e32_header(out, CLASS_COOLER, 1, 1);
        out[1] = 0xff;

        let c = &self.cooler;
        let eff = self.effective_curve();
        let obj = &mut out[COOLER_HEADER_BYTES..COOLER_HEADER_BYTES + COOLER_OBJECT_BYTES];
        obj[0x00] = c.cooler_type;
        obj[0x06] = 1;
        obj[0x07] = c.tach_rate;
        obj[0x08] = c.tach_pin;
        le::idx::put_u32(obj, 0x0c, u32::from(eff.rpm_min));
        le::idx::put_u32(obj, 0x10, u32::from(eff.rpm_max));
        le::idx::put_u32(obj, 0x14, pct_to_ufxp16_16(eff.pwm_min_pct));
        le::idx::put_u32(obj, 0x18, pct_to_ufxp16_16(eff.pwm_max_pct));
        le::idx::put_u32(obj, 0x1c, c.pwm_period);
        le::idx::put_u32(obj, 0x20, c.therm_ref);
        le::idx::put_u32(obj, 0x24, 0x0001_0000);
        let hold_ticks = ((u64::from(c.max_fan_hold_ms) * 1_000_000) >> 10) as u32;
        le::idx::put_u32(obj, 0x28, hold_ticks);
        le::idx::put_u32(obj, 0x30, PWM_SOURCE_SCI_FAN);
        obj[0x34] = u8::from(c.pwm_inverted);
        le::idx::put_u32(obj, 0x38, u32::from(c.prop_gain));
        Ok(())
    }

    #[inline(never)]
    pub fn serialize_policy(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != POLICY_GROUP_BYTES {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        le::idx::zero(out);
        write_boardobjgrp_e32_header(out, CLASS_POLICY, 1, 1);
        out[1] = 0xff;
        out[0x0c] = 1;

        let p = &self.policy;
        let eff = self.effective_curve();

        let obj = &mut out[POLICY_HEADER_BYTES..POLICY_HEADER_BYTES + POLICY_OBJECT_BYTES];
        obj[0x00] = p.policy_type;
        obj[0x05] = 0xff;
        obj[0x06] = p.cooler_idx;
        le::idx::put_u16(obj, 0x08, p.sampling_period_ms);
        let (iir_gain_min, iir_lt_ratio, width_lower, width_upper) = if eff.responsive_iir {
            let gain_min = p.iir_gain_min.max(CUSTOM_IIR_GAIN_MIN).min(p.iir_gain_max);
            let (eff_lo, eff_hi) = custom_iir_widths(
                sfxp11_5_to_24_8(p.iir_filter_width_lower),
                sfxp11_5_to_24_8(p.iir_filter_width_upper),
            );
            (
                gain_min,
                CUSTOM_IIR_LONG_TERM_SAMPLING_RATIO,
                eff_lo,
                eff_hi,
            )
        } else {
            (
                p.iir_gain_min,
                p.iir_long_term_sampling_ratio,
                sfxp11_5_to_24_8(p.iir_filter_width_lower),
                sfxp11_5_to_24_8(p.iir_filter_width_upper),
            )
        };
        le::idx::put_u32(obj, 0x10, u32::from(iir_gain_min));
        le::idx::put_u32(obj, 0x14, u32::from(p.iir_gain_max));
        le::idx::put_u32(obj, 0x18, u32::from(p.iir_gain_short_term));
        obj[0x1c] = iir_lt_ratio;
        obj[0x1d] = p.iir_filter_power;
        le::idx::put_u32(obj, 0x20, width_lower as u32);
        le::idx::put_u32(obj, 0x24, width_upper as u32);
        le::idx::put_u32(obj, 0x28, eff.tj_mid_24_8 as u32);
        le::idx::put_u32(obj, 0x2c, eff.pwm_mid_16_16);
        le::idx::put_u32(obj, 0x30, eff.rpm_mid);
        le::idx::put_u32(obj, 0x34, eff.pwm_slope0_8_24);
        le::idx::put_u32(obj, 0x38, eff.rpm_slope0_24_8);
        le::idx::put_u32(obj, 0x3c, eff.pwm_slope1_8_24);
        le::idx::put_u32(obj, 0x40, eff.rpm_slope1_24_8);
        obj[0x60] = p.fan_stop_power_topology_idx;
        Ok(())
    }
}

/// IIR filter deadband (lower, upper; SFXP24.8 °C) for a custom curve: the VBIOS widths
/// tightened to the custom limits, with the upper width kept one lower limit above the
/// lower one. The result is never wider than the VBIOS deadband: where that gap does not
/// fit under the VBIOS upper width, the VBIOS pair is kept as it is.
fn custom_iir_widths(v_lo: i32, v_hi: i32) -> (i32, i32) {
    let eff_lo = if v_lo > 0 {
        v_lo.min(CUSTOM_IIR_WIDTH_LOWER_24_8)
    } else {
        v_lo
    };
    if v_hi < eff_lo + CUSTOM_IIR_WIDTH_LOWER_24_8 {
        return (v_lo, v_hi);
    }
    (eff_lo, v_hi.min(CUSTOM_IIR_WIDTH_UPPER_24_8))
}

fn ufxp16_16_to_pct_round(v: u32) -> u8 {
    (((u64::from(v) * 100) + 0x8000) >> 16).min(100) as u8
}

fn ufxp16_16_to_pct_min_ge(v: u32) -> u8 {
    let mut pct = ((u64::from(v) * 100) >> 16).min(100) as u8;
    while pct < 100 && pct_to_ufxp16_16(pct) < v {
        pct += 1;
    }
    pct
}

fn rpm_for_pwm_16_16(vbios: &EffectiveCurve, pwm_16_16: u32) -> u32 {
    let min_p = pct_to_ufxp16_16(vbios.pwm_min_pct);
    let max_p = pct_to_ufxp16_16(vbios.pwm_max_pct);
    let min_r = u32::from(vbios.rpm_min);
    let max_r = u32::from(vbios.rpm_max);
    if max_p <= min_p || max_r <= min_r {
        return max_r;
    }
    let clamped = pwm_16_16.clamp(min_p, max_p);
    let num = u64::from(clamped - min_p) * u64::from(max_r - min_r);
    let den = u64::from(max_p - min_p);
    (u64::from(min_r) + num.div_ceil(den)).min(u64::from(max_r)) as u32
}

impl FanCurve {
    /// Returns the validated curve knots.
    pub fn points(&self) -> &[FanCurvePoint] {
        &self.points[..self.len]
    }

    /// Parses a comma-separated `temp_c:pwm_pct` fan curve string (strict validation).
    pub fn parse(spec: &str) -> Result<Self, FanCurveError> {
        Self::parse_bytes(spec.as_bytes())
    }

    /// Pure byte-slice parser for `temp_c:pwm_pct` curves (avoids pulling `from_utf8`/`memchr`
    /// into `#![no_std]` kernel objects).
    #[inline(never)]
    pub fn parse_bytes(spec: &[u8]) -> Result<Self, FanCurveError> {
        let trimmed = trim_ascii(spec);
        if trimmed.is_empty() {
            return Err(FanCurveError::Empty);
        }
        let mut points = [FanCurvePoint {
            temp_c: 0,
            pwm_pct: 0,
        }; MAX_CURVE_POINTS];
        let mut len = 0usize;
        let mut rest = trimmed;
        loop {
            let (seg, next) = match find_byte(rest, b',') {
                Some(pos) => (&rest[..pos], Some(&rest[pos + 1..])),
                None => (rest, None),
            };
            let seg = trim_ascii(seg);
            if seg.is_empty() {
                return Err(FanCurveError::MalformedPoint);
            }
            let colon = find_byte(seg, b':').ok_or(FanCurveError::MalformedPoint)?;
            let lhs = &seg[..colon];
            let rhs = &seg[colon + 1..];
            if find_byte(rhs, b':').is_some() {
                return Err(FanCurveError::MalformedPoint);
            }
            let temp_u32 = parse_dec_u32(lhs).ok_or(FanCurveError::MalformedPoint)?;
            let pct_u32 = parse_dec_u32(rhs).ok_or(FanCurveError::MalformedPoint)?;
            if temp_u32 > u32::from(MAX_CURVE_TEMP_C) {
                return Err(FanCurveError::TempOutOfRange);
            }
            if pct_u32 > 100 {
                return Err(FanCurveError::PctOutOfRange);
            }
            let pt = FanCurvePoint {
                temp_c: temp_u32 as u8,
                pwm_pct: pct_u32 as u8,
            };
            if len > 0 {
                let prev = points[len - 1];
                if pt.temp_c <= prev.temp_c {
                    return Err(FanCurveError::NonMonotonicTemp);
                }
                if pt.pwm_pct < prev.pwm_pct {
                    return Err(FanCurveError::DecreasingPct);
                }
            }
            if len >= MAX_CURVE_POINTS {
                return Err(FanCurveError::TooManyPoints);
            }
            points[len] = pt;
            len += 1;
            match next {
                Some(tail) => rest = tail,
                None => break,
            }
        }
        if len < MIN_CURVE_POINTS {
            return Err(FanCurveError::TooFewPoints);
        }
        Ok(Self { points, len })
    }

    /// Evaluates the piecewise-linear user curve at `temp_24_8` (SFXP24.8 °C), clamped to
    /// `[pwm_min_pct, pwm_max_pct]`, returning UFXP16.16 PWM fraction.
    ///
    /// The segment is interpolated between the knots as written and the result is clamped.
    /// Clamping the knots first would flatten a segment whose end lies outside the bounds
    /// and return less than the requested duty inside them.
    pub fn eval_pwm_16_16(&self, temp_24_8: i32, pwm_min_pct: u8, pwm_max_pct: u8) -> u32 {
        let pts = self.points();
        let clamp_16_16 =
            |v: u32| v.clamp(pct_to_ufxp16_16(pwm_min_pct), pct_to_ufxp16_16(pwm_max_pct));
        let clamp_pct = |p: u8| clamp_16_16(pct_to_ufxp16_16(p));
        let first_t = i32::from(pts[0].temp_c) << 8;
        if temp_24_8 <= first_t {
            return clamp_pct(pts[0].pwm_pct);
        }
        let last = pts[pts.len() - 1];
        let last_t = i32::from(last.temp_c) << 8;
        if temp_24_8 >= last_t {
            return clamp_pct(last.pwm_pct);
        }
        let mut i = 0usize;
        while i + 1 < pts.len() {
            let t0 = i32::from(pts[i].temp_c) << 8;
            let t1 = i32::from(pts[i + 1].temp_c) << 8;
            if temp_24_8 <= t1 {
                let p0 = pct_to_ufxp16_16(pts[i].pwm_pct);
                let p1 = pct_to_ufxp16_16(pts[i + 1].pwm_pct);
                let dt = (t1 - t0) as u64;
                let dx = (temp_24_8 - t0) as u64;
                let num = dx * u64::from(p1 - p0);
                // Ceil keeps the target at or above the exact linear segment.
                return clamp_16_16(p0 + num.div_ceil(dt) as u32);
            }
            i += 1;
        }
        clamp_pct(last.pwm_pct)
    }
}

impl FanCurveInfo {
    pub const fn zeroed() -> Self {
        Self {
            is_custom: 0,
            pwm_min_pct: 0,
            pwm_max_pct: 0,
            pwm_mid_pct: 0,
            rpm_min: 0,
            rpm_max: 0,
            rpm_mid: 0,
            sample_count: 0,
            _pad: 0,
            tj_mid_c10: 0,
            pwm_slope0_c100: 0,
            pwm_slope1_c100: 0,
            sample_temps: [0; FAN_CURVE_SUMMARY_SAMPLES],
            sample_pwms: [0; FAN_CURVE_SUMMARY_SAMPLES],
        }
    }
}

impl EffectiveCurve {
    /// Evaluates the PMU dual-slope PWM curve at `temp_24_8` (SFXP24.8 °C), returning UFXP16.16.
    pub fn eval_pwm_16_16(&self, temp_24_8: i32) -> u32 {
        let min_v = pct_to_ufxp16_16(self.pwm_min_pct);
        let max_v = pct_to_ufxp16_16(self.pwm_max_pct);
        let raw = if temp_24_8 <= self.tj_mid_24_8 {
            let dt = (self.tj_mid_24_8 - temp_24_8) as u64;
            let delta = (dt * u64::from(self.pwm_slope0_8_24)) >> 16;
            u64::from(self.pwm_mid_16_16).saturating_sub(delta)
        } else {
            let dt = (temp_24_8 - self.tj_mid_24_8) as u64;
            let delta = (dt * u64::from(self.pwm_slope1_8_24)) >> 16;
            u64::from(self.pwm_mid_16_16).saturating_add(delta)
        };
        raw.clamp(u64::from(min_v), u64::from(max_v)) as u32
    }

    /// Evaluates the PMU dual-slope PWM curve at integer `temp_c`, returning rounded `0..=100` %.
    pub fn eval_pwm_pct(&self, temp_c: u8) -> u8 {
        ufxp16_16_to_pct_round(self.eval_pwm_16_16(i32::from(temp_c) << 8))
    }

    /// Evaluates the PMU dual-slope RPM curve at `temp_24_8` (SFXP24.8 °C), returning RPM.
    pub fn eval_rpm(&self, temp_24_8: i32) -> u32 {
        let min_r = u64::from(self.rpm_min);
        let max_r = u64::from(self.rpm_max);
        let raw = if temp_24_8 <= self.tj_mid_24_8 {
            let dt = (self.tj_mid_24_8 - temp_24_8) as u64;
            let delta = (dt * u64::from(self.rpm_slope0_24_8)) >> 16;
            u64::from(self.rpm_mid).saturating_sub(delta)
        } else {
            let dt = (temp_24_8 - self.tj_mid_24_8) as u64;
            let delta = (dt * u64::from(self.rpm_slope1_24_8)) >> 16;
            u64::from(self.rpm_mid).saturating_add(delta)
        };
        raw.clamp(min_r, max_r) as u32
    }

    /// Populates `out` with an ABI-stable summary of this effective curve for dmesg/hwmon.
    #[inline(never)]
    pub fn fill_summary_info(&self, user_curve: Option<&FanCurve>, out: &mut FanCurveInfo) {
        out.is_custom = u8::from(self.is_custom);
        out.pwm_min_pct = self.pwm_min_pct;
        out.pwm_max_pct = self.pwm_max_pct;
        out.pwm_mid_pct = ufxp16_16_to_pct_round(self.pwm_mid_16_16);
        out.rpm_min = self.rpm_min;
        out.rpm_max = self.rpm_max;
        out.rpm_mid = self.rpm_mid.min(u32::from(u16::MAX)) as u16;
        let tj_c10 = ((i64::from(self.tj_mid_24_8) * 10 + 128) >> 8)
            .clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
        out.tj_mid_c10 = tj_c10;
        // pwm_slope is SFXP8.24 (fraction/C << 24); * 10000 >> 24 yields hundredths of %/C.
        let s0_c100 = ((u64::from(self.pwm_slope0_8_24) * 10_000 + (1u64 << 23)) >> 24) as u32;
        let s1_c100 = ((u64::from(self.pwm_slope1_8_24) * 10_000 + (1u64 << 23)) >> 24) as u32;
        out.pwm_slope0_c100 = s0_c100;
        out.pwm_slope1_c100 = s1_c100;

        let mut temps = [0u8; FAN_CURVE_SUMMARY_SAMPLES];
        let mut count = 0usize;
        let insert = |t: u8, temps: &mut [u8; FAN_CURVE_SUMMARY_SAMPLES], count: &mut usize| {
            let mut i = 0usize;
            while i < *count {
                if temps[i] == t {
                    return;
                }
                i += 1;
            }
            if *count < FAN_CURVE_SUMMARY_SAMPLES {
                temps[*count] = t;
                *count += 1;
            }
        };
        if let Some(curve) = user_curve {
            for pt in curve.points() {
                insert(pt.temp_c, &mut temps, &mut count);
            }
        }
        let pivot_c = ((self.tj_mid_24_8 + 128) >> 8).clamp(0, 120) as u8;
        insert(pivot_c, &mut temps, &mut count);
        let anchors: [u8; 10] = [40, 50, 60, 65, 70, 75, 80, 82, 85, 90];
        for &a in &anchors {
            insert(a, &mut temps, &mut count);
        }
        // Insertion sort on <= 10 elements (zero std/slice sort overhead).
        let mut i = 1usize;
        while i < count {
            let key = temps[i];
            let mut j = i;
            while j > 0 && temps[j - 1] > key {
                temps[j] = temps[j - 1];
                j -= 1;
            }
            temps[j] = key;
            i += 1;
        }
        let mut k = 0usize;
        while k < FAN_CURVE_SUMMARY_SAMPLES {
            let t = if k < count { temps[k] } else { 0 };
            let p = if k < count { self.eval_pwm_pct(t) } else { 0 };
            out.sample_temps[k] = t;
            out.sample_pwms[k] = p;
            k += 1;
        }
        out.sample_count = count as u8;
        out._pad = 0;
    }
}

/// Highest temperature (°C) the custom-curve fit always samples. A VBIOS slope that
/// is still rising there is sampled through [`stock_sample_limit_c`].
const MAX_SAMPLE_C: i32 = 120;

/// First integer °C at or above [`MAX_SAMPLE_C`] where VBIOS PWM and RPM both do not
/// rise over the next degree. `None` when they are still rising at the last integer
/// degree the policy temperature field can encode.
fn stock_sample_limit_c(vbios: &EffectiveCurve) -> Option<i32> {
    let max_c = sfxp11_5_to_24_8(i16::MAX) >> 8;
    let mut c = MAX_SAMPLE_C;
    loop {
        if c >= max_c {
            return None;
        }
        let t = c << 8;
        let next = (c + 1) << 8;
        if vbios.eval_pwm_16_16(next) <= vbios.eval_pwm_16_16(t)
            && vbios.eval_rpm(next) <= vbios.eval_rpm(t)
        {
            return Some(c);
        }
        c += 1;
    }
}

#[inline(never)]
fn merge_custom_with_vbios(
    vbios: &EffectiveCurve,
    vbios_knots: &[i32; 3],
    curve: &FanCurve,
) -> Option<EffectiveCurve> {
    const MAX_PWM_SLOPE_16_16: u64 = 0x0001_0000;

    let user_pwm =
        |t_24_8: i32| -> u32 { curve.eval_pwm_16_16(t_24_8, vbios.pwm_min_pct, vbios.pwm_max_pct) };
    let target_pwm = |t_24_8: i32| -> u32 { vbios.eval_pwm_16_16(t_24_8).max(user_pwm(t_24_8)) };
    // The cooler's linear PWM to RPM map applies only where the user asks for more duty than
    // the VBIOS curve. Where the VBIOS duty wins, its own RPM target stands: on a board whose
    // RPM curve lies below that map (ASUS 1043:85f1), mapping the stock duty would count as a
    // custom excess everywhere and no curve could keep the VBIOS policy.
    let target_rpm = |t_24_8: i32| -> u32 {
        let vr = vbios.eval_rpm(t_24_8);
        let u = user_pwm(t_24_8);
        if u > vbios.eval_pwm_16_16(t_24_8) {
            vr.max(rpm_for_pwm_16_16(vbios, u))
                .clamp(u32::from(vbios.rpm_min), u32::from(vbios.rpm_max))
        } else {
            vr
        }
    };

    // Fast path: if the custom curve never exceeds VBIOS PWM or RPM on the half-degree
    // samples the fit uses (`h << 7`), or at a VBIOS knot, preserve the exact VBIOS curve.
    // Integer degrees alone miss a segment that ties at the knots and rises between them.
    let mut exceeds_vbios = false;
    let mut h = 0i32;
    while h <= MAX_SAMPLE_C * 2 {
        let t = h << 7;
        if target_pwm(t) > vbios.eval_pwm_16_16(t) || target_rpm(t) > vbios.eval_rpm(t) {
            exceeds_vbios = true;
            break;
        }
        h += 1;
    }
    if !exceeds_vbios {
        for &kt in vbios_knots {
            if target_pwm(kt) > vbios.eval_pwm_16_16(kt) || target_rpm(kt) > vbios.eval_rpm(kt) {
                exceeds_vbios = true;
                break;
            }
        }
    }
    if !exceeds_vbios {
        let mut unchanged = *vbios;
        unchanged.is_custom = true;
        return Some(unchanged);
    }
    // Stock may still be climbing past MAX_SAMPLE_C. Without a degree where both
    // curves have stopped rising, a fitted envelope cannot be shown to dominate.
    let sample_limit_c = stock_sample_limit_c(vbios)?;

    let floor_pwm_16 = target_pwm(0);
    let eff_pwm_min_pct = vbios
        .pwm_min_pct
        .max(ufxp16_16_to_pct_min_ge(floor_pwm_16))
        .min(vbios.pwm_max_pct);
    let eff_pwm_min_16 = pct_to_ufxp16_16(eff_pwm_min_pct);
    let eff_pwm_max_16 = pct_to_ufxp16_16(vbios.pwm_max_pct);

    let floor_rpm = target_rpm(0);
    let eff_rpm_min = vbios
        .rpm_min
        .max(floor_rpm.min(u32::from(u16::MAX)) as u16)
        .min(vbios.rpm_max);

    let mut best_max_exc = u64::MAX;
    let mut best_sum_exc = u64::MAX;
    let mut best_tj_mid = vbios.tj_mid_24_8;
    let mut best_pwm_mid = eff_pwm_max_16;
    let mut best_s0 = 0u32;
    let mut best_s1 = 0u32;

    // Evaluate integer pivot temperatures 1..=119 plus the exact VBIOS tj_mid (in case fractional).
    let mut idx = 0i32;
    while idx <= 119 {
        let tm_24_8 = if idx == 0 {
            vbios.tj_mid_24_8
        } else {
            idx << 8
        };
        idx += 1;
        if tm_24_8 <= 0 || tm_24_8 >= (MAX_SAMPLE_C << 8) {
            continue;
        }
        let m_tm = target_pwm(tm_24_8).clamp(eff_pwm_min_16, eff_pwm_max_16);
        let base_pct = ufxp16_16_to_pct_min_ge(m_tm);
        // Try exact m_tm (offset 0) plus +0..+4% lifts above base_pct for tighter global envelopes.
        let mut lift = 0u8;
        while lift <= 5 {
            let pm = if lift == 0 {
                m_tm
            } else {
                let pct = base_pct.saturating_add(lift - 1).min(vbios.pwm_max_pct);
                pct_to_ufxp16_16(pct).max(m_tm).min(eff_pwm_max_16)
            };
            lift += 1;

            // Compute maximum safe slope0 (floor) so pm - (tm - t) * s0 >= target_pwm(t) for t < tm.
            let mut s0_cap = MAX_PWM_SLOPE_16_16;
            let mut has_lower = false;
            let mut feasible = true;

            let mut check_lower = |t_24_8: i32, next_above_floor: bool| -> bool {
                if t_24_8 >= tm_24_8 {
                    return true;
                }
                let mt = target_pwm(t_24_8);
                if mt > eff_pwm_min_16 || next_above_floor {
                    if pm < mt {
                        return false;
                    }
                    has_lower = true;
                    let dt = (tm_24_8 - t_24_8) as u64;
                    let bound = (u64::from(pm - mt) << 8) / dt;
                    if bound < s0_cap {
                        s0_cap = bound;
                    }
                }
                true
            };

            let mut h = 0i32;
            while h < MAX_SAMPLE_C * 2 {
                let t = h << 7;
                if t >= tm_24_8 {
                    break;
                }
                let next_t = ((h + 1) << 7).min(tm_24_8);
                if !check_lower(t, target_pwm(next_t) > eff_pwm_min_16) {
                    feasible = false;
                    break;
                }
                h += 1;
            }
            if feasible {
                for &kt in vbios_knots {
                    if kt >= 0 && kt < tm_24_8 && !check_lower(kt, target_pwm(kt) > eff_pwm_min_16)
                    {
                        feasible = false;
                        break;
                    }
                }
            }
            if !feasible {
                continue;
            }
            let s0_16_16 = if has_lower {
                s0_cap.min(MAX_PWM_SLOPE_16_16)
            } else {
                0
            };

            // Compute minimum safe slope1 (ceil) so pm + (t - tm) * s1 >= target_pwm(t) for t > tm.
            let mut s1_need = 0u64;
            let mut check_upper = |t_24_8: i32| {
                if t_24_8 <= tm_24_8 {
                    return;
                }
                let mt = target_pwm(t_24_8);
                if mt > pm {
                    let dt = (t_24_8 - tm_24_8) as u64;
                    let need = (u64::from(mt - pm) << 8).div_ceil(dt);
                    if need > s1_need {
                        s1_need = need;
                    }
                }
            };
            let mut u_h = (tm_24_8 >> 7) + 1;
            while u_h <= sample_limit_c * 2 {
                check_upper(u_h << 7);
                u_h += 1;
            }
            for &kt in vbios_knots {
                if kt > tm_24_8 && kt <= (sample_limit_c << 8) {
                    check_upper(kt);
                }
            }
            if s1_need > MAX_PWM_SLOPE_16_16 {
                continue;
            }

            let cand_s0 = (s0_16_16 as u32) << 8;
            let cand_s1 = (s1_need as u32) << 8;
            let cand_curve = EffectiveCurve {
                is_custom: true,
                responsive_iir: true,
                pwm_min_pct: eff_pwm_min_pct,
                pwm_max_pct: vbios.pwm_max_pct,
                rpm_min: eff_rpm_min,
                rpm_max: vbios.rpm_max,
                tj_mid_24_8: tm_24_8,
                pwm_mid_16_16: pm,
                pwm_slope0_8_24: cand_s0,
                pwm_slope1_8_24: cand_s1,
                rpm_mid: u32::from(eff_rpm_min),
                rpm_slope0_24_8: 0,
                rpm_slope1_24_8: 0,
            };

            // Verify dominance through the stock tail. Score excess on 30..=100 C only.
            let mut max_exc = 0u64;
            let mut sum_exc = 0u64;
            let mut ok = true;
            let mut sc = 0i32;
            while sc <= sample_limit_c {
                let t = sc << 8;
                let got = cand_curve.eval_pwm_16_16(t);
                let want = target_pwm(t);
                if got < want {
                    ok = false;
                    break;
                }
                let exc = u64::from(got - want);
                if (30..=100).contains(&sc) {
                    if exc > max_exc {
                        max_exc = exc;
                    }
                    sum_exc += exc;
                }
                sc += 1;
            }
            if ok {
                for &kt in vbios_knots {
                    if (0..=(sample_limit_c << 8)).contains(&kt)
                        && cand_curve.eval_pwm_16_16(kt) < target_pwm(kt)
                    {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && (max_exc < best_max_exc || (max_exc == best_max_exc && sum_exc < best_sum_exc))
            {
                best_max_exc = max_exc;
                best_sum_exc = sum_exc;
                best_tj_mid = tm_24_8;
                best_pwm_mid = pm;
                best_s0 = cand_s0;
                best_s1 = cand_s1;
            }
        }
    }
    if best_max_exc == u64::MAX && sample_limit_c > MAX_SAMPLE_C {
        return None;
    }

    // Fit the tightest upper-bounding RPM dual-slope envelope at the chosen shared pivot.
    let eff_rpm_min_u32 = u32::from(eff_rpm_min);
    let eff_rpm_max_u32 = u32::from(vbios.rpm_max);
    let max_rpm_slope = u64::from(eff_rpm_max_u32) << 8;
    let base_rpm_mid = target_rpm(best_tj_mid).clamp(eff_rpm_min_u32, eff_rpm_max_u32);
    let rpm_step = ((eff_rpm_max_u32 - eff_rpm_min_u32) / 50).max(1);

    let mut best_rpm_exc = u64::MAX;
    let mut best_rpm_sum = u64::MAX;
    let mut best_rpm_mid = eff_rpm_max_u32;
    let mut best_rs0 = 0u32;
    let mut best_rs1 = 0u32;

    let mut rlift = 0u32;
    while rlift <= 4 {
        let rm = base_rpm_mid
            .saturating_add(rlift.saturating_mul(rpm_step))
            .min(eff_rpm_max_u32);
        rlift += 1;

        let mut rs0_cap = max_rpm_slope;
        let mut has_rlower = false;
        let mut rfeasible = true;

        let mut check_rlower = |t_24_8: i32, next_above_floor: bool| -> bool {
            if t_24_8 >= best_tj_mid {
                return true;
            }
            let mr = target_rpm(t_24_8);
            if mr > eff_rpm_min_u32 || next_above_floor {
                if rm < mr {
                    return false;
                }
                has_rlower = true;
                let dt = (best_tj_mid - t_24_8) as u64;
                let bound = (u64::from(rm - mr) << 16) / dt;
                if bound < rs0_cap {
                    rs0_cap = bound;
                }
            }
            true
        };

        let mut h = 0i32;
        while h < MAX_SAMPLE_C * 2 {
            let t = h << 7;
            if t >= best_tj_mid {
                break;
            }
            let next_t = ((h + 1) << 7).min(best_tj_mid);
            if !check_rlower(t, target_rpm(next_t) > eff_rpm_min_u32) {
                rfeasible = false;
                break;
            }
            h += 1;
        }
        if rfeasible {
            for &kt in vbios_knots {
                if kt >= 0
                    && kt < best_tj_mid
                    && !check_rlower(kt, target_rpm(kt) > eff_rpm_min_u32)
                {
                    rfeasible = false;
                    break;
                }
            }
        }
        if !rfeasible {
            continue;
        }
        let rs0 = if has_rlower {
            rs0_cap.min(max_rpm_slope) as u32
        } else {
            0
        };

        let mut rs1_need = 0u64;
        let mut check_rupper = |t_24_8: i32| {
            if t_24_8 <= best_tj_mid {
                return;
            }
            let mr = target_rpm(t_24_8);
            if mr > rm {
                let dt = (t_24_8 - best_tj_mid) as u64;
                let need = (u64::from(mr - rm) << 16).div_ceil(dt);
                if need > rs1_need {
                    rs1_need = need;
                }
            }
        };
        let mut u_h = (best_tj_mid >> 7) + 1;
        while u_h <= sample_limit_c * 2 {
            check_rupper(u_h << 7);
            u_h += 1;
        }
        for &kt in vbios_knots {
            if kt > best_tj_mid && kt <= (sample_limit_c << 8) {
                check_rupper(kt);
            }
        }
        if rs1_need > max_rpm_slope {
            continue;
        }
        let rs1 = rs1_need as u32;

        let cand = EffectiveCurve {
            is_custom: true,
            responsive_iir: true,
            pwm_min_pct: eff_pwm_min_pct,
            pwm_max_pct: vbios.pwm_max_pct,
            rpm_min: eff_rpm_min,
            rpm_max: vbios.rpm_max,
            tj_mid_24_8: best_tj_mid,
            pwm_mid_16_16: best_pwm_mid,
            pwm_slope0_8_24: best_s0,
            pwm_slope1_8_24: best_s1,
            rpm_mid: rm,
            rpm_slope0_24_8: rs0,
            rpm_slope1_24_8: rs1,
        };
        let mut max_e = 0u64;
        let mut sum_e = 0u64;
        let mut ok = true;
        let mut sc = 0i32;
        while sc <= sample_limit_c {
            let t = sc << 8;
            let got = cand.eval_rpm(t);
            let want = target_rpm(t);
            if got < want {
                ok = false;
                break;
            }
            if (30..=100).contains(&sc) {
                let e = u64::from(got - want);
                if e > max_e {
                    max_e = e;
                }
                sum_e += e;
            }
            sc += 1;
        }
        if ok {
            for &kt in vbios_knots {
                if (0..=(sample_limit_c << 8)).contains(&kt) && cand.eval_rpm(kt) < target_rpm(kt) {
                    ok = false;
                    break;
                }
            }
        }
        if ok && (max_e < best_rpm_exc || (max_e == best_rpm_exc && sum_e < best_rpm_sum)) {
            best_rpm_exc = max_e;
            best_rpm_sum = sum_e;
            best_rpm_mid = rm;
            best_rs0 = rs0;
            best_rs1 = rs1;
        }
    }

    if best_rpm_exc == u64::MAX && sample_limit_c > MAX_SAMPLE_C {
        return None;
    }
    Some(EffectiveCurve {
        is_custom: true,
        responsive_iir: true,
        pwm_min_pct: eff_pwm_min_pct,
        pwm_max_pct: vbios.pwm_max_pct,
        rpm_min: eff_rpm_min,
        rpm_max: vbios.rpm_max,
        tj_mid_24_8: best_tj_mid,
        pwm_mid_16_16: best_pwm_mid,
        pwm_slope0_8_24: best_s0,
        pwm_slope1_8_24: best_s1,
        rpm_mid: best_rpm_mid,
        rpm_slope0_24_8: best_rs0,
        rpm_slope1_24_8: best_rs1,
    })
}

fn trim_ascii(mut s: &[u8]) -> &[u8] {
    while let Some(&first) = s.first() {
        if first.is_ascii_whitespace() {
            s = &s[1..];
        } else {
            break;
        }
    }
    while let Some(&last) = s.last() {
        if last.is_ascii_whitespace() {
            s = &s[..s.len() - 1];
        } else {
            break;
        }
    }
    s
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

fn parse_dec_u32(s: &[u8]) -> Option<u32> {
    if s.is_empty() || s.len() > 9 {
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

fn parse_hex_u16(s: &[u8]) -> Option<u16> {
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

fn eq_ignore_ascii_case(a: &[u8], lower_lit: &[u8]) -> bool {
    if a.len() != lower_lit.len() {
        return false;
    }
    let mut i = 0usize;
    while i < a.len() {
        if a[i].to_ascii_lowercase() != lower_lit[i] {
            return false;
        }
        i += 1;
    }
    true
}

fn is_vbios_keyword(trimmed: &[u8]) -> bool {
    trimmed.is_empty()
        || eq_ignore_ascii_case(trimmed, b"off")
        || eq_ignore_ascii_case(trimmed, b"vbios")
}

fn parse_bdf_prefix(bdf: &[u8]) -> Option<(Option<u16>, u8, u8, u8)> {
    let dot_pos = rfind_byte(bdf, b'.')?;
    let func = parse_hex_u16(&bdf[dot_pos + 1..]).and_then(|v| u8::try_from(v).ok())?;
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
            let dom = parse_hex_u16(&dev_part[..c1])?;
            (Some(dom), &after_c1[..c2], d_tail)
        }
        None => (None, &dev_part[..c1], after_c1),
    };
    let bus = parse_hex_u16(b_bytes).and_then(|v| u8::try_from(v).ok())?;
    let dev = parse_hex_u16(d_bytes).and_then(|v| u8::try_from(v).ok())?;
    if dev > 31 {
        return None;
    }
    Some((dom_opt, bus, dev, func))
}

/// Resolves `gp10x_fan_curve` and semicolon-separated per-BDF `gp10x_fan_curve_map`
/// (e.g. `b"0000:01:00.0=50:30,65:50,75:70,82:100;02:00.0=off"`) for `(domain, bus, dev, func)`.
///
/// Returns `(resolution, malformed_map_entry)` where `malformed_map_entry` points to the first
/// non-empty map entry whose `BDF=...` prefix could not be parsed (if any).
#[inline(never)]
pub fn resolve_fan_curve_for_bdf<'a>(
    global_spec: &'a [u8],
    map_spec: &'a [u8],
    domain: u16,
    bus: u8,
    dev: u8,
    func: u8,
) -> (FanCurveResolution<'a>, Option<&'a [u8]>) {
    let mut matched_rhs: Option<&'a [u8]> = None;
    let mut first_bad_entry: Option<&'a [u8]> = None;

    let mut rest = map_spec;
    while !rest.is_empty() {
        let (entry_raw, next) = match find_byte(rest, b';') {
            Some(pos) => (&rest[..pos], &rest[pos + 1..]),
            None => (rest, &[][..]),
        };
        rest = next;
        let entry = trim_ascii(entry_raw);
        if entry.is_empty() {
            continue;
        }
        let Some(eq_pos) = find_byte(entry, b'=') else {
            if first_bad_entry.is_none() {
                first_bad_entry = Some(entry);
            }
            continue;
        };
        let bdf = trim_ascii(&entry[..eq_pos]);
        let rhs = trim_ascii(&entry[eq_pos + 1..]);
        let Some((dom_opt, b, d, f)) = parse_bdf_prefix(bdf) else {
            if first_bad_entry.is_none() {
                first_bad_entry = Some(entry);
            }
            continue;
        };
        if dom_opt.is_none_or(|dom| dom == domain) && b == bus && d == dev && f == func {
            matched_rhs = Some(rhs);
        }
    }

    if let Some(rhs) = matched_rhs {
        if is_vbios_keyword(rhs) {
            return (FanCurveResolution::Vbios, first_bad_entry);
        }
        return match FanCurve::parse_bytes(rhs) {
            Ok(curve) => (FanCurveResolution::Custom(curve), first_bad_entry),
            Err(err) => (
                FanCurveResolution::Invalid {
                    err,
                    from_map: true,
                    raw: rhs,
                },
                first_bad_entry,
            ),
        };
    }

    let global = trim_ascii(global_spec);
    if is_vbios_keyword(global) {
        return (FanCurveResolution::Vbios, first_bad_entry);
    }
    match FanCurve::parse_bytes(global) {
        Ok(curve) => (FanCurveResolution::Custom(curve), first_bad_entry),
        Err(err) => (
            FanCurveResolution::Invalid {
                err,
                from_map: false,
                raw: global,
            },
            first_bad_entry,
        ),
    }
}

pub fn build_load_rpc(load: bool) -> [u8; LOAD_RPC_BYTES] {
    let mut rpc = [0u8; LOAD_RPC_BYTES];
    rpc[1] = UNIT_FAN;
    rpc[2] = FUNC_LOAD;
    rpc[0x10] = u8::from(load);
    rpc
}

/// Whether a submitted fan policy is still on the PMU, and whether stop has to
/// reset the Falcon to drop it.
///
/// `fan_loaded` stays set when the LOAD doorbell completed and `execute_on`
/// then failed. That failure can retire the reply and then fail the IRQ clear,
/// which sets neither the transport failure flag nor an unretired reply, so a
/// rollback that only looks at those flags would leave the policy running.
/// The hwmon summary is published only for an acknowledged `Ok` reply.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FanLoadAccounting {
    pub fan_loaded: bool,
    pub reset_on_stop: bool,
}

impl FanLoadAccounting {
    /// Record one LOAD `execute_on`.
    ///
    /// `submitted` is `Transport::last_execute_published` (the doorbell store
    /// completed). `Ok(true)` publishes the hwmon summary. `Ok(false)` is a
    /// rejected load with the transport still usable. `Err` aborts the caller;
    /// `fan_loaded` may already be set.
    pub fn after_load(
        &mut self,
        executed: Result<NvStatus, NvStatus>,
        submitted: bool,
        transport_failed: bool,
    ) -> Result<bool, NvStatus> {
        match executed {
            Err(status) => {
                if submitted {
                    self.fan_loaded = true;
                }
                Err(status)
            }
            Ok(status) if status == NvStatus::OK => {
                self.fan_loaded = true;
                Ok(true)
            }
            Ok(status) if transport_failed => Err(status),
            Ok(_) => {
                self.fan_loaded = false;
                Ok(false)
            }
        }
    }

    /// Record `release_fan`'s unload. An acknowledged unload clears
    /// `fan_loaded`. Any error keeps the policy and sets `reset_on_stop`.
    pub fn after_release(&mut self, unload: Result<(), NvStatus>) -> Result<(), NvStatus> {
        if !self.fan_loaded {
            return Ok(());
        }
        match unload {
            Ok(()) => {
                self.fan_loaded = false;
                Ok(())
            }
            Err(status) => {
                self.reset_on_stop = true;
                Err(status)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    /// Non-zero prefix of class 0x16 (cooler) payload from mmiotrace L779229-L779256.
    const TRACED_COOLER_PREFIX: [u8; 0x4a] = [
        0x01, 0xff, 0x16, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x74, 0x0e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0xe8,
        0x03, 0x00, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x7c, 0x81, 0x4a, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x85, 0x0b,
    ];

    /// Non-zero prefix of class 0x17 (fan policy) payload from mmiotrace L780056-L780091.
    const TRACED_POLICY_PREFIX: [u8; 0x71] = [
        0x01, 0xff, 0x17, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
        0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 0xbe, 0xff, 0x00, 0x00, 0x23, 0x2b, 0x00, 0x00, 0x0a,
        0x01, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x54, 0x00, 0x00,
        0xae, 0x47, 0x00, 0x00, 0x80, 0x0c, 0x00, 0x00, 0x00, 0x1c, 0x02, 0x00, 0x1e, 0x5e, 0x00,
        0x00, 0x00, 0x9d, 0x16, 0x00, 0x55, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff,
    ];

    /// Exact Fan Cooler Table v1.0 bytes from `86.02.39.00.90` at `0x202d2`.
    const OUR_VBIOS_COOLER_TABLE: [u8; 30] = [
        0x10, 0x04, 0x1a, 0x01, 0x02, 0x00, 0x00, 0x64, 0x3d, 0x02, 0x00, 0x10, 0x00, 0x00, 0x09,
        0x78, 0x69, 0x00, 0x00, 0x00, 0x74, 0x0e, 0x85, 0x0b, 0x88, 0x13, 0x00, 0x64, 0x00, 0x00,
    ];

    /// Exact Fan Policy Table v1.0 bytes from `86.02.39.00.90` at `0x202f0`.
    const OUR_VBIOS_POLICY_TABLE: [u8; 58] = [
        0x10, 0x05, 0x35, 0x01, 0x00, 0x01, 0x01, 0x00, 0xc8, 0x00, 0x42, 0x00, 0xbe, 0xff, 0x23,
        0x2b, 0x0a, 0x01, 0x00, 0x02, 0x80, 0x00, 0x00, 0x1c, 0x51, 0x00, 0x40, 0x06, 0x00, 0x00,
        0x80, 0x0a, 0x80, 0x0c, 0x40, 0x0b, 0x74, 0x0e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00,
    ];

    /// Exact DCB GPIO v4.1 entries for tach (`0x3d` @ `0x4c99`) and fan PWM (`0x09` @ `0x4ca8`).
    const OUR_GPIO_ENTRIES: [[u8; 5]; 2] = [
        [0x0d, 0x3d, 0x00, 0x18, 0xef],
        [0x10, 0x09, 0x00, 0x80, 0xbf],
    ];

    fn build_synthetic_rom(
        cooler_table: &[u8],
        policy_table: &[u8],
        gpio_entries: &[[u8; 5]],
    ) -> std::vec::Vec<u8> {
        let mut rom = std::vec![0u8; 0x800];
        // DCB header at 0x80, GPIO table at 0xc0.
        rom[0x36..0x38].copy_from_slice(&0x0080u16.to_le_bytes());
        rom[0x80] = 0x41;
        rom[0x81] = 0x23;
        rom[0x86..0x8a].copy_from_slice(&[0xcb, 0xbd, 0xdc, 0x4e]);
        rom[0x8a..0x8c].copy_from_slice(&0x00c0u16.to_le_bytes());

        rom[0xc0] = 0x41;
        rom[0xc1] = 0x06;
        rom[0xc2] = gpio_entries.len() as u8;
        rom[0xc3] = 5;
        for (i, row) in gpio_entries.iter().enumerate() {
            let off = 0xc6 + i * 5;
            rom[off..off + 5].copy_from_slice(row);
        }

        // BIT header at 0x100 with 1 token ('P' v2 at 0x140, size 0x60).
        let bit = 0x100;
        rom[bit..bit + 6].copy_from_slice(&[0xff, 0xb8, b'B', b'I', b'T', 0x00]);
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
        rom[tok + 2..tok + 4].copy_from_slice(&0x0060u16.to_le_bytes());
        rom[tok + 4..tok + 6].copy_from_slice(&0x0140u16.to_le_bytes());

        let cooler_off = 0x200u32;
        let policy_off = 0x300u32;
        rom[0x140 + BIT_P_FAN_COOLER_PTR..0x140 + BIT_P_FAN_COOLER_PTR + 4]
            .copy_from_slice(&cooler_off.to_le_bytes());
        rom[0x140 + BIT_P_FAN_POLICY_PTR..0x140 + BIT_P_FAN_POLICY_PTR + 4]
            .copy_from_slice(&policy_off.to_le_bytes());

        rom[cooler_off as usize..cooler_off as usize + cooler_table.len()]
            .copy_from_slice(cooler_table);
        rom[policy_off as usize..policy_off as usize + policy_table.len()]
            .copy_from_slice(policy_table);
        rom
    }

    fn assert_matches_traced(tables: &FanTables) {
        let mut cooler = std::vec![0xaa; COOLER_GROUP_BYTES];
        tables.serialize_cooler(&mut cooler).unwrap();
        assert_eq!(&cooler[..TRACED_COOLER_PREFIX.len()], &TRACED_COOLER_PREFIX);
        assert!(cooler[TRACED_COOLER_PREFIX.len()..].iter().all(|&b| b == 0));

        let mut policy = std::vec![0xaa; POLICY_GROUP_BYTES];
        tables.serialize_policy(&mut policy).unwrap();
        assert_eq!(&policy[..TRACED_POLICY_PREFIX.len()], &TRACED_POLICY_PREFIX);
        assert!(policy[TRACED_POLICY_PREFIX.len()..].iter().all(|&b| b == 0));
    }

    #[test]
    fn vbios_fixture_matches_traced_payloads_byte_for_byte() {
        let rom = build_synthetic_rom(
            &OUR_VBIOS_COOLER_TABLE,
            &OUR_VBIOS_POLICY_TABLE,
            &OUR_GPIO_ENTRIES,
        );
        let tables = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();
        assert_matches_traced(&tables);
    }

    #[test]
    #[ignore = "requires a captured GP102 PROM dump"]
    fn gp102_prom_matches_traced_fan_payloads() {
        let prom = std::fs::read(std::env::var_os("GP102_PROM_ROM").unwrap()).unwrap();
        let mut rom = std::vec![0u8; prom.len()];
        let len = super::super::gp107_voltage::assemble_prom_image(&prom, &mut rom).unwrap();
        let tables = FanTables::from_rom(
            &rom[..len],
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();
        assert_matches_traced(&tables);
    }

    #[test]
    fn other_board_vbios_values_build_expected_payloads() {
        let mut cooler_tbl = std::vec::Vec::from(OUR_VBIOS_COOLER_TABLE);
        // Add a disabled slot 1 (`type = 0`) to confirm multi-entry tables with disabled tails pass.
        cooler_tbl[3] = 2;
        cooler_tbl.extend_from_slice(&[0u8; VBIOS_COOLER_ENTRY_BYTES]);
        // Custom board: 20% min, 95% max, tach_rate=4, rpm_min=800, rpm_max=3000, prop_gain=0x0800, hold=3000ms.
        cooler_tbl[4 + 2] = 20;
        cooler_tbl[4 + 3] = 95;
        cooler_tbl[4 + 5] = 4;
        cooler_tbl[4 + 0x0e..4 + 0x10].copy_from_slice(&800u16.to_le_bytes());
        cooler_tbl[4 + 0x10..4 + 0x12].copy_from_slice(&3000u16.to_le_bytes());
        cooler_tbl[4 + 0x12..4 + 0x14].copy_from_slice(&0x0800u16.to_le_bytes());
        cooler_tbl[4 + 0x14..4 + 0x16].copy_from_slice(&3000u16.to_le_bytes());

        let mut policy_tbl = std::vec::Vec::from(OUR_VBIOS_POLICY_TABLE);
        // Custom curve: pwm [20%, 50%, 95%], tj [40C, 70C, 85C], rpm [800, 2000, 3000].
        policy_tbl[5 + 0x11] = 20;
        policy_tbl[5 + 0x12] = 50;
        policy_tbl[5 + 0x13] = 95;
        policy_tbl[5 + 0x15..5 + 0x17].copy_from_slice(&(40i16 * 32).to_le_bytes());
        policy_tbl[5 + 0x17..5 + 0x19].copy_from_slice(&800u16.to_le_bytes());
        policy_tbl[5 + 0x19..5 + 0x1b].copy_from_slice(&(70i16 * 32).to_le_bytes());
        policy_tbl[5 + 0x1b..5 + 0x1d].copy_from_slice(&2000u16.to_le_bytes());
        policy_tbl[5 + 0x1d..5 + 0x1f].copy_from_slice(&(85i16 * 32).to_le_bytes());
        policy_tbl[5 + 0x1f..5 + 0x21].copy_from_slice(&3000u16.to_le_bytes());

        // Different tach pin (pin 12) and non-inverted fan PWM (`log0 = 2`, bit 0 clear).
        let gpio = [
            [0x0c, 0x3d, 0x00, 0x18, 0xef],
            [0x10, 0x09, 0x00, 0x80, 0xaf],
        ];
        let rom = build_synthetic_rom(&cooler_tbl, &policy_tbl, &gpio);
        let tables =
            FanTables::from_rom(&rom, PCI_ID_GTX_1080_TI, EXPECTED_PWM_CONFIG, 0x58).unwrap();

        let mut cooler = std::vec![0u8; COOLER_GROUP_BYTES];
        tables.serialize_cooler(&mut cooler).unwrap();
        assert_eq!(cooler[0x17], 4);
        assert_eq!(cooler[0x18], 12);
        assert_eq!(le::idx::u32(&cooler, 0x1c), 800);
        assert_eq!(le::idx::u32(&cooler, 0x20), 3000);
        assert_eq!(le::idx::u32(&cooler, 0x24), pct_to_ufxp16_16(20));
        assert_eq!(le::idx::u32(&cooler, 0x28), pct_to_ufxp16_16(95));
        assert_eq!(le::idx::u32(&cooler, 0x30), 0x58);
        assert_eq!(
            le::idx::u32(&cooler, 0x38),
            ((3000u64 * 1_000_000) >> 10) as u32
        );
        assert_eq!(cooler[0x44], 0);
        assert_eq!(le::idx::u32(&cooler, 0x48), 0x0800);

        let mut policy = std::vec![0u8; POLICY_GROUP_BYTES];
        tables.serialize_policy(&mut policy).unwrap();
        assert_eq!(le::idx::u32(&policy, 0x38), (70u32) << 8);
        assert_eq!(le::idx::u32(&policy, 0x3c), 0x8000);
        assert_eq!(le::idx::u32(&policy, 0x40), 2000);
        // (2000 - 800) / (70 - 40) = 40 RPM/C -> 40 * 256 = 0x2800
        assert_eq!(le::idx::u32(&policy, 0x48), 40 << 8);
        // (3000 - 2000) / (85 - 70) = 66.6667 RPM/C -> round(66.6667 * 256) = 17067 = 0x42ab
        assert_eq!(le::idx::u32(&policy, 0x50), 0x42ab);
    }

    /// Exact Fan Cooler Table v1.0 bytes from ASUS GTX 1080 Ti (`1043:85f1`, VBIOS `86.02.39.00.54`).
    const ASUS_VBIOS_COOLER_TABLE: [u8; 30] = [
        0x10, 0x04, 0x1a, 0x01, 0x02, 0x00, 0x00, 0x64, 0x3d, 0x02, 0x00, 0x10, 0x00, 0x00, 0x09,
        0xa8, 0x61, 0x00, 0x00, 0x00, 0x42, 0x0e, 0x85, 0x0b, 0x88, 0x13, 0x00, 0x64, 0x00, 0x00,
    ];

    /// Fan Policy Table v1.0 bytes from ASUS GTX 1080 Ti (`1043:85f1`, VBIOS `86.02.39.00.54`);
    /// entry offsets `0x22..=0x2f` are the reported zero fan-stop bytes.
    const ASUS_VBIOS_POLICY_TABLE: [u8; 58] = [
        0x10, 0x05, 0x35, 0x01, 0x00, 0x01, 0x01, 0x00, 0xc8, 0x00, 0x42, 0x00, 0xbe, 0xff, 0x23,
        0x2b, 0x0a, 0x01, 0x00, 0x02, 0x80, 0x00, 0x00, 0x24, 0x30, 0x00, 0xc0, 0x06, 0x00, 0x00,
        0x00, 0x07, 0x52, 0x03, 0xc0, 0x08, 0xa4, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00,
    ];

    #[test]
    fn asus_1080ti_vbios_fixture_parses_live_period_and_policy() {
        let rom = build_synthetic_rom(
            &ASUS_VBIOS_COOLER_TABLE,
            &ASUS_VBIOS_POLICY_TABLE,
            &OUR_GPIO_ENTRIES,
        );
        let tables = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();

        assert_eq!(tables.cooler.pwm_period, 1000);
        assert_eq!(tables.cooler.rpm_min, 0);
        assert_eq!(tables.cooler.rpm_max, 3650);
        assert_eq!(tables.cooler.tach_pin, 0x0d);
        assert!(tables.cooler.pwm_inverted);

        assert_eq!(tables.policy.pwm_low_pct, 0);
        assert_eq!(tables.policy.pwm_mid_pct, 36);
        assert_eq!(tables.policy.pwm_high_pct, 48);
        assert_eq!(tables.policy.tj_low, 54 * 32);
        assert_eq!(tables.policy.tj_mid, 56 * 32);
        assert_eq!(tables.policy.tj_high, 70 * 32);
        assert_eq!(tables.policy.rpm_low, 0);
        assert_eq!(tables.policy.rpm_mid, 850);
        assert_eq!(tables.policy.rpm_high, 1700);
        assert_eq!(tables.policy.fan_stop_power_topology_idx, 0xff);

        let mut cooler = std::vec![0xaa; COOLER_GROUP_BYTES];
        tables.serialize_cooler(&mut cooler).unwrap();
        assert_eq!(le::idx::u32(&cooler, 0x20), 3650);
        assert_eq!(le::idx::u32(&cooler, 0x2c), 1000);
        assert_eq!(le::idx::u32(&cooler, 0x30), EXPECTED_THERM_REF);
        assert_eq!(cooler[0x44], 1);
        assert_eq!(le::idx::u32(&cooler, 0x48), 0x0b85);

        let mut policy = std::vec![0xaa; POLICY_GROUP_BYTES];
        tables.serialize_policy(&mut policy).unwrap();
        assert_eq!(le::idx::u32(&policy, 0x38), 56 << 8);
        assert_eq!(le::idx::u32(&policy, 0x3c), pct_to_ufxp16_16(36));
        assert_eq!(le::idx::u32(&policy, 0x40), 850);
        let pwm_mid = pct_to_ufxp16_16(36);
        let pwm_high = pct_to_ufxp16_16(48);
        let expected_pwm_slope0 = ((((u64::from(pwm_mid) << 8) + 256) / 512) as u32) << 8;
        let expected_pwm_slope1 =
            ((((u64::from(pwm_high - pwm_mid) << 8) + 1792) / 3584) as u32) << 8;
        let expected_rpm_slope0 = (((850u64 << 16) + 256) / 512) as u32;
        let expected_rpm_slope1 = (((850u64 << 16) + 1792) / 3584) as u32;
        assert_eq!(le::idx::u32(&policy, 0x44), expected_pwm_slope0);
        assert_eq!(le::idx::u32(&policy, 0x48), expected_rpm_slope0);
        assert_eq!(le::idx::u32(&policy, 0x4c), expected_pwm_slope1);
        assert_eq!(le::idx::u32(&policy, 0x50), expected_rpm_slope1);
        assert_eq!(policy[0x70], 0xff);
        assert!(policy[0x71..].iter().all(|&b| b == 0));

        // Live period 1080 (25 kHz at 27 MHz) is preserved directly without inventing a period.
        let tables_1080 = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG_FLAGS | 1080,
            EXPECTED_THERM_REF,
        )
        .unwrap();
        assert_eq!(tables_1080.cooler.pwm_period, 1080);
        tables_1080.serialize_cooler(&mut cooler).unwrap();
        assert_eq!(le::idx::u32(&cooler, 0x2c), 1080);
    }

    #[test]
    fn structural_gates_refuse_unexpected_boards() {
        let base_rom = build_synthetic_rom(
            &OUR_VBIOS_COOLER_TABLE,
            &OUR_VBIOS_POLICY_TABLE,
            &OUR_GPIO_ENTRIES,
        );

        assert_eq!(
            FanTables::from_rom(
                &base_rom,
                0x1b00_10de,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF
            ),
            Err(FanRefusal::UnsupportedDevice)
        );
        // Wrong upper PWM config flags, out-of-range live periods, or bus error refuse cleanly.
        for bad_pwm_cfg0 in [
            0x1800_03e8,
            EXPECTED_PWM_CONFIG_FLAGS,
            EXPECTED_PWM_CONFIG_FLAGS | (MIN_PWM_PERIOD - 1),
            EXPECTED_PWM_CONFIG_FLAGS | (MAX_PWM_PERIOD + 1),
            EXPECTED_PWM_CONFIG_FLAGS | PWM_PERIOD_MASK,
            0xbadf_03e8,
        ] {
            assert_eq!(
                FanTables::from_rom(
                    &base_rom,
                    PCI_ID_GTX_1080_TI,
                    bad_pwm_cfg0,
                    EXPECTED_THERM_REF
                ),
                Err(FanRefusal::RegisterMismatch),
                "expected RegisterMismatch for pwm_cfg0={bad_pwm_cfg0:#x}"
            );
        }
        assert!(!is_sane_pwm_period(0));
        assert!(!is_sane_pwm_period(MIN_PWM_PERIOD - 1));
        assert!(is_sane_pwm_period(MIN_PWM_PERIOD));
        assert!(is_sane_pwm_period(1000));
        assert!(is_sane_pwm_period(1080));
        assert!(is_sane_pwm_period(MAX_PWM_PERIOD));
        assert!(!is_sane_pwm_period(MAX_PWM_PERIOD + 1));
        assert!(!is_sane_pwm_period(PWM_PERIOD_MASK));
        assert!(!is_sane_pwm_period(PWM_PERIOD_MASK + 1));

        // Zero table PWM frequency refuses cleanly in cooler parsing.
        let mut zero_freq = OUR_VBIOS_COOLER_TABLE;
        zero_freq[4 + 0x0b..4 + 0x0e].copy_from_slice(&[0, 0, 0]);
        let rom_zero_freq =
            build_synthetic_rom(&zero_freq, &OUR_VBIOS_POLICY_TABLE, &OUR_GPIO_ENTRIES);
        assert_eq!(
            FanTables::from_rom(
                &rom_zero_freq,
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF
            ),
            Err(FanRefusal::CoolerEntry)
        );
        assert_eq!(
            FanTables::from_rom(&base_rom, PCI_ID_GTX_1080_TI, EXPECTED_PWM_CONFIG, 0),
            Err(FanRefusal::RegisterMismatch)
        );
        assert_eq!(
            FanTables::from_rom(
                &base_rom,
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                0xbadf_1100
            ),
            Err(FanRefusal::RegisterMismatch)
        );
        assert_eq!(
            FanTables::from_rom(
                &[],
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF
            ),
            Err(FanRefusal::BitOrTableHeader)
        );

        // Non-zero fan-stop temperature triggers clean FanStopUnsupported refusal.
        let mut stop_policy = OUR_VBIOS_POLICY_TABLE;
        stop_policy[5 + 0x21..5 + 0x23].copy_from_slice(&(50i16 * 32).to_le_bytes());
        let rom_stop =
            build_synthetic_rom(&OUR_VBIOS_COOLER_TABLE, &stop_policy, &OUR_GPIO_ENTRIES);
        assert_eq!(
            FanTables::from_rom(
                &rom_stop,
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF
            ),
            Err(FanRefusal::FanStopUnsupported)
        );

        // Non-unity cooler scaling refuses cleanly instead of guessing obj+0x24 source.
        let mut bad_scale = OUR_VBIOS_COOLER_TABLE;
        bad_scale[4 + 6..4 + 8].copy_from_slice(&0x1200u16.to_le_bytes());
        let rom_scale = build_synthetic_rom(&bad_scale, &OUR_VBIOS_POLICY_TABLE, &OUR_GPIO_ENTRIES);
        assert_eq!(
            FanTables::from_rom(
                &rom_scale,
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF
            ),
            Err(FanRefusal::CoolerEntry)
        );

        // Unsupported policy table version refuses cleanly.
        let mut bad_ver = OUR_VBIOS_POLICY_TABLE;
        bad_ver[0] = 0x20;
        let rom_ver = build_synthetic_rom(&OUR_VBIOS_COOLER_TABLE, &bad_ver, &OUR_GPIO_ENTRIES);
        assert_eq!(
            FanTables::from_rom(
                &rom_ver,
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF
            ),
            Err(FanRefusal::BitOrTableHeader)
        );
    }

    #[test]
    fn load_rpc_encodes_load_and_unload() {
        let load = build_load_rpc(true);
        assert_eq!(load[1], UNIT_FAN);
        assert_eq!(load[2], FUNC_LOAD);
        assert_eq!(load[0x10], 1);
        let unload = build_load_rpc(false);
        assert_eq!(unload[1], UNIT_FAN);
        assert_eq!(unload[2], FUNC_LOAD);
        assert_eq!(unload[0x10], 0);
    }

    #[test]
    fn fan_pmu_mode_decodes_param_values() {
        assert_eq!(FanPmuMode::from_param(0), FanPmuMode::Off);
        assert_eq!(FanPmuMode::from_param(1), FanPmuMode::Enable);
        assert_eq!(FanPmuMode::from_param(2), FanPmuMode::DryRun);
        assert_eq!(FanPmuMode::from_param(3), FanPmuMode::Off);
        assert_eq!(FanPmuMode::from_param(u32::MAX), FanPmuMode::Off);
    }

    #[test]
    fn fan_curve_info_abi_size_matches_c_header() {
        assert_eq!(core::mem::size_of::<FanCurveInfo>(), 44);
        assert_eq!(core::mem::align_of::<FanCurveInfo>(), 4);
    }

    #[test]
    fn fan_curve_parser_accepts_valid_and_rejects_invalid_specs() {
        let c = FanCurve::parse("50:30,65:50,75:70,82:100").unwrap();
        assert_eq!(
            c.points(),
            &[
                FanCurvePoint {
                    temp_c: 50,
                    pwm_pct: 30
                },
                FanCurvePoint {
                    temp_c: 65,
                    pwm_pct: 50
                },
                FanCurvePoint {
                    temp_c: 75,
                    pwm_pct: 70
                },
                FanCurvePoint {
                    temp_c: 82,
                    pwm_pct: 100
                },
            ]
        );
        // Whitespace around commas, flat curve, boundary values, and max 8 points all pass.
        let flat = FanCurve::parse(" 0:60 , 105:60 ").unwrap();
        assert_eq!(flat.points().len(), 2);
        let max8 = FanCurve::parse("30:20,40:30,50:40,60:50,70:60,75:70,80:85,85:100").unwrap();
        assert_eq!(max8.points().len(), MAX_CURVE_POINTS);

        assert_eq!(FanCurve::parse(""), Err(FanCurveError::Empty));
        assert_eq!(FanCurve::parse("   "), Err(FanCurveError::Empty));
        assert_eq!(FanCurve::parse("50:30"), Err(FanCurveError::TooFewPoints));
        assert_eq!(
            FanCurve::parse("20:10,30:20,40:30,50:40,60:50,70:60,75:70,80:85,85:100"),
            Err(FanCurveError::TooManyPoints)
        );
        for bad in [
            "50:30,",
            ",50:30,70:80",
            "50:30,,70:80",
            "50-30,70:80",
            "50:30:1,70:80",
            "50:abc,70:80",
            "-5:30,70:80",
            "50: 30,70:80",
            "50 :30,70:80",
        ] {
            assert_eq!(
                FanCurve::parse(bad),
                Err(FanCurveError::MalformedPoint),
                "expected MalformedPoint for {bad:?}"
            );
        }
        assert_eq!(
            FanCurve::parse("50:30,106:100"),
            Err(FanCurveError::TempOutOfRange)
        );
        assert_eq!(
            FanCurve::parse("50:30,50:60"),
            Err(FanCurveError::NonMonotonicTemp)
        );
        assert_eq!(
            FanCurve::parse("70:50,60:80"),
            Err(FanCurveError::NonMonotonicTemp)
        );
        assert_eq!(
            FanCurve::parse("50:30,80:101"),
            Err(FanCurveError::PctOutOfRange)
        );
        assert_eq!(
            FanCurve::parse("50:60,70:40"),
            Err(FanCurveError::DecreasingPct)
        );
    }

    #[test]
    fn fan_curve_bdf_map_resolution_matches_and_falls_back_cleanly() {
        let global = b"50:30,80:100";
        let map = b"0000:01:00.0=50:40,75:80,82:100;02:00.0=off;0000:03:00.0=bad;0000:01:00.0=45:35,80:100";

        // Last matching entry wins for 0000:01:00.0.
        let (res, bad) = resolve_fan_curve_for_bdf(global, map, 0, 1, 0, 0);
        assert_eq!(bad, None);
        assert_eq!(
            res,
            FanCurveResolution::Custom(FanCurve::parse("45:35,80:100").unwrap())
        );

        // Short BDF '02:00.0=off' explicitly selects VBIOS over global.
        let (res, bad) = resolve_fan_curve_for_bdf(global, map, 1, 2, 0, 0);
        assert_eq!(bad, None);
        assert_eq!(res, FanCurveResolution::Vbios);

        // Matched invalid BDF entry reports Invalid (does not silently fall back to global).
        let (res, _) = resolve_fan_curve_for_bdf(global, map, 0, 3, 0, 0);
        assert_eq!(
            res,
            FanCurveResolution::Invalid {
                err: FanCurveError::MalformedPoint,
                from_map: true,
                raw: b"bad",
            }
        );

        // Absent BDF uses global curve.
        let (res, _) = resolve_fan_curve_for_bdf(global, map, 0, 4, 0, 0);
        assert_eq!(
            res,
            FanCurveResolution::Custom(FanCurve::parse("50:30,80:100").unwrap())
        );

        // Empty global and absent map selects VBIOS.
        let (res, _) = resolve_fan_curve_for_bdf(b"", b"", 0, 4, 0, 0);
        assert_eq!(res, FanCurveResolution::Vbios);

        // Malformed BDF entry in map is flagged while valid entries still resolve.
        let (res, bad) =
            resolve_fan_curve_for_bdf(b"", b"notabdf;0000:05:00.0=50:30,80:100", 0, 5, 0, 0);
        assert_eq!(bad, Some(&b"notabdf"[..]));
        assert_eq!(
            res,
            FanCurveResolution::Custom(FanCurve::parse("50:30,80:100").unwrap())
        );
    }

    fn assert_dominates_vbios_and_user(tables: &FanTables, curve: &FanCurve) {
        let vbios = tables.vbios_curve();
        let merged = tables.with_custom_curve(curve);
        let eff = merged.effective_curve();

        assert!(eff.is_custom);
        assert!(eff.pwm_min_pct >= vbios.pwm_min_pct);
        assert!(eff.pwm_min_pct <= vbios.pwm_max_pct);
        assert_eq!(eff.pwm_max_pct, vbios.pwm_max_pct);
        assert!(eff.rpm_min >= vbios.rpm_min);
        assert!(eff.rpm_min <= vbios.rpm_max);
        assert_eq!(eff.rpm_max, vbios.rpm_max);

        // Every 0.5 °C from 0 through the degree where VBIOS PWM and RPM have
        // both stopped rising, and at least through MAX_SAMPLE_C. The stock
        // slope keeps climbing past the last knot.
        let mut limit_c = MAX_SAMPLE_C;
        let temp_encode_max_c = sfxp11_5_to_24_8(i16::MAX) >> 8;
        loop {
            let t = limit_c << 8;
            let next = (limit_c + 1) << 8;
            if vbios.eval_pwm_16_16(next) <= vbios.eval_pwm_16_16(t)
                && vbios.eval_rpm(next) <= vbios.eval_rpm(t)
            {
                break;
            }
            limit_c += 1;
            assert!(
                limit_c < temp_encode_max_c,
                "VBIOS curve did not saturate inside the policy temperature encoding"
            );
        }
        for half_c in 0..=limit_c * 2 {
            let t = half_c << 7;
            let got_pwm = eff.eval_pwm_16_16(t);
            let want_v = vbios.eval_pwm_16_16(t);
            let want_u = curve.eval_pwm_16_16(t, vbios.pwm_min_pct, vbios.pwm_max_pct);
            assert!(
                got_pwm >= want_v && got_pwm >= want_u,
                "PWM dominance violated at {:.1}C: got={} vbios={} user={}",
                f64::from(half_c) / 2.0,
                got_pwm,
                want_v,
                want_u
            );
            assert!(got_pwm >= pct_to_ufxp16_16(vbios.pwm_min_pct));
            assert!(got_pwm <= pct_to_ufxp16_16(vbios.pwm_max_pct));

            let got_rpm = eff.eval_rpm(t);
            let want_vr = vbios.eval_rpm(t);
            // The cooler's PWM to RPM map binds only where the user duty exceeds the VBIOS one.
            let want_ur = if want_u > want_v {
                rpm_for_pwm_16_16(&vbios, want_u)
            } else {
                want_vr
            };
            assert!(
                got_rpm >= want_vr && got_rpm >= want_ur,
                "RPM dominance violated at {:.1}C: got={} vbios={} target={}",
                f64::from(half_c) / 2.0,
                got_rpm,
                want_vr,
                want_ur
            );
            assert!(got_rpm >= u32::from(vbios.rpm_min));
            assert!(got_rpm <= u32::from(vbios.rpm_max));
        }
    }

    #[test]
    fn custom_curve_merges_with_evga_and_asus_vbios_and_encodes_pmu_payloads() {
        let evga_rom = build_synthetic_rom(
            &OUR_VBIOS_COOLER_TABLE,
            &OUR_VBIOS_POLICY_TABLE,
            &OUR_GPIO_ENTRIES,
        );
        let evga = FanTables::from_rom(
            &evga_rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();

        let asus_rom = build_synthetic_rom(
            &ASUS_VBIOS_COOLER_TABLE,
            &ASUS_VBIOS_POLICY_TABLE,
            &OUR_GPIO_ENTRIES,
        );
        let asus = FanTables::from_rom(
            &asus_rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();

        for spec in [
            "50:30,65:50,75:70,82:100",
            "50:35,80:100",
            "50:30,70:60,82:100",
            "40:60,90:60",
            "40:20,55:80,85:100",
            "50:10,70:20,85:40",
            "50:0,84:10,90:50",
        ] {
            let curve = FanCurve::parse(spec).unwrap();
            assert_dominates_vbios_and_user(&evga, &curve);
            assert_dominates_vbios_and_user(&asus, &curve);
        }

        // Verify the brief's 4-point curve on EVGA produces a tight, accurate PMU payload.
        let brief_curve = FanCurve::parse("50:30,65:50,75:70,82:100").unwrap();
        let merged = evga.with_custom_curve(&brief_curve);
        let eff = merged.effective_curve();
        assert_eq!(eff.pwm_min_pct, 30);
        assert_eq!(eff.pwm_max_pct, 100);
        assert_eq!(eff.eval_pwm_pct(40), 30);
        assert_eq!(eff.eval_pwm_pct(50), 30);
        assert!((50..=55).contains(&eff.eval_pwm_pct(65)));
        assert!((70..=75).contains(&eff.eval_pwm_pct(75)));
        assert_eq!(eff.eval_pwm_pct(82), 100);
        assert_eq!(eff.eval_pwm_pct(90), 100);

        // Verify serialized cooler/policy bytes match effective curve and preserve static fields.
        let mut cooler = std::vec![0u8; COOLER_GROUP_BYTES];
        let mut policy = std::vec![0u8; POLICY_GROUP_BYTES];
        merged.serialize_cooler(&mut cooler).unwrap();
        merged.serialize_policy(&mut policy).unwrap();

        assert_eq!(le::idx::u32(&cooler, 0x1c), u32::from(eff.rpm_min));
        assert_eq!(le::idx::u32(&cooler, 0x20), u32::from(eff.rpm_max));
        assert_eq!(
            le::idx::u32(&cooler, 0x24),
            pct_to_ufxp16_16(eff.pwm_min_pct)
        );
        assert_eq!(
            le::idx::u32(&cooler, 0x28),
            pct_to_ufxp16_16(eff.pwm_max_pct)
        );
        assert_eq!(le::idx::u32(&cooler, 0x2c), 1000); // pwm_period untouched
        assert_eq!(le::idx::u32(&cooler, 0x30), EXPECTED_THERM_REF); // therm_ref untouched
        assert_eq!(
            le::idx::u32(&cooler, 0x38),
            ((5000u64 * 1_000_000) >> 10) as u32
        ); // max_fan_hold untouched
        assert_eq!(le::idx::u32(&cooler, 0x48), 0x0b85); // prop_gain untouched

        assert_eq!(le::idx::u32(&policy, 0x20), u32::from(CUSTOM_IIR_GAIN_MIN));
        assert_eq!(le::idx::u32(&policy, 0x24), 0xffbe);
        assert_eq!(le::idx::u32(&policy, 0x28), 0x2b23);
        assert_eq!(policy[0x2c], CUSTOM_IIR_LONG_TERM_SAMPLING_RATIO);
        assert_eq!(policy[0x2d], 1);
        assert_eq!(
            le::idx::u32(&policy, 0x30),
            CUSTOM_IIR_WIDTH_LOWER_24_8 as u32
        );
        assert_eq!(
            le::idx::u32(&policy, 0x34),
            CUSTOM_IIR_WIDTH_UPPER_24_8 as u32
        );
        assert_eq!(le::idx::u32(&policy, 0x38), eff.tj_mid_24_8 as u32);
        assert_eq!(le::idx::u32(&policy, 0x3c), eff.pwm_mid_16_16);
        assert_eq!(le::idx::u32(&policy, 0x40), eff.rpm_mid);
        assert_eq!(le::idx::u32(&policy, 0x44), eff.pwm_slope0_8_24);
        assert_eq!(le::idx::u32(&policy, 0x48), eff.rpm_slope0_24_8);
        assert_eq!(le::idx::u32(&policy, 0x4c), eff.pwm_slope1_8_24);
        assert_eq!(le::idx::u32(&policy, 0x50), eff.rpm_slope1_24_8);
        assert_eq!(policy[0x70], 0xff); // fan_stop_power_topology_idx untouched

        // A curve strictly below VBIOS everywhere keeps exact VBIOS payloads byte-for-byte.
        let sub_vbios = FanCurve::parse("50:0,84:10,90:50").unwrap();
        let merged_sub = evga.with_custom_curve(&sub_vbios);
        assert_matches_traced(&merged_sub);

        // The same holds on the ASUS table, whose VBIOS RPM curve lies below the cooler's
        // linear PWM to RPM map (36 % maps to 1315 RPM, the policy asks for 850 RPM there).
        for spec in ["0:0,105:0", "56:0,84:10,90:40"] {
            let merged = asus.with_custom_curve(&FanCurve::parse(spec).unwrap());
            assert!(!merged.effective_curve().responsive_iir, "{spec}");
            let mut want = std::vec![0u8; POLICY_GROUP_BYTES];
            let mut got = std::vec![0u8; POLICY_GROUP_BYTES];
            asus.serialize_policy(&mut want).unwrap();
            merged.serialize_policy(&mut got).unwrap();
            assert_eq!(got, want, "ASUS policy changed by sub-stock curve {spec}");
            let mut want = std::vec![0u8; COOLER_GROUP_BYTES];
            let mut got = std::vec![0u8; COOLER_GROUP_BYTES];
            asus.serialize_cooler(&mut want).unwrap();
            merged.serialize_cooler(&mut got).unwrap();
            assert_eq!(got, want, "ASUS cooler changed by sub-stock curve {spec}");
        }

        // Summary info includes all user knots in sorted order.
        let mut info = FanCurveInfo::zeroed();
        eff.fill_summary_info(Some(&brief_curve), &mut info);
        assert_eq!(info.is_custom, 1);
        assert_eq!(info.pwm_min_pct, 30);
        assert_eq!(info.pwm_max_pct, 100);
        assert_eq!(info.sample_count as usize, FAN_CURVE_SUMMARY_SAMPLES);
        let temps = &info.sample_temps[..info.sample_count as usize];
        for win in temps.windows(2) {
            assert!(win[0] < win[1]);
        }
        for pt in brief_curve.points() {
            assert!(temps.contains(&pt.temp_c));
        }
    }

    #[test]
    fn stock_fast_path_falls_through_when_half_degree_exceeds_vbios() {
        // Knots 55/56/70 °C at PWM 0/10/10, cooler floor 5%. User "55:5,56:10"
        // ties that curve at every integer degree and is above it at 55.5 °C
        // (7.5% against the 5% floor). The stock shortcut must not win.
        let mut cooler_tbl = std::vec::Vec::from(OUR_VBIOS_COOLER_TABLE);
        cooler_tbl[4 + 2] = 5;
        let mut policy_tbl = std::vec::Vec::from(OUR_VBIOS_POLICY_TABLE);
        policy_tbl[5 + 0x11] = 0;
        policy_tbl[5 + 0x12] = 10;
        policy_tbl[5 + 0x13] = 10;
        for (off, c) in [(0x15, 55i16), (0x19, 56i16), (0x1d, 70i16)] {
            policy_tbl[5 + off..5 + off + 2].copy_from_slice(&(c * 32).to_le_bytes());
        }
        let rom = build_synthetic_rom(&cooler_tbl, &policy_tbl, &OUR_GPIO_ENTRIES);
        let tables = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();
        let curve = FanCurve::parse("55:5,56:10").unwrap();
        let vbios = tables.vbios_curve();
        let half = (55 << 8) + (1 << 7);

        for c in 0..=MAX_SAMPLE_C {
            let t = c << 8;
            let user = curve.eval_pwm_16_16(t, vbios.pwm_min_pct, vbios.pwm_max_pct);
            let stock = vbios.eval_pwm_16_16(t);
            assert!(
                user <= stock,
                "integer {c} C already exceeds stock: user={user} stock={stock}"
            );
        }
        let user_half = curve.eval_pwm_16_16(half, vbios.pwm_min_pct, vbios.pwm_max_pct);
        let stock_half = vbios.eval_pwm_16_16(half);
        assert!(
            user_half > stock_half,
            "55.5 C should exceed stock: user={user_half} stock={stock_half}"
        );
        assert_eq!(stock_half, pct_to_ufxp16_16(vbios.pwm_min_pct));

        let eff = tables.with_custom_curve(&curve).effective_curve();
        let mut stock_applied = vbios;
        stock_applied.is_custom = true;
        assert_ne!(eff, stock_applied);
        assert!(eff.eval_pwm_16_16(half) >= user_half);
        assert_dominates_vbios_and_user(&tables, &curve);
    }

    #[test]
    fn custom_curve_clamps_to_vbios_cooler_min_and_max_pwm() {
        let mut cooler_tbl = std::vec::Vec::from(OUR_VBIOS_COOLER_TABLE);
        // Restrict VBIOS cooler bounds to [25%, 85%] and [900, 3100] RPM.
        cooler_tbl[4 + 2] = 25;
        cooler_tbl[4 + 3] = 85;
        cooler_tbl[4 + 0x0e..4 + 0x10].copy_from_slice(&900u16.to_le_bytes());
        cooler_tbl[4 + 0x10..4 + 0x12].copy_from_slice(&3100u16.to_le_bytes());

        let mut policy_tbl = std::vec::Vec::from(OUR_VBIOS_POLICY_TABLE);
        policy_tbl[5 + 0x11] = 25;
        policy_tbl[5 + 0x12] = 45;
        policy_tbl[5 + 0x13] = 85;
        policy_tbl[5 + 0x17..5 + 0x19].copy_from_slice(&900u16.to_le_bytes());
        policy_tbl[5 + 0x1b..5 + 0x1d].copy_from_slice(&1600u16.to_le_bytes());
        policy_tbl[5 + 0x1f..5 + 0x21].copy_from_slice(&3100u16.to_le_bytes());

        let rom = build_synthetic_rom(&cooler_tbl, &policy_tbl, &OUR_GPIO_ENTRIES);
        let tables = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();

        // User asks for 5%..100%; effective curve must stay clamped within [25%, 85%].
        let curve = FanCurve::parse("40:5,65:60,80:100").unwrap();
        assert_dominates_vbios_and_user(&tables, &curve);
        let eff = tables.with_custom_curve(&curve).effective_curve();
        assert_eq!(eff.pwm_min_pct, 25);
        assert_eq!(eff.pwm_max_pct, 85);
        assert_eq!(eff.rpm_min, 900);
        assert_eq!(eff.rpm_max, 3100);
        assert_eq!(eff.eval_pwm_pct(40), 25);
        assert_eq!(eff.eval_pwm_pct(80), 85);
        assert_eq!(eff.eval_pwm_pct(95), 85);

        // A segment that ends above the cooler maximum keeps its requested slope inside
        // the bounds: 40:25 to 80:100 is 62.5 % at 60 C, not the 55 % that interpolating
        // between the clamped knots (25 and 85) gives.
        let steep = FanCurve::parse("40:25,80:100").unwrap();
        assert_eq!(
            steep.eval_pwm_16_16(60 << 8, 25, 85),
            (pct_to_ufxp16_16(25) + pct_to_ufxp16_16(100)).div_ceil(2)
        );
        assert_eq!(steep.eval_pwm_16_16(76 << 8, 25, 85), pct_to_ufxp16_16(85));
        assert_eq!(steep.eval_pwm_16_16(30 << 8, 25, 85), pct_to_ufxp16_16(25));
        assert_dominates_vbios_and_user(&tables, &steep);
    }

    #[test]
    fn custom_curve_is_refused_when_a_vbios_knot_lies_above_the_fit_horizon() {
        let curve = FanCurve::parse("50:30,82:100").unwrap();
        let tables_with_knots = |low_c: i16, mid_c: i16, high_c: i16| {
            let mut policy_tbl = std::vec::Vec::from(OUR_VBIOS_POLICY_TABLE);
            for (off, c) in [(0x15, low_c), (0x19, mid_c), (0x1d, high_c)] {
                policy_tbl[5 + off..5 + off + 2].copy_from_slice(&(c * 32).to_le_bytes());
            }
            let rom = build_synthetic_rom(&OUR_VBIOS_COOLER_TABLE, &policy_tbl, &OUR_GPIO_ENTRIES);
            FanTables::from_rom(
                &rom,
                PCI_ID_GTX_1080_TI,
                EXPECTED_PWM_CONFIG,
                EXPECTED_THERM_REF,
            )
            .unwrap()
        };

        // Knots at 119/121/122 C: the fit would not see the last two.
        let mut above = tables_with_knots(119, 121, 122);
        let vbios = above.effective_curve();
        assert!(!above.apply_custom_curve(&curve));
        assert_eq!(above.effective_curve(), vbios);
        assert!(!above.effective_curve().is_custom);
        let mut want = std::vec![0u8; POLICY_GROUP_BYTES];
        let mut got = std::vec![0u8; POLICY_GROUP_BYTES];
        tables_with_knots(119, 121, 122)
            .serialize_policy(&mut want)
            .unwrap();
        above.serialize_policy(&mut got).unwrap();
        assert_eq!(got, want);

        // The last knot exactly on the horizon is still fitted.
        let mut on = tables_with_knots(100, 110, 120);
        assert!(on.apply_custom_curve(&curve));
        assert!(on.effective_curve().is_custom);
    }

    #[test]
    fn flat_60_custom_does_not_undercut_stock_slope_past_the_last_knot() {
        // Knots 110/115/120 °C at 0/25/50 %. The dual-slope does not stop on the
        // last knot: stock is 65 % at 123 °C, so a flat 60 % curve that wins on
        // 0..=120 °C undercuts the VBIOS tail.
        let mut policy_tbl = std::vec::Vec::from(OUR_VBIOS_POLICY_TABLE);
        policy_tbl[5 + 0x11] = 0;
        policy_tbl[5 + 0x12] = 25;
        policy_tbl[5 + 0x13] = 50;
        for (off, c) in [(0x15, 110i16), (0x19, 115i16), (0x1d, 120i16)] {
            policy_tbl[5 + off..5 + off + 2].copy_from_slice(&(c * 32).to_le_bytes());
        }
        let rom = build_synthetic_rom(&OUR_VBIOS_COOLER_TABLE, &policy_tbl, &OUR_GPIO_ENTRIES);
        let tables = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();
        let vbios = tables.vbios_curve();
        assert_eq!(vbios.eval_pwm_pct(120), 50);
        assert_eq!(vbios.eval_pwm_pct(123), 65);
        let flat = FanCurve::parse("0:60,105:60").unwrap();
        assert!(
            vbios.eval_pwm_16_16(123 << 8)
                > flat.eval_pwm_16_16(123 << 8, vbios.pwm_min_pct, vbios.pwm_max_pct)
        );

        let mut fitted = tables;
        assert!(
            fitted.apply_custom_curve(&flat),
            "flat 60% stays representable once the fit includes the stock tail"
        );
        assert_dominates_vbios_and_user(&tables, &flat);

        // Already at the cooler maximum before stock finishes climbing, so the
        // tail was covered without extending the horizon.
        let covers = FanCurve::parse("50:30,82:100").unwrap();
        let mut covered = tables;
        assert!(covered.apply_custom_curve(&covers));
        assert_dominates_vbios_and_user(&tables, &covers);
    }

    #[test]
    fn custom_curve_responsive_iir_respects_vbios_bounds_and_preserves_default_bytes() {
        let mut policy_tbl = std::vec::Vec::from(OUR_VBIOS_POLICY_TABLE);
        policy_tbl[5 + 7..5 + 9].copy_from_slice(&0x1000u16.to_le_bytes());
        policy_tbl[5 + 0x0d..5 + 0x0f].copy_from_slice(&64i16.to_le_bytes());
        policy_tbl[5 + 0x0f..5 + 0x11].copy_from_slice(&32i16.to_le_bytes());
        let rom = build_synthetic_rom(&OUR_VBIOS_COOLER_TABLE, &policy_tbl, &OUR_GPIO_ENTRIES);
        let tables = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap();

        let mut vbios_pol = std::vec![0u8; POLICY_GROUP_BYTES];
        tables.serialize_policy(&mut vbios_pol).unwrap();
        assert_eq!(le::idx::u32(&vbios_pol, 0x20), 0x42);
        assert_eq!(le::idx::u32(&vbios_pol, 0x24), 0x1000);
        assert_eq!(vbios_pol[0x2c], 10);
        assert_eq!(le::idx::u32(&vbios_pol, 0x30), 0x0100);
        assert_eq!(le::idx::u32(&vbios_pol, 0x34), 0x0200);

        let curve = FanCurve::parse("50:30,82:100").unwrap();
        let merged = tables.with_custom_curve(&curve);
        let mut custom_pol = std::vec![0u8; POLICY_GROUP_BYTES];
        merged.serialize_policy(&mut custom_pol).unwrap();
        assert_eq!(le::idx::u32(&custom_pol, 0x20), 0x1000);
        assert_eq!(le::idx::u32(&custom_pol, 0x24), 0x1000);
        assert_eq!(custom_pol[0x2c], 1);
        assert_eq!(le::idx::u32(&custom_pol, 0x30), 0x0080);
        assert_eq!(le::idx::u32(&custom_pol, 0x34), 0x0200);

        // The custom deadband is never wider than the VBIOS one. An upper width of 0.25 C
        // over a lower width of 0 leaves no room for the 0.5 C gap: the VBIOS pair stays.
        assert_eq!(custom_iir_widths(0, 0x40), (0, 0x40));
        assert_eq!(custom_iir_widths(0x40, 0x60), (0x40, 0x60));
        assert_eq!(custom_iir_widths(-0x100, -0x90), (-0x100, -0x90));
        // Room for the gap: tightened as before.
        assert_eq!(custom_iir_widths(0x100, 0x200), (0x80, 0x200));
        assert_eq!(custom_iir_widths(0x80, 0x1000), (0x80, 0x400));
        assert_eq!(custom_iir_widths(0, 0x80), (0, 0x80));
        // And through the serializer, from raw VBIOS widths lower = 0, upper = 8.
        policy_tbl[5 + 0x0d..5 + 0x0f].copy_from_slice(&8i16.to_le_bytes());
        policy_tbl[5 + 0x0f..5 + 0x11].copy_from_slice(&0i16.to_le_bytes());
        let rom = build_synthetic_rom(&OUR_VBIOS_COOLER_TABLE, &policy_tbl, &OUR_GPIO_ENTRIES);
        let narrow = FanTables::from_rom(
            &rom,
            PCI_ID_GTX_1080_TI,
            EXPECTED_PWM_CONFIG,
            EXPECTED_THERM_REF,
        )
        .unwrap()
        .with_custom_curve(&curve);
        assert!(narrow.effective_curve().responsive_iir);
        narrow.serialize_policy(&mut custom_pol).unwrap();
        assert_eq!(le::idx::u32(&custom_pol, 0x30), 0);
        assert_eq!(le::idx::u32(&custom_pol, 0x34), 0x0040);
    }
}
