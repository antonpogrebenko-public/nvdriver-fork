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

fn le16(bytes: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([bytes[off], bytes[off + 1]])
}

fn le16_signed(bytes: &[u8], off: usize) -> i16 {
    i16::from_le_bytes([bytes[off], bytes[off + 1]])
}

fn le24(bytes: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], 0])
}

fn le32(bytes: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
}

fn pct_to_ufxp16_16(pct: u8) -> u32 {
    ((u32::from(pct) << 16) + 50) / 100
}

fn sfxp11_5_to_24_8(raw: i16) -> i32 {
    i32::from(raw) << 3
}

fn zero_fill(out: &mut [u8]) {
    let zero = core::hint::black_box(0u8);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
}

fn write_u16(out: &mut [u8], offset: usize, value: u16) {
    for (dst, src) in out[offset..offset + 2].iter_mut().zip(value.to_le_bytes()) {
        *dst = core::hint::black_box(src);
    }
}

fn write_u32(out: &mut [u8], offset: usize, value: u32) {
    for (dst, src) in out[offset..offset + 4].iter_mut().zip(value.to_le_bytes()) {
        *dst = core::hint::black_box(src);
    }
}

fn write_i32(out: &mut [u8], offset: usize, value: i32) {
    write_u32(out, offset, value as u32);
}

fn dcb_gpio_entries(rom: &[u8]) -> Result<&[[u8; 5]], FanRefusal> {
    let dcb_off_bytes = rom.get(0x36..0x38).ok_or(FanRefusal::DcbGpio)?;
    let dcb_off = usize::from(u16::from_le_bytes([dcb_off_bytes[0], dcb_off_bytes[1]]));
    let dcb_hdr = rom
        .get(dcb_off..dcb_off.saturating_add(12))
        .filter(|_| dcb_off != 0)
        .ok_or(FanRefusal::DcbGpio)?;
    if dcb_hdr[0] != 0x41 || dcb_hdr[1] < 12 || dcb_hdr[6..10] != [0xcb, 0xbd, 0xdc, 0x4e] {
        return Err(FanRefusal::DcbGpio);
    }
    let gpio_off = usize::from(u16::from_le_bytes([dcb_hdr[10], dcb_hdr[11]]));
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
    let offset = le32(token, ptr_off) as usize;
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
        Ok(Self { cooler, policy })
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
        let scaling = le16(row, 6);
        let offset = le16(row, 8);
        let pwm_func = row[0x0a];
        let pwm_freq = le24(row, 0x0b);
        let rpm_min = le16(row, 0x0e);
        let rpm_max = le16(row, 0x10);
        let prop_gain = le16(row, 0x12);
        let max_fan_hold_ms = le16(row, 0x14);
        let flags1 = row[0x16];
        let max_fan_pwm_pct = row[0x17];
        let trailing = le16(row, 0x18);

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
        let sampling_period_ms = le16(row, 3);
        let iir_gain_min = le16(row, 5);
        let iir_gain_max = le16(row, 7);
        let iir_gain_short_term = le16(row, 9);
        let iir_long_term_sampling_ratio = row[0x0b];
        let iir_filter_power = row[0x0c];
        let iir_filter_width_upper = le16_signed(row, 0x0d);
        let iir_filter_width_lower = le16_signed(row, 0x0f);
        let pwm_low_pct = row[0x11];
        let pwm_mid_pct = row[0x12];
        let pwm_high_pct = row[0x13];
        let curve_flags = row[0x14];
        let tj_low = le16_signed(row, 0x15);
        let rpm_low = le16(row, 0x17);
        let tj_mid = le16_signed(row, 0x19);
        let rpm_mid = le16(row, 0x1b);
        let tj_high = le16_signed(row, 0x1d);
        let rpm_high = le16(row, 0x1f);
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

    #[inline(never)]
    pub fn serialize_cooler(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != COOLER_GROUP_BYTES {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        zero_fill(out);
        write_boardobjgrp_e32_header(out, CLASS_COOLER, 1, 1);
        out[1] = core::hint::black_box(0xff);

        let c = &self.cooler;
        let obj = &mut out[COOLER_HEADER_BYTES..COOLER_HEADER_BYTES + COOLER_OBJECT_BYTES];
        obj[0x00] = core::hint::black_box(c.cooler_type);
        obj[0x06] = core::hint::black_box(1);
        obj[0x07] = core::hint::black_box(c.tach_rate);
        obj[0x08] = core::hint::black_box(c.tach_pin);
        write_u32(obj, 0x0c, u32::from(c.rpm_min));
        write_u32(obj, 0x10, u32::from(c.rpm_max));
        write_u32(obj, 0x14, pct_to_ufxp16_16(c.pwm_min_pct));
        write_u32(obj, 0x18, pct_to_ufxp16_16(c.pwm_max_pct));
        write_u32(obj, 0x1c, c.pwm_period);
        write_u32(obj, 0x20, c.therm_ref);
        write_u32(obj, 0x24, 0x0001_0000);
        let hold_ticks = ((u64::from(c.max_fan_hold_ms) * 1_000_000) >> 10) as u32;
        write_u32(obj, 0x28, hold_ticks);
        write_u32(obj, 0x30, PWM_SOURCE_SCI_FAN);
        obj[0x34] = core::hint::black_box(u8::from(c.pwm_inverted));
        write_u32(obj, 0x38, u32::from(c.prop_gain));
        Ok(())
    }

    #[inline(never)]
    pub fn serialize_policy(&self, out: &mut [u8]) -> Result<(), NvStatus> {
        if out.len() != POLICY_GROUP_BYTES {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        zero_fill(out);
        write_boardobjgrp_e32_header(out, CLASS_POLICY, 1, 1);
        out[1] = core::hint::black_box(0xff);
        out[0x0c] = core::hint::black_box(1);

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

        let obj = &mut out[POLICY_HEADER_BYTES..POLICY_HEADER_BYTES + POLICY_OBJECT_BYTES];
        obj[0x00] = core::hint::black_box(p.policy_type);
        obj[0x05] = core::hint::black_box(0xff);
        obj[0x06] = core::hint::black_box(p.cooler_idx);
        write_u16(obj, 0x08, p.sampling_period_ms);
        write_u32(obj, 0x10, u32::from(p.iir_gain_min));
        write_u32(obj, 0x14, u32::from(p.iir_gain_max));
        write_u32(obj, 0x18, u32::from(p.iir_gain_short_term));
        obj[0x1c] = core::hint::black_box(p.iir_long_term_sampling_ratio);
        obj[0x1d] = core::hint::black_box(p.iir_filter_power);
        write_i32(obj, 0x20, sfxp11_5_to_24_8(p.iir_filter_width_lower));
        write_i32(obj, 0x24, sfxp11_5_to_24_8(p.iir_filter_width_upper));
        write_i32(obj, 0x28, tj_mid);
        write_u32(obj, 0x2c, pwm_mid);
        write_u32(obj, 0x30, u32::from(p.rpm_mid));
        write_u32(obj, 0x34, pwm_slope0);
        write_u32(obj, 0x38, rpm_slope0);
        write_u32(obj, 0x3c, pwm_slope1);
        write_u32(obj, 0x40, rpm_slope1);
        obj[0x60] = core::hint::black_box(p.fan_stop_power_topology_idx);
        Ok(())
    }
}

pub fn build_load_rpc(load: bool) -> [u8; LOAD_RPC_BYTES] {
    let mut rpc = [0u8; LOAD_RPC_BYTES];
    rpc[1] = UNIT_FAN;
    rpc[2] = FUNC_LOAD;
    rpc[0x10] = u8::from(load);
    rpc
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
        assert_eq!(le32(&cooler, 0x1c), 800);
        assert_eq!(le32(&cooler, 0x20), 3000);
        assert_eq!(le32(&cooler, 0x24), pct_to_ufxp16_16(20));
        assert_eq!(le32(&cooler, 0x28), pct_to_ufxp16_16(95));
        assert_eq!(le32(&cooler, 0x30), 0x58);
        assert_eq!(le32(&cooler, 0x38), ((3000u64 * 1_000_000) >> 10) as u32);
        assert_eq!(cooler[0x44], 0);
        assert_eq!(le32(&cooler, 0x48), 0x0800);

        let mut policy = std::vec![0u8; POLICY_GROUP_BYTES];
        tables.serialize_policy(&mut policy).unwrap();
        assert_eq!(le32(&policy, 0x38), (70u32) << 8);
        assert_eq!(le32(&policy, 0x3c), 0x8000);
        assert_eq!(le32(&policy, 0x40), 2000);
        // (2000 - 800) / (70 - 40) = 40 RPM/C -> 40 * 256 = 0x2800
        assert_eq!(le32(&policy, 0x48), 40 << 8);
        // (3000 - 2000) / (85 - 70) = 66.6667 RPM/C -> round(66.6667 * 256) = 17067 = 0x42ab
        assert_eq!(le32(&policy, 0x50), 0x42ab);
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
        assert_eq!(le32(&cooler, 0x20), 3650);
        assert_eq!(le32(&cooler, 0x2c), 1000);
        assert_eq!(le32(&cooler, 0x30), EXPECTED_THERM_REF);
        assert_eq!(cooler[0x44], 1);
        assert_eq!(le32(&cooler, 0x48), 0x0b85);

        let mut policy = std::vec![0xaa; POLICY_GROUP_BYTES];
        tables.serialize_policy(&mut policy).unwrap();
        assert_eq!(le32(&policy, 0x38), 56 << 8);
        assert_eq!(le32(&policy, 0x3c), pct_to_ufxp16_16(36));
        assert_eq!(le32(&policy, 0x40), 850);
        let pwm_mid = pct_to_ufxp16_16(36);
        let pwm_high = pct_to_ufxp16_16(48);
        let expected_pwm_slope0 = ((((u64::from(pwm_mid) << 8) + 256) / 512) as u32) << 8;
        let expected_pwm_slope1 =
            ((((u64::from(pwm_high - pwm_mid) << 8) + 1792) / 3584) as u32) << 8;
        let expected_rpm_slope0 = (((850u64 << 16) + 256) / 512) as u32;
        let expected_rpm_slope1 = (((850u64 << 16) + 1792) / 3584) as u32;
        assert_eq!(le32(&policy, 0x44), expected_pwm_slope0);
        assert_eq!(le32(&policy, 0x48), expected_rpm_slope0);
        assert_eq!(le32(&policy, 0x4c), expected_pwm_slope1);
        assert_eq!(le32(&policy, 0x50), expected_rpm_slope1);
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
        assert_eq!(le32(&cooler, 0x2c), 1080);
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
}
