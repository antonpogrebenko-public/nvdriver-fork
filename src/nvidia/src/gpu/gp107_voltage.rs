//! Pascal voltage groups derived from the board VBIOS.
//!
//! The GP107 PMU uses the class 0x13 E32 device group at 0x1e4b50.
//! _nv000275rm reads the BIT P v2 device table and _nv051645rm calculates
//! each PWM period from the selected clock source. The PMU-facing record
//! has a different layout from the host object and the GV100 serializer.

use super::{pmu_pmgr::write_boardobjgrp_e32_header, rom_bit};
use crate::le;
use nv_rs_abi::NvStatus;

const CLASS_DEVICE: u8 = 0x13;
const CLASS_RAIL: u8 = 0x12;
const CLASS_POLICY: u8 = 0x14;
const RAIL_POINTER: usize = 0x68;
const DEVICE_POINTER: usize = 0x6c;
const POLICY_POINTER: usize = 0x70;
const DEVICES_OFFSET: usize = 0x10;
const DEVICE_BYTES: usize = 0x40;
pub const DEVICE_GROUP_BYTES: usize = DEVICES_OFFSET + 32 * DEVICE_BYTES;
pub const RAIL_GROUP_BYTES: usize = 0x20 + 32 * 0x50;
pub const POLICY_GROUP_BYTES: usize = 0x10 + 32 * 0x20;
pub const GROUP_BYTES: usize = DEVICE_GROUP_BYTES + RAIL_GROUP_BYTES + POLICY_GROUP_BYTES;

/// GP107 source 4 names PTHERM VID PWM channel zero.
pub const VID_PERIOD_REGISTER: u32 = 0x20340;
pub const VID_DUTY_REGISTER: u32 = 0x20344;
pub const VID_TRIGGER: u32 = 1 << 31;
const VID_COUNT: u32 = 0xfff;

pub struct ThermalVid {
    settle_us: u16,
    period: u32,
    min_uv: u32,
    max_uv: u32,
    base_uv: u32,
    scale_uv: u32,
}

impl ThermalVid {
    pub fn from_groups(groups: &[u8]) -> Result<Self, NvStatus> {
        if groups.len() != GROUP_BYTES || !le::idx::eq(&groups[..3], &[1, 0xff, CLASS_DEVICE]) {
            return Err(invalid());
        }
        let rail = DEVICE_GROUP_BYTES + 0x20;
        let start = DEVICES_OFFSET + usize::from(groups[rail + 0x10]) * DEVICE_BYTES;
        let row = groups
            .get(start..start + DEVICE_BYTES)
            .filter(|_| start < DEVICE_GROUP_BYTES)
            .ok_or_else(invalid)?;
        let read = |offset| {
            u32::from_le_bytes([
                row[offset],
                row[offset + 1],
                row[offset + 2],
                row[offset + 3],
            ])
        };
        if row[0] != 3 || read(0x28) != 4 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let period = read(0x1c);
        let min_uv = read(0xc);
        let max_uv = read(0x10);
        let base_uv = read(0x20);
        let scale_uv = read(0x24);
        if period == 0
            || period > VID_COUNT
            || min_uv == 0
            || min_uv > base_uv
            || base_uv > max_uv
            || scale_uv == 0
            || scale_uv > max_uv - base_uv
        {
            return Err(invalid());
        }
        Ok(Self {
            settle_us: u16::try_from(read(0x08)).map_err(|_| invalid())?,
            period,
            min_uv,
            max_uv,
            base_uv,
            scale_uv,
        })
    }

    /// Voltage Device Table 1.x settle_time_us for the selected PWM regulator.
    pub fn settle_us(&self) -> u32 {
        u32::from(self.settle_us)
    }

    pub fn expected_duty(&self, uv: u32) -> Result<u32, NvStatus> {
        let offset = uv.checked_sub(self.base_uv).ok_or_else(invalid)?;
        if !(self.min_uv..=self.max_uv).contains(&uv) || offset > self.scale_uv {
            return Err(invalid());
        }
        let scaled = u64::from(offset) * u64::from(self.period);
        let scale = u64::from(self.scale_uv);
        // _nv000275rm stores base + floor(duty * scale / period) for each positive-slope VID.
        // Invert that table and reject voltages between adjacent entries.
        let duty = scaled.div_ceil(scale) as u32;
        if self.voltage_at_duty(duty) != uv {
            return Err(invalid());
        }
        Ok(duty)
    }

    fn voltage_at_duty(&self, duty: u32) -> u32 {
        self.base_uv + (u64::from(duty) * u64::from(self.scale_uv) / u64::from(self.period)) as u32
    }

    pub const fn calibration(&self) -> (u32, u32, u32) {
        (self.period, self.base_uv, self.scale_uv)
    }

    /// Read the PWM command delivered to the regulator when its trigger
    /// has cleared. This is independent of the PMU's cached rail voltage.
    pub fn readback(&self, period: u32, duty: u32) -> Result<(u32, u32), NvStatus> {
        let bus_error = |word| word == u32::MAX || word & 0xfff0_0000 == 0xbad0_0000;
        if bus_error(period)
            || bus_error(duty)
            || period & VID_COUNT != self.period
            || duty & VID_TRIGGER != 0
            || duty & VID_COUNT > self.period
        {
            return Err(invalid());
        }
        let duty = duty & VID_COUNT;
        Ok((duty, self.voltage_at_duty(duty)))
    }
}

/// Decode live PTHERM VID PWM registers (`0x20340`/`0x20344`) using cached calibration.
pub fn decode_vid_uv(
    period_cfg: u32,
    base_uv: u32,
    scale_uv: u32,
    raw_period: u32,
    raw_duty: u32,
) -> Option<u32> {
    let bus_error = |word: u32| word == u32::MAX || word & 0xfff0_0000 == 0xbad0_0000;
    if period_cfg == 0
        || period_cfg > VID_COUNT
        || bus_error(raw_period)
        || bus_error(raw_duty)
        || raw_period & VID_COUNT != period_cfg
        || raw_duty & VID_TRIGGER != 0
        || raw_duty & VID_COUNT > period_cfg
    {
        return None;
    }
    let duty = raw_duty & VID_COUNT;
    let voltage = (u64::from(duty) * u64::from(scale_uv) / u64::from(period_cfg)) as u32;
    let uv = base_uv.checked_add(voltage)?;
    (500_000..=1_200_000).contains(&uv).then_some(uv)
}

/// One steady Boost 3.0 tick's hwmon publication.
///
/// `volt_uv` is the `in0_input` argument: `Some` is a live VID measurement,
/// `None` is an explicit invalidation. Power and clock are published either way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SteadyTickPublish {
    pub volt_uv: Option<u32>,
    pub power_mw: u32,
    pub gpc_mhz: Option<u32>,
}

/// Voltage word for `nv_rs_hwmon_update_gp10x_telemetry`.
/// `None` is 0, which that adapter treats as ENODATA (`volt_uv >= 1000` is valid).
pub fn hwmon_volt_word(measured: Option<u32>) -> u32 {
    measured.unwrap_or(0)
}

/// Publication of one steady tick.
///
/// `requested_uv` is the rail the governor asked for (`current.rail.target_uv`),
/// not a VID measurement. It is not published: doing so would revive a voltage
/// a VID decode failure already cleared. Power and clock still publish.
pub fn steady_tick_publish(
    _requested_uv: u32,
    power_mw: u32,
    gpc_mhz: Option<u32>,
) -> SteadyTickPublish {
    SteadyTickPublish {
        volt_uv: None,
        power_mw,
        gpc_mhz,
    }
}

/// Reads the PTHERM VID period and duty and decodes them.
///
/// `read` returns `None` for an access the bus refused (frozen or removed BAR0).
/// A refused word is not a register value of 0: duty 0 decodes to `base_uv`.
pub fn read_vid_uv(
    period_cfg: u32,
    base_uv: u32,
    scale_uv: u32,
    mut read: impl FnMut(u32) -> Option<u32>,
) -> Option<u32> {
    let raw_period = read(VID_PERIOD_REGISTER)?;
    let raw_duty = read(VID_DUTY_REGISTER)?;
    decode_vid_uv(period_cfg, base_uv, scale_uv, raw_period, raw_duty)
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

pub(super) fn token_v2(rom: &[u8], bit: u32, id: rom_bit::BitTokenId) -> Result<&[u8], NvStatus> {
    let token = rom_bit::find_bit_token(rom, bit, id)?
        .filter(|token| token.data_version == 2)
        .ok_or(NvStatus::NOT_SUPPORTED)?;
    let start = token.data_ptr as usize;
    rom.get(start..start.saturating_add(usize::from(token.data_size)))
        .ok_or_else(invalid)
}

pub(super) fn table_v10<'a>(
    rom: &'a [u8],
    power: &[u8],
    pointer: usize,
    min_header: usize,
    min_record: usize,
) -> Result<(&'a [u8], &'a [u8], usize), NvStatus> {
    let address = u32::from_le_bytes(
        power
            .get(pointer..pointer + 4)
            .ok_or_else(invalid)?
            .try_into()
            .map_err(|_| invalid())?,
    ) as usize;
    let data = rom
        .get(address..)
        .filter(|_| address != 0)
        .ok_or_else(invalid)?;
    let &[0x10, header, stride, count, ..] = data else {
        return Err(NvStatus::NOT_SUPPORTED);
    };
    let (header, stride, count) = (usize::from(header), usize::from(stride), usize::from(count));
    if header < min_header || stride < min_record || count == 0 || count > 32 {
        return Err(invalid());
    }
    let end = header + stride * count;
    Ok((
        data.get(..header).ok_or_else(invalid)?,
        data.get(header..end).ok_or_else(invalid)?,
        stride,
    ))
}

fn le24(field: &[u8]) -> u32 {
    u32::from_le_bytes([field[0], field[1], field[2], 0])
}

fn word(row: &mut [u8], offset: usize, value: u32) {
    for (byte, source) in row[offset..offset + 4].iter_mut().zip(value.to_le_bytes()) {
        *byte = core::hint::black_box(source);
    }
}

fn e32_header(out: &mut [u8], class: u8, mask: u32) {
    let slots = (32 - mask.leading_zeros()) as u8;
    write_boardobjgrp_e32_header(out, class, slots, mask);
    out[1] = 0xff;
}

fn has_thermal_vid_pwm(rom: &[u8]) -> Result<bool, NvStatus> {
    let dcb = rom.get(0x36..0x38).ok_or_else(invalid)?;
    let dcb = usize::from(u16::from_le_bytes([dcb[0], dcb[1]]));
    let header = rom.get(dcb..dcb + 12).ok_or_else(invalid)?;
    if header[0] != 0x41
        || header[1] < 12
        || !le::idx::eq(&header[6..10], &[0xcb, 0xbd, 0xdc, 0x4e])
    {
        return Ok(false);
    }
    let gpio = usize::from(u16::from_le_bytes([header[10], header[11]]));
    let table = rom.get(gpio..).filter(|_| gpio != 0).ok_or_else(invalid)?;
    let &[0x41, header, count, 5, ..] = table else {
        return Ok(false);
    };
    let start = usize::from(header);
    let rows = table
        .get(start..start + 5 * usize::from(count))
        .ok_or_else(invalid)?;
    if header < 6 {
        return Ok(false);
    }
    // GP107 uses the GPIO fallback. _nv059995rm converts DCB tag 0x81
    // to the internal VID selector 0x78. Pin 0 with the PWM_1 mux is
    // the board wiring that selects the thermal VID PWM source.
    let mut vid = rows.as_chunks::<5>().0.iter().filter(|row| row[1] == 0x81);
    Ok(vid
        .next()
        .is_some_and(|row| row[0] & 0x7f == 0 && row[2] == 0x5d && row[3] & 0x80 != 0)
        && vid.next().is_none())
}

fn pwm_device(record: &[u8], row: &mut [u8]) -> Result<(), NvStatus> {
    // Logic rail, direct VID sources and positive PWM slopes. Other rail
    // types and external GPIO selection require their own board providers.
    if record[0] != 2 || record[1] != 0 || record[7] != 0xff || record[15] != 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let (source, source_hz) = match record[11] {
        0 => (4, 108_000_000u32),
        1 => (14, 27_000_000),
        2 => (16, 27_000_000),
        _ => return Err(NvStatus::NOT_SUPPORTED),
    };
    let requested_hz = le24(&record[4..7]);
    let period = source_hz
        .checked_div(requested_hz)
        // Source 4 is read back through the 12-bit thermal VID counter.
        .filter(|n| *n != 0 && (source != 4 || *n <= VID_COUNT))
        .ok_or_else(invalid)?;
    let delay = u32::from(u16::from_le_bytes([record[2], record[3]]));
    let min_uv = le24(&record[8..11]);
    let max_uv = le24(&record[12..15]);
    let base_uv = le24(&record[16..19]);
    let scale_uv = u32::from_le_bytes(record[20..24].try_into().map_err(|_| invalid())?);
    if min_uv == 0
        || min_uv > base_uv
        || base_uv > max_uv
        || scale_uv == 0
        || scale_uv > max_uv - base_uv
        || record[19] > 1
    {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let step_uv = scale_uv / period;
    if step_uv == 0 {
        return Err(invalid());
    }
    row[0] = 3;
    word(row, 0x08, delay);
    word(row, 0x0c, min_uv);
    word(row, 0x10, max_uv);
    word(row, 0x14, step_uv);
    word(row, 0x1c, period);
    word(row, 0x20, base_uv);
    word(row, 0x24, scale_uv);
    word(row, 0x28, source);
    row[0x2c] = 0xff;
    word(row, 0x30, u32::MAX);
    Ok(())
}

struct RailDevices {
    normal: u8,
    attached: u32,
}

fn serialize_devices(rom: &[u8], power: &[u8], out: &mut [u8]) -> Result<RailDevices, NvStatus> {
    let (_, records, stride) = table_v10(rom, power, DEVICE_POINTER, 4, 24)?;
    if stride != 24 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut mask = 0u32;
    let mut indices = [u8::MAX; 3];
    for (index, record) in records.chunks_exact(stride).enumerate() {
        if record[0] == 0 {
            continue;
        }
        let start = DEVICES_OFFSET + index * DEVICE_BYTES;
        pwm_device(record, &mut out[start..start + DEVICE_BYTES])?;
        let slot = &mut indices[usize::from(record[11])];
        if *slot != u8::MAX {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        *slot = index as u8;
        mask |= 1 << index;
    }
    let [normal, _, boot] = indices;
    if normal == u8::MAX {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    e32_header(out, CLASS_DEVICE, mask);
    Ok(RailDevices {
        normal,
        attached: mask & !1u32.checked_shl(u32::from(boot)).unwrap_or(0),
    })
}

fn programmable_clocks(rom: &[u8], bit: u32) -> Result<u32, NvStatus> {
    let token = token_v2(rom, bit, rom_bit::BitTokenId::Clock)?;
    let (_, records, stride) = table_v10(rom, token, 8, 7, 9)?;
    if stride != 9 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut mask = 0;
    for (index, record) in records.chunks_exact(stride).enumerate() {
        match record[0] {
            0 => {}
            1 | 2 => mask |= 1 << index,
            _ => return Err(NvStatus::NOT_SUPPORTED),
        }
    }
    if mask == 0 {
        Err(NvStatus::NOT_SUPPORTED)
    } else {
        Ok(mask)
    }
}

fn serialize_rail(
    rom: &[u8],
    power: &[u8],
    devices: RailDevices,
    clocks: u32,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    let (header, record, stride) = table_v10(rom, power, RAIL_POINTER, 5, 11)?;
    if record.len() != 11 || stride != 11 || header[4] != 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    e32_header(out, CLASS_RAIL, 1);
    word(out, 0x10, 1);
    let row = &mut out[0x20..0x70];
    row[0] = 2;
    for (offset, selector) in [4, 5, 6, 9, 10].into_iter().enumerate() {
        let value = record[selector];
        row[6 + 2 * offset] = value;
        if value == u8::MAX {
            row[7 + 2 * offset] = u8::MAX;
        }
    }
    row[0x10] = devices.normal;
    row[0x11] = devices.normal;
    row[0x12] = u8::MAX;
    row[0x13] = u8::MAX;
    // The legacy PMU rail serializer retains the operation-2 device
    // association in the mask and leaves the two optional indices unset.
    word(row, 0x18, devices.attached);
    word(row, 0x1c, clocks);
    row[0x3d] = 1; // LOGIC
    word(row, 0x46, u32::MAX);
    Ok(())
}

fn serialize_policy(rom: &[u8], power: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    let (header, record, stride) = table_v10(rom, power, POLICY_POINTER, 5, 9)?;
    // One single-rail policy for LOGIC. The PERF core policy selects slot 0.
    if record.len() != 9 || stride != 9 || header[4] != 0 || !le::idx::eq(&record[..2], &[1, 0]) {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    e32_header(out, CLASS_POLICY, 1);
    out[0x10] = 1;
    Ok(())
}

/// Serialize the legacy device, rail and policy groups for a single LOGIC
/// rail with the GP107 thermal VID GPIO wiring.
pub fn serialize_groups(rom: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    if out.len() != GROUP_BYTES {
        return Err(invalid());
    }
    if !has_thermal_vid_pwm(rom)? {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
    if bit.status != NvStatus::OK {
        return Err(bit.status);
    }
    let power = token_v2(rom, bit.offset, rom_bit::BitTokenId::Perf)?;
    let clocks = programmable_clocks(rom, bit.offset)?;
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let (device, rest) = out.split_at_mut(DEVICE_GROUP_BYTES);
    let (rail, policy) = rest.split_at_mut(RAIL_GROUP_BYTES);
    let devices = serialize_devices(rom, power, device)?;
    serialize_rail(rom, power, devices, clocks, rail)?;
    serialize_policy(rom, power, policy)?;
    Ok(())
}

/// Assemble a runtime VBIOS image from a raw PROM dump by walking the PCI ROM /
/// NPDS / NPDE image chain. The output is image 0 followed by everything from the first
/// `0xe0` extension image to the end of the chain. Only the images between image 0 and
/// that `0xe0` image (the `0x03` UEFI image on the GTX 1080 Ti) are skipped; an image of
/// any type after it is appended, as Nouveau's `imaged_addr` mapping addresses it. Follows
/// Linux v6.8 Nouveau
/// `nvkm/subdev/bios/{pcir.c:27-69,npde.c:28-59,image.c:29-83,base.c:31-47,170-178}`.
pub fn assemble_prom_image(prom: &[u8], out: &mut [u8]) -> Result<usize, NvStatus> {
    let mut base = 0usize;
    let mut image0_size = 0usize;
    let mut imaged_addr = None;
    let mut total_end = 0usize;
    let mut saw_last = false;

    for idx in 0..16 {
        let sig = le::get::u16(prom, base).ok_or_else(invalid)?;
        if !matches!(sig, 0xaa55 | 0xbb77 | 0x4e56) {
            return Err(invalid());
        }
        let pcir_rel = usize::from(le::get::u16(prom, base + 0x18).ok_or_else(invalid)?);
        if pcir_rel == 0 {
            return Err(invalid());
        }
        let pcir = base.checked_add(pcir_rel).ok_or_else(invalid)?;
        let header = prom.get(pcir..pcir + 0x18).ok_or_else(invalid)?;
        if !matches!(&header[..4], b"PCIR" | b"RGIS" | b"NPDS") {
            return Err(invalid());
        }
        let hdr_len = usize::from(le::idx::u16(header, 0x0a));
        let mut size = usize::from(le::idx::u16(header, 0x10)) * 512;
        let image_type = header[0x14];
        let mut last = header[0x15] & 0x80 != 0;

        if idx == 0 && (header[4..6] != [0xde, 0x10] || image_type != 0) {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        // End of the last header that sized this image. The 0x18-byte prefix
        // is only the minimum: a declared PCIR length of at least that prefix
        // extends the header, so one that runs past the image is rejected.
        let mut headers_end = pcir + 0x18;
        if hdr_len >= 0x18 {
            let declared = pcir.checked_add(hdr_len).ok_or_else(invalid)?;
            headers_end = headers_end.max(declared);
        }
        if image_type == 0x70 {
            last = true;
        } else if let Some(npde) = pcir.checked_add(hdr_len).map(|end| (end + 0x0f) & !0x0f)
            && let Some(npde_hdr) = prom.get(npde..npde + 12)
            && &npde_hdr[..4] == b"NPDE"
        {
            size = usize::from(le::idx::u16(npde_hdr, 8)) * 512;
            last = npde_hdr[10] & 0x80 != 0;
            headers_end = npde + 12;
        }

        let end = base.checked_add(size).ok_or_else(invalid)?;
        // An image is sized and terminated by its own headers only: one that lies past the
        // image's end belongs to a later block of the flash.
        if size == 0 || end > prom.len() || headers_end > end {
            return Err(invalid());
        }
        if idx == 0 {
            image0_size = size;
        } else if image_type == 0xe0 && imaged_addr.is_none() {
            imaged_addr = Some(base);
        }
        total_end = end;
        if last {
            saw_last = true;
            break;
        }
        base = end;
    }

    if !saw_last || image0_size == 0 || total_end == 0 {
        return Err(invalid());
    }
    let tail_len = imaged_addr.map_or(0, |addr| total_end.saturating_sub(addr));
    let total = image0_size.checked_add(tail_len).ok_or_else(invalid)?;
    if total > out.len() {
        return Err(NvStatus::INSUFFICIENT_RESOURCES);
    }
    le::idx::copy(&mut out[..image0_size], &prom[..image0_size]);
    if let Some(addr) = imaged_addr {
        le::idx::copy(&mut out[image0_size..total], &prom[addr..total_end]);
    }
    Ok(total)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    fn cleared_voltage_stays_invalid_across_a_steady_tick() {
        // 843_750 µV and 120_000 mW are rails and power samples already used by
        // the Boost 3.0 telemetry tests. 1582 MHz is a GP10x hwmon clock sample.
        let requested_uv = 843_750;
        let tick = steady_tick_publish(requested_uv, 120_000, Some(1582));
        assert_eq!(hwmon_volt_word(tick.volt_uv), 0);
        assert_eq!(tick.power_mw, 120_000);
        assert_eq!(tick.gpc_mhz, Some(1582));
        // A live VID sample is what validates in0_input. 850_000 µV is the
        // decode of period 160, duty 64 in the Boost 3.0 VID test.
        assert_eq!(hwmon_volt_word(Some(850_000)), 850_000);
    }

    #[test]
    fn refused_vid_duty_read_decodes_to_none() {
        // Calibration from the GP10x telemetry test: duty 0 is base_uv, in range.
        const PERIOD: u32 = 120;
        const BASE: u32 = 500_000;
        const SCALE: u32 = 700_000;
        let regs = |duty: Option<u32>| {
            move |reg: u32| match reg {
                VID_PERIOD_REGISTER => Some(PERIOD),
                VID_DUTY_REGISTER => duty,
                _ => None,
            }
        };
        assert_eq!(
            read_vid_uv(PERIOD, BASE, SCALE, regs(Some(0))),
            decode_vid_uv(PERIOD, BASE, SCALE, PERIOD, 0),
        );
        assert_eq!(read_vid_uv(PERIOD, BASE, SCALE, regs(None)), None);
    }

    #[test]
    fn thermal_vid_accepts_only_voltages_in_the_pwm_table() {
        for scale_uv in [1_000_000u32, 1_000_001, 1_000_119] {
            let vid = ThermalVid {
                settle_us: 0,
                period: 160,
                min_uv: 300_000,
                max_uv: 300_000 + scale_uv,
                base_uv: 300_000,
                scale_uv,
            };
            for duty in 0..=vid.period {
                let uv = vid.base_uv + duty * scale_uv / vid.period;
                assert_eq!(vid.readback(vid.period, duty), Ok((duty, uv)));
                assert_eq!(vid.expected_duty(uv), Ok(duty));
                assert_eq!(vid.expected_duty(uv + 1), Err(invalid()));
            }
        }
    }

    #[test]
    fn thermal_vid_pwm_period_must_fit_its_register() {
        let mut record = [0u8; 24];
        let mut row = [0; DEVICE_BYTES];
        record[0] = 2;
        record[7] = 0xff;
        record[8..11].copy_from_slice(&300_000u32.to_le_bytes()[..3]);
        record[12..15].copy_from_slice(&1_300_000u32.to_le_bytes()[..3]);
        record[16..19].copy_from_slice(&300_000u32.to_le_bytes()[..3]);
        record[20..24].copy_from_slice(&1_000_000u32.to_le_bytes());
        for (frequency, expected) in [(26_368u32, Ok(())), (26_367, Err(invalid()))] {
            record[4..7].copy_from_slice(&frequency.to_le_bytes()[..3]);
            assert_eq!(pwm_device(&record, &mut row), expected);
        }
        assert_eq!(
            u32::from_le_bytes(row[0x1c..0x20].try_into().unwrap()),
            VID_COUNT
        );
    }

    #[test]
    #[ignore = "requires the GP107 board ROM and a PMU capture from NVIDIA's driver"]
    fn gp107_vbios_groups_match_stock() {
        let rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let dir = std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let mut output = [0u8; GROUP_BYTES];
        assert_eq!(serialize_groups(&rom, &mut output), Ok(()));
        let vid = ThermalVid::from_groups(&output).unwrap();
        assert_eq!(vid.settle_us(), 128);
        for (uv, duty) in [(668_750, 59), (706_250, 65), (743_750, 71)] {
            assert_eq!(vid.expected_duty(uv), Ok(duty));
            assert_eq!(vid.readback(160, duty), Ok((duty, uv)));
        }
        assert_eq!(vid.readback(160, VID_TRIGGER | 65), Err(invalid()));
        assert_eq!(vid.readback(0xbadf_1100, 0xbadf_1100), Err(invalid()));
        let (devices, rest) = output.split_at(DEVICE_GROUP_BYTES);
        let (rail, policy) = rest.split_at(RAIL_GROUP_BYTES);
        for (name, output) in [
            ("group_0e_13_1e4b50.bin", devices),
            ("group_0e_12_1e5770.bin", rail),
            ("group_0e_14_1e5360.bin", policy),
        ] {
            let capture = std::fs::read(dir.join(name)).unwrap();
            assert_eq!(output.len(), capture.len());
            for (offset, (actual, stock)) in output.iter().zip(capture).enumerate() {
                assert_eq!(*actual, stock, "{name} at {offset:#x}");
            }
        }
    }

    #[test]
    fn assemble_prom_image_skips_uefi_and_appends_nv_data() {
        let mut prom = std::vec![0u8; 4 * 512];
        // Image 0: PC-AT (type 0x00, 512 B, not last via NPDE)
        prom[0..2].copy_from_slice(&0xaa55u16.to_le_bytes());
        prom[0x18..0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom[0x20..0x24].copy_from_slice(b"PCIR");
        prom[0x24..0x28].copy_from_slice(&[0xde, 0x10, 0x06, 0x1b]);
        prom[0x2a..0x2c].copy_from_slice(&0x18u16.to_le_bytes());
        prom[0x30..0x32].copy_from_slice(&1u16.to_le_bytes());
        prom[0x34] = 0x00;
        prom[0x35] = 0x00;
        prom[0x40..0x44].copy_from_slice(b"NPDE");
        prom[0x48..0x4a].copy_from_slice(&1u16.to_le_bytes());
        prom[0x4a] = 0x00;
        prom[0x100] = 0xaa;

        // Image 1: UEFI (type 0x03, 512 B, pcir last=1 but NPDE last=0)
        let i1 = 512;
        prom[i1..i1 + 2].copy_from_slice(&0xaa55u16.to_le_bytes());
        prom[i1 + 0x18..i1 + 0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom[i1 + 0x20..i1 + 0x24].copy_from_slice(b"PCIR");
        prom[i1 + 0x2a..i1 + 0x2c].copy_from_slice(&0x18u16.to_le_bytes());
        prom[i1 + 0x30..i1 + 0x32].copy_from_slice(&1u16.to_le_bytes());
        prom[i1 + 0x34] = 0x03;
        prom[i1 + 0x35] = 0x80;
        prom[i1 + 0x40..i1 + 0x44].copy_from_slice(b"NPDE");
        prom[i1 + 0x48..i1 + 0x4a].copy_from_slice(&1u16.to_le_bytes());
        prom[i1 + 0x4a] = 0x00;
        prom[i1 + 0x100] = 0xbb;

        // Image 2: NV data (type 0xe0, 512 B)
        let i2 = 1024;
        prom[i2..i2 + 2].copy_from_slice(&0x4e56u16.to_le_bytes());
        prom[i2 + 0x18..i2 + 0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom[i2 + 0x20..i2 + 0x24].copy_from_slice(b"NPDS");
        prom[i2 + 0x2a..i2 + 0x2c].copy_from_slice(&0x18u16.to_le_bytes());
        prom[i2 + 0x30..i2 + 0x32].copy_from_slice(&1u16.to_le_bytes());
        prom[i2 + 0x34] = 0xe0;
        prom[i2 + 0x40..i2 + 0x44].copy_from_slice(b"NPDE");
        prom[i2 + 0x48..i2 + 0x4a].copy_from_slice(&1u16.to_le_bytes());
        prom[i2 + 0x4a] = 0x00;
        prom[i2 + 0x100] = 0xcc;

        // Image 3: NV tail (type 0x70, 512 B -> always last)
        let i3 = 1536;
        prom[i3..i3 + 2].copy_from_slice(&0x4e56u16.to_le_bytes());
        prom[i3 + 0x18..i3 + 0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom[i3 + 0x20..i3 + 0x24].copy_from_slice(b"NPDS");
        prom[i3 + 0x2a..i3 + 0x2c].copy_from_slice(&0x18u16.to_le_bytes());
        prom[i3 + 0x30..i3 + 0x32].copy_from_slice(&1u16.to_le_bytes());
        prom[i3 + 0x34] = 0x70;
        prom[i3 + 0x100] = 0xdd;

        let mut out = std::vec![0u8; 4 * 512];
        assert_eq!(assemble_prom_image(&prom, &mut out), Ok(3 * 512));
        assert_eq!(out[0x100], 0xaa);
        assert_eq!(out[512 + 0x100], 0xcc);
        assert_eq!(out[1024 + 0x100], 0xdd);
    }

    #[test]
    fn assemble_prom_image_single_image_and_rejects_non_nvidia() {
        let mut prom = std::vec![0u8; 512];
        prom[0..2].copy_from_slice(&0xaa55u16.to_le_bytes());
        prom[0x18..0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom[0x20..0x24].copy_from_slice(b"PCIR");
        prom[0x24..0x28].copy_from_slice(&[0xde, 0x10, 0xba, 0x1c]);
        prom[0x2a..0x2c].copy_from_slice(&0x18u16.to_le_bytes());
        prom[0x30..0x32].copy_from_slice(&1u16.to_le_bytes());
        prom[0x34] = 0x00;
        prom[0x35] = 0x80;
        prom[0x80] = 0x5a;

        let mut out = std::vec![0u8; 512];
        assert_eq!(assemble_prom_image(&prom, &mut out), Ok(512));
        assert_eq!(out[0x80], 0x5a);

        prom[0x24..0x26].copy_from_slice(&[0x02, 0x10]);
        assert_eq!(
            assemble_prom_image(&prom, &mut out),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    #[test]
    fn assemble_prom_image_rejects_headers_outside_their_image() {
        // One 512-byte image whose PCIR pointer leads into the next block of the flash.
        let mut prom = std::vec![0u8; 2 * 512];
        prom[0..2].copy_from_slice(&0xaa55u16.to_le_bytes());
        prom[0x18..0x1a].copy_from_slice(&0x220u16.to_le_bytes());
        prom[0x220..0x224].copy_from_slice(b"PCIR");
        prom[0x224..0x228].copy_from_slice(&[0xde, 0x10, 0x06, 0x1b]);
        prom[0x22a..0x22c].copy_from_slice(&0x18u16.to_le_bytes());
        prom[0x230..0x232].copy_from_slice(&1u16.to_le_bytes());
        prom[0x235] = 0x80;
        let mut out = std::vec![0u8; 2 * 512];
        assert_eq!(assemble_prom_image(&prom, &mut out), Err(invalid()));

        // A PCIR at the very end of image 0 whose NPDE header falls into the next block.
        let mut prom = std::vec![0u8; 2 * 512];
        prom[0..2].copy_from_slice(&0xaa55u16.to_le_bytes());
        prom[0x18..0x1a].copy_from_slice(&0x1e8u16.to_le_bytes());
        prom[0x1e8..0x1ec].copy_from_slice(b"PCIR");
        prom[0x1ec..0x1f0].copy_from_slice(&[0xde, 0x10, 0x06, 0x1b]);
        prom[0x1f2..0x1f4].copy_from_slice(&0x18u16.to_le_bytes());
        prom[0x1f8..0x1fa].copy_from_slice(&1u16.to_le_bytes());
        prom[0x200..0x204].copy_from_slice(b"NPDE");
        prom[0x208..0x20a].copy_from_slice(&1u16.to_le_bytes());
        prom[0x20a] = 0x80;
        assert_eq!(assemble_prom_image(&prom, &mut out), Err(invalid()));

        // The same NPDE inside the image is accepted.
        prom[0x18..0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom.copy_within(0x1e8..0x200, 0x20);
        prom.copy_within(0x200..0x20c, 0x40);
        assert_eq!(assemble_prom_image(&prom, &mut out), Ok(512));

        // A declared PCIR length of 0x400 runs past this 512-byte image.
        let mut prom = std::vec![0u8; 512];
        prom[0..2].copy_from_slice(&0xaa55u16.to_le_bytes());
        prom[0x18..0x1a].copy_from_slice(&0x20u16.to_le_bytes());
        prom[0x20..0x24].copy_from_slice(b"PCIR");
        prom[0x24..0x28].copy_from_slice(&[0xde, 0x10, 0x06, 0x1b]);
        prom[0x2a..0x2c].copy_from_slice(&0x400u16.to_le_bytes());
        prom[0x30..0x32].copy_from_slice(&1u16.to_le_bytes());
        prom[0x34] = 0x00;
        prom[0x35] = 0x80;
        assert_eq!(assemble_prom_image(&prom, &mut out), Err(invalid()));

        // The same image with the 0x18-byte PCIR length is accepted.
        prom[0x2a..0x2c].copy_from_slice(&0x18u16.to_le_bytes());
        assert_eq!(assemble_prom_image(&prom, &mut out), Ok(512));
    }

    #[test]
    fn assemble_prom_image_rejects_unterminated_chain() {
        let mut prom = std::vec![0u8; 16 * 512];
        for i in 0..16 {
            let b = i * 512;
            prom[b..b + 2].copy_from_slice(&0xaa55u16.to_le_bytes());
            prom[b + 0x18..b + 0x1a].copy_from_slice(&0x20u16.to_le_bytes());
            prom[b + 0x20..b + 0x24].copy_from_slice(b"PCIR");
            prom[b + 0x24..b + 0x28].copy_from_slice(&[0xde, 0x10, 0x06, 0x1b]);
            prom[b + 0x2a..b + 0x2c].copy_from_slice(&0x18u16.to_le_bytes());
            prom[b + 0x30..b + 0x32].copy_from_slice(&1u16.to_le_bytes());
            prom[b + 0x34] = 0x00;
            prom[b + 0x35] = 0x00;
        }
        let mut out = std::vec![0u8; 16 * 512];
        assert_eq!(assemble_prom_image(&prom, &mut out), Err(invalid()));
    }

    #[test]
    #[ignore = "requires a captured GP102 PROM dump"]
    fn gp102_prom_parses_all_pmu_board_groups() {
        let prom = std::fs::read(std::env::var_os("GP102_PROM_ROM").unwrap()).unwrap();
        let mut rom = std::vec![0u8; prom.len()];
        let len = assemble_prom_image(&prom, &mut rom).unwrap();
        let rom = &rom[..len];

        let mut voltage = std::vec![0u8; GROUP_BYTES];
        assert_eq!(serialize_groups(rom, &mut voltage), Ok(()));
        let vid = ThermalVid::from_groups(&voltage).unwrap();
        assert_eq!(vid.readback(0xa0, 0x40), Ok((0x40, 700_000)));

        let domains = super::super::gp107_clock_domains::ClockDomains::from_rom(rom).unwrap();
        let mut buf = std::vec![0u8; super::super::gp107_clock_domains::GROUP_BYTES];
        assert_eq!(domains.serialize_group(&mut buf), Ok(()));

        let programs = super::super::gp107_clock_programs::ClockPrograms::from_rom(rom).unwrap();
        let mut buf = std::vec![0u8; super::super::gp107_clock_programs::GROUP_BYTES];
        assert_eq!(
            programs.serialize_group(
                &domains,
                super::super::gp107_clock_fll::LUT_POINTS,
                &mut buf
            ),
            Ok(())
        );

        let fuses = super::super::gp107_clock_vin::Fuses {
            revision: 1,
            gpc0: 0x01d3_6917,
            gpc1: 0x0000_988f,
            gpc2: 0x0046_f88f,
            gpc3: 0x0044_98ba,
            gpc4: 0x0042_0890,
            gpc5: 0x0042_5843,
            shared: 0x0044_f87b,
            sram: 0x0043_5986,
        };
        let mut buf = std::vec![0u8; super::super::gp107_clock_vin::GROUP_BYTES];
        assert_eq!(
            super::super::gp107_clock_vin::serialize_group(rom, &fuses, &mut buf),
            Ok(())
        );

        let mut fll = std::vec![0u8; super::super::gp107_clock_fll::GROUP_BYTES];
        assert_eq!(
            super::super::gp107_clock_fll::serialize_group(rom, &domains, &mut fll),
            Ok(())
        );
        for id in 3..=8 {
            let scale = super::super::gp107_clock_fll::frequency_scale(
                &fll,
                super::super::gp107_clock_transition::GPC2CLK,
                Some(id),
            )
            .unwrap();
            assert_eq!(scale.coefficient_mhz(48), 1215);
        }

        let mut pts = std::vec![0u8; super::super::gp107_clock_points::GROUP_BYTES];
        assert_eq!(
            super::super::gp107_clock_points::serialize_group(&programs, &domains, &mut pts),
            Ok(())
        );
        let mut status = std::vec![0u8; super::super::gp107_clock_points::STATUS_BYTES];
        assert_eq!(
            super::super::gp107_clock_points::serialize_status(&pts, &mut status),
            Ok(())
        );

        let mut ctrl = std::vec![0u8; super::super::gp107_clock_control::GROUP_BYTES];
        assert_eq!(
            super::super::gp107_clock_control::serialize_group(rom, &domains, &mut ctrl),
            Ok(())
        );

        let vfe = super::super::gp107_clock_vfe::ClockVfe::from_rom(rom).unwrap();
        let mut vars = std::vec![0u8; super::super::gp107_clock_vfe::VARIABLE_GROUP_BYTES];
        let mut eqs = std::vec![0u8; super::super::gp107_clock_vfe::EQUATION_GROUP_BYTES];
        assert_eq!(vfe.serialize_variables(&mut vars), Ok(()));
        assert_eq!(vfe.serialize_equations(&mut eqs), Ok(()));

        let therm = super::super::gp107_clock_thermal::ClockThermal::from_rom(rom).unwrap();
        let mut tdev = std::vec![0u8; super::super::gp107_clock_thermal::DEVICE_GROUP_BYTES];
        let mut tch = std::vec![0u8; super::super::gp107_clock_thermal::CHANNEL_GROUP_BYTES];
        assert_eq!(therm.serialize_devices(&mut tdev), Ok(()));
        assert_eq!(therm.serialize_channels(&mut tch), Ok(()));

        let pstates = super::super::gp107_clock_pstate::ClockPstates::from_rom(rom).unwrap();
        assert_eq!(pstates.initial_id(), 8);
        assert_eq!(pstates.highest_target(), 3);
        let boost = pstates.boost_clock(0).unwrap();
        assert_eq!(boost.pstate_id, 0);
        assert_eq!(boost.frequency_mhz, 2960);
        let turbo = pstates.turbo_boost_clock(0).unwrap();
        assert_eq!(turbo.pstate_id, 0);
        assert_eq!(turbo.frequency_mhz, 3164);
    }
}
