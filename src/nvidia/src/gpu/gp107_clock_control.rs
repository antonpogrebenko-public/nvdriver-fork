//! GP107 CLK frequency-controller descriptors from the VBIOS.

use super::{
    gp107_clock_domains::ClockDomains, gp107_voltage, pmu_pmgr::write_boardobjgrp_e32_header,
    rom_bit,
};
use nv_rs_abi::NvStatus;

const HEADER_BYTES: usize = 0x20;
const RECORD_BYTES: usize = 0xe0;
pub const GROUP_BYTES: usize = HEADER_BYTES + 32 * RECORD_BYTES;

/// Serialize the legacy one-rail frequency-controller table parsed by
/// _nv000184rm and uploaded by _nv019994rm. Additional controller modes
/// and nonzero optional gains are outside this table format.
pub fn serialize_group(
    rom: &[u8],
    domains: &ClockDomains<'_>,
    out: &mut [u8],
) -> Result<(), NvStatus> {
    if out.len() != GROUP_BYTES {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let bit = rom_bit::locate(rom, 0).map_err(|_| NvStatus::INVALID_ARGUMENT)?;
    if bit.status != NvStatus::OK {
        return Err(bit.status);
    }
    let clock = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Clock)?;
    // nvgpu@1ae0167 bios.h:38,969-989 defines 34-byte vbios_fct_1x_entry; GP107 uses 42-byte.
    let (header, records, stride) = gp107_voltage::table_v10(rom, clock, 0x18, 6, 34)?;
    if header.len() != 6 || !matches!(stride, 34 | 42) {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let zero = core::hint::black_box(0);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    let mut mask = 0u32;
    let mut controller_ids = 0u32;
    for (index, record) in records.chunks_exact(stride).enumerate() {
        if record[0] == 0 {
            continue;
        }
        if record[0] != 1
            || record[3] != 1
            || record[5] != 1
            || record.iter().enumerate().any(|(offset, value)| {
                *value != 0 && !matches!(offset, 0 | 1 | 2 | 3 | 5 | 0x1a | 0x1b | 0x22 | 0x26)
            })
        {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let id = 1u32
            .checked_shl(u32::from(record[2]))
            .filter(|id| controller_ids & id == 0)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        controller_ids |= id;
        let domain = domains
            .domains()
            .find(|domain| domain.index == record[1])
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        if domain.program_range.is_none() {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let base = HEADER_BYTES + index * RECORD_BYTES;
        let row = &mut out[base..base + RECORD_BYTES];
        row[0] = 1;
        row[5] = record[2];
        row[6] = record[3];
        for (byte, value) in row[8..12].iter_mut().zip(domain.api_mask.to_le_bytes()) {
            *byte = core::hint::black_box(value);
        }
        row[0xc] = record[0x1a];
        row[0xd] = record[0x1b];
        row[0x39] = record[5];
        row[0x3a] = record.get(0x22).copied().unwrap_or(0);
        row[0x3e] = record.get(0x26).copied().unwrap_or(0);
        mask |= 1 << index;
    }
    if mask == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    write_boardobjgrp_e32_header(out, 6, (32 - mask.leading_zeros()) as u8, mask);
    out[1] = u8::MAX;
    out[0xc] = header[4];
    out[0xd] = header[5];
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the board ROM and the NVIDIA PMU controller group"]
    fn gp107_frequency_controllers_match_stock() {
        let rom = std::fs::read(std::env::var("GP107_BOARD_ROM").unwrap()).unwrap();
        let captures =
            std::path::PathBuf::from(std::env::var_os("GP107_STOCK_BOARD_GROUPS").unwrap());
        let stock = std::fs::read(captures.join("group_0d_06_07cfa0.bin")).unwrap();
        let domains = ClockDomains::from_rom(&rom).unwrap();
        let mut actual = [0u8; GROUP_BYTES];
        assert_eq!(serialize_group(&rom, &domains, &mut actual), Ok(()));
        assert_eq!(actual.len(), stock.len());
        for (offset, (actual, stock)) in actual.into_iter().zip(stock).enumerate() {
            assert_eq!(actual, stock, "Controller at {offset:#x}");
        }
    }

    #[test]
    fn freq_controller_accepts_34_and_42_byte_records_and_rejects_other_strides() {
        let make_rom = |stride: u8, extra_22: u8, extra_26: u8| {
            let mut rom = std::vec![0u8; 0x600];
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
            rom[tok] = b'C';
            rom[tok + 1] = 2;
            rom[tok + 2..tok + 4].copy_from_slice(&0x20u16.to_le_bytes());
            rom[tok + 4..tok + 6].copy_from_slice(&0x0200u16.to_le_bytes());
            // Clocks table @ 0x300, FreqCtrl table @ 0x400.
            rom[0x208..0x20c].copy_from_slice(&0x0300u32.to_le_bytes());
            rom[0x218..0x21c].copy_from_slice(&0x0400u32.to_le_bytes());

            // Clocks table: ver=0x10, hsz=7, esz=9, cnt=9, hal=2, sample=200ms.
            rom[0x300..0x307].copy_from_slice(&[0x10, 7, 9, 9, 2, 0xc8, 0x00]);
            let usages = [1u8, 2, 1, 2, 2, 0, 0, 1, 2];
            for (idx, usage) in usages.into_iter().enumerate() {
                let off = 0x307 + idx * 9;
                rom[off] = usage;
                if usage != 0 {
                    rom[off + 1] = 0;
                    rom[off + 2] = 1;
                }
            }

            // FreqCtrl table: ver=0x10, hsz=6, esz=stride, cnt=1, period=0x000a.
            rom[0x400..0x406].copy_from_slice(&[0x10, 6, stride, 1, 0x0a, 0x00]);
            let rec = 0x406usize;
            rom[rec] = 1; // PI controller
            rom[rec + 1] = 0; // GPC domain
            rom[rec + 2] = 3; // GPC0 controller ID
            rom[rec + 3] = 1; // freq mode
            rom[rec + 5] = 1; // poison
            rom[rec + 0x1a] = 0x4c;
            if usize::from(stride) >= 42 {
                rom[rec + 0x22] = extra_22;
                rom[rec + 0x26] = extra_26;
            }
            rom
        };

        let rom34 = make_rom(34, 0, 0);
        let domains34 = ClockDomains::from_rom(&rom34).unwrap();
        let mut out34 = [0u8; GROUP_BYTES];
        assert_eq!(serialize_group(&rom34, &domains34, &mut out34), Ok(()));
        assert_eq!(out34[HEADER_BYTES], 1);
        assert_eq!(out34[HEADER_BYTES + 5], 3);
        assert_eq!(out34[HEADER_BYTES + 0xc], 0x4c);
        assert_eq!(out34[HEADER_BYTES + 0x3a], 0);
        assert_eq!(out34[HEADER_BYTES + 0x3e], 0);

        let rom42 = make_rom(42, 0x12, 0x34);
        let domains42 = ClockDomains::from_rom(&rom42).unwrap();
        let mut out42 = [0u8; GROUP_BYTES];
        assert_eq!(serialize_group(&rom42, &domains42, &mut out42), Ok(()));
        assert_eq!(out42[HEADER_BYTES + 0x3a], 0x12);
        assert_eq!(out42[HEADER_BYTES + 0x3e], 0x34);

        let rom36 = make_rom(36, 0, 0);
        let domains36 = ClockDomains::from_rom(&rom36).unwrap();
        let mut out36 = [0u8; GROUP_BYTES];
        assert_eq!(
            serialize_group(&rom36, &domains36, &mut out36),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }
}
