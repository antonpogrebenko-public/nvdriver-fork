//! GP107 performance bounds and power base-clock requests from BIT P v2.

use super::{gp107_voltage, rom_bit};
use nv_rs_abi::NvStatus;

const CLOCK_DOMAINS: usize = 8;
const DOMAIN_SLOTS: usize = CLOCK_DOMAINS + 1;
const PSTATE_HEADER_BYTES: usize = 10;
const PSTATE_BASE_BYTES: usize = 3;
const CLOCK_BYTES: usize = 6;
const PSTATE_BYTES: usize = PSTATE_BASE_BYTES + DOMAIN_SLOTS * CLOCK_BYTES;
// BIT 'P' v2 +0x38: Nouveau v6.8 vpstate.c:28-39. 16-byte v2.0 header observed on GP102 only.
const BASE_CLOCK_POINTER: usize = 0x38;
const BASE_CLOCK_HEADER_GP102: u8 = 0x10;
const BASE_CLOCK_HEADER_GP107: u8 = 0x12;
const BASE_CLOCK_SLOTS: usize = 4;
const BASE_CLOCK_SLOT_BYTES: usize = 10;
const BASE_CLOCK_RECORD_BYTES: usize = 1 + BASE_CLOCK_SLOTS * BASE_CLOCK_SLOT_BYTES;
const FREQUENCY_MASK: u32 = 0x3fff;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ClockBounds {
    pub nominal_mhz: u16,
    pub min_mhz: u16,
    pub max_mhz: u16,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PcieBounds {
    pub nominal: u16,
    pub min: u16,
    pub max: u16,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Pstate {
    pub id: u8,
    pub clocks: [ClockBounds; CLOCK_DOMAINS],
    /// The last GP107 domain stores a PCIe rate code instead of MHz.
    pub pcie: PcieBounds,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BoostClock {
    pub pstate_id: u8,
    pub frequency_mhz: u32,
}

pub struct ClockPstates<'a> {
    records: &'a [[u8; PSTATE_BYTES]],
    boost_record: &'a [u8; BASE_CLOCK_RECORD_BYTES],
    turbo_record: Option<&'a [u8; BASE_CLOCK_RECORD_BYTES]>,
    initial_id: u8,
}

fn invalid() -> NvStatus {
    NvStatus::INVALID_ARGUMENT
}

fn table<'a>(rom: &'a [u8], power: &[u8], pointer: usize) -> Result<&'a [u8], NvStatus> {
    let address = power.get(pointer..pointer + 4).ok_or_else(invalid)?;
    let address = u32::from_le_bytes(address.try_into().map_err(|_| invalid())?) as usize;
    rom.get(address..)
        .filter(|_| address != 0)
        .ok_or_else(invalid)
}

fn decode_bounds(record: &[u8; PSTATE_BYTES], domain: usize) -> (u16, u16, u16) {
    let offset = PSTATE_BASE_BYTES + domain * CLOCK_BYTES;
    let nominal = u16::from_le_bytes([record[offset], record[offset + 1]]);
    let limits = u32::from_le_bytes([
        record[offset + 2],
        record[offset + 3],
        record[offset + 4],
        record[offset + 5],
    ]);
    (
        nominal & FREQUENCY_MASK as u16,
        (limits & FREQUENCY_MASK) as u16,
        ((limits >> 14) & FREQUENCY_MASK) as u16,
    )
}

impl<'a> ClockPstates<'a> {
    pub fn from_rom(rom: &'a [u8]) -> Result<Self, NvStatus> {
        let bit = rom_bit::locate(rom, 0).map_err(|_| invalid())?;
        if bit.status != NvStatus::OK {
            return Err(bit.status);
        }
        let power = gp107_voltage::token_v2(rom, bit.offset, rom_bit::BitTokenId::Perf)?;
        let pstates = table(rom, power, 0)?;
        let &[0x50, 10, 3, count, 6, 9, _, initial_level, ..] = pstates else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        let last = PSTATE_HEADER_BYTES + usize::from(count) * PSTATE_BYTES;
        let records = pstates
            .get(PSTATE_HEADER_BYTES..last)
            .ok_or_else(invalid)?
            .as_chunks::<PSTATE_BYTES>()
            .0;
        let mut levels = 0u16;
        for record in records.iter().filter(|record| record[0] != u8::MAX) {
            let bit = 1u16
                .checked_shl(u32::from(record[0]))
                .filter(|bit| levels & bit == 0)
                .ok_or_else(invalid)?;
            levels |= bit;
            for domain in 0..DOMAIN_SLOTS {
                let (nominal, min, max) = decode_bounds(record, domain);
                if min > nominal || nominal > max {
                    return Err(invalid());
                }
            }
        }
        if levels & 1u16.checked_shl(u32::from(initial_level)).unwrap_or(0) == 0 {
            return Err(invalid());
        }

        let base = table(rom, power, BASE_CLOCK_POINTER)?;
        // Byte 6 = base boost index, byte 7 = factory boost index on 16-byte GP102
        // VPState 2.0 header (observed on GP102 only; Nouveau vpstate.c:52-72 is v1.0).
        let &[0x20, header_len @ (BASE_CLOCK_HEADER_GP102 | BASE_CLOCK_HEADER_GP107), 1, count, 4, 10, boost_index, turbo_index, ..] =
            base
        else {
            return Err(NvStatus::NOT_SUPPORTED);
        };
        let header_bytes = usize::from(header_len);
        let last = header_bytes + usize::from(count) * BASE_CLOCK_RECORD_BYTES;
        let rows = base
            .get(header_bytes..last)
            .ok_or_else(invalid)?
            .as_chunks::<BASE_CLOCK_RECORD_BYTES>()
            .0;
        let boost_record = rows.get(usize::from(boost_index)).ok_or_else(invalid)?;
        if levels & 1u16.checked_shl(u32::from(boost_record[0])).unwrap_or(0) == 0 {
            return Err(invalid());
        }
        let turbo_record = if header_len == BASE_CLOCK_HEADER_GP102 && turbo_index != u8::MAX {
            rows.get(usize::from(turbo_index))
                .filter(|row| row[0] == boost_record[0])
        } else {
            None
        };

        Ok(Self {
            records,
            boost_record,
            turbo_record,
            initial_id: 0xf - initial_level,
        })
    }

    pub fn initial_id(&self) -> u8 {
        self.initial_id
    }

    /// The performance engine indexes the enabled states in ROM order.
    pub fn highest_target(&self) -> u32 {
        self.records
            .iter()
            .filter(|record| record[0] != u8::MAX)
            .count() as u32
            - 1
    }

    pub fn state_by_id(&self, id: u8) -> Option<Pstate> {
        let level = 0xfu8.checked_sub(id)?;
        let index = self.records.iter().position(|record| record[0] == level)?;
        self.state(index as u8)
    }

    /// Index the original table, whose reserved rows still occupy a slot.
    pub fn state(&self, rom_index: u8) -> Option<Pstate> {
        let record = self.records.get(usize::from(rom_index))?;
        if record[0] == u8::MAX {
            return None;
        }
        let (nominal, min, max) = decode_bounds(record, CLOCK_DOMAINS);
        Some(Pstate {
            id: 0xf - record[0],
            clocks: core::array::from_fn(|domain| {
                let (nominal_mhz, min_mhz, max_mhz) = decode_bounds(record, domain);
                ClockBounds {
                    nominal_mhz,
                    min_mhz,
                    max_mhz,
                }
            }),
            pcie: PcieBounds { nominal, min, max },
        })
    }

    fn decode_vpstate_slot(
        record: &[u8; BASE_CLOCK_RECORD_BYTES],
        clock_slot: usize,
    ) -> Option<BoostClock> {
        if clock_slot >= BASE_CLOCK_SLOTS {
            return None;
        }
        let offset = 1 + clock_slot * BASE_CLOCK_SLOT_BYTES + 2;
        let value = u16::from_le_bytes([record[offset], record[offset + 1]]);
        (value != 0).then_some(BoostClock {
            pstate_id: 0xf - record[0],
            frequency_mhz: u32::from(value) * 4,
        })
    }

    /// Return the requested base clock in a slot of the selected boost row.
    pub fn boost_clock(&self, clock_slot: usize) -> Option<BoostClock> {
        Self::decode_vpstate_slot(self.boost_record, clock_slot)
    }

    /// Return the VBIOS factory boost clock from the GP102 VPState 2.0 boost index, when present.
    pub fn turbo_boost_clock(&self, clock_slot: usize) -> Option<BoostClock> {
        Self::decode_vpstate_slot(self.turbo_record?, clock_slot)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    #[test]
    #[ignore = "requires the board ROM and a transition descriptor log from NVIDIA's driver"]
    fn stock_board_pstate_clock_bounds() {
        let rom = std::fs::read(std::env::var_os("GP107_BOARD_ROM").unwrap()).unwrap();
        let capture =
            std::fs::read_to_string(std::env::var_os("GP107_STOCK_CLOCK_DESCRIPTORS").unwrap())
                .unwrap();
        let pstates = ClockPstates::from_rom(&rom).unwrap();
        assert_eq!(pstates.highest_target(), 3);
        let mut phases = capture.split("clock apply target=").skip(1);
        let mut next_phase = || {
            let phase = phases.next().unwrap();
            let mut words = phase
                .lines()
                .skip(1)
                .filter_map(|line| line.split_once(':'))
                .flat_map(|(_, data)| data.split_whitespace())
                .map(|word| u32::from_str_radix(word.trim_start_matches("0x"), 16).unwrap());
            let index = u8::try_from(words.next().unwrap()).unwrap();
            let _ = words.next().unwrap();
            let _ = words.next().unwrap();
            assert_eq!(words.next(), Some(0x1ff));
            let frequencies: [u32; CLOCK_DOMAINS] = core::array::from_fn(|_| words.next().unwrap());
            (index, frequencies, words.next().unwrap())
        };

        let (boot_index, boot_khz, boot_pcie) = next_phase();
        let boot = pstates.state(boot_index).unwrap();
        assert_eq!(boot.id, 8);
        assert_eq!(boot.id, pstates.initial_id());
        assert_eq!(
            boot.clocks.map(|clock| u32::from(clock.min_mhz) * 1000),
            boot_khz
        );
        assert_eq!(u32::from(boot.pcie.min), boot_pcie);

        let (active_index, active_khz, active_pcie) = next_phase();
        let active = pstates.state(active_index).unwrap();
        assert_eq!(active.id, 0);
        assert_eq!(active.clocks[0].max_mhz, 3088);
        assert_eq!(
            u32::from(active.clocks[2].nominal_mhz) * 1000,
            active_khz[2]
        );
        assert_eq!(u32::from(active.clocks[7].max_mhz) * 1000, active_khz[7]);
        assert_eq!(u32::from(active.pcie.nominal), active_pcie);

        let (reset_index, reset_khz, reset_pcie) = next_phase();
        assert_eq!(reset_index, boot_index);
        assert_eq!(
            boot.clocks.map(|clock| u32::from(clock.nominal_mhz) * 1000),
            reset_khz,
        );
        assert_eq!(u32::from(boot.pcie.nominal), reset_pcie);
        assert!(pstates.state(3).is_none());
        assert!(pstates.state(6).is_none());
        assert_eq!(
            pstates.boost_clock(0),
            Some(BoostClock {
                pstate_id: active.id,
                frequency_mhz: 2428,
            }),
        );
        assert_eq!(pstates.boost_clock(1), None);
    }

    #[test]
    fn gp102_16_byte_vpstate_header_selects_factory_boost_clock() {
        let make_rom = |header_len: u8, turbo_idx: u8, vp2_lvl: u8| {
            let mut rom = std::vec![0u8; 0x1000];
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
            rom[tok + 2..tok + 4].copy_from_slice(&0x40u16.to_le_bytes());
            rom[tok + 4..tok + 6].copy_from_slice(&0x0200u16.to_le_bytes());
            rom[0x200..0x204].copy_from_slice(&0x0300u32.to_le_bytes());
            rom[0x238..0x23c].copy_from_slice(&0x0500u32.to_le_bytes());

            // PState 5.0: P8 (lvl 7) and P0 (lvl 15), initial_level = 7.
            rom[0x300..0x30a].copy_from_slice(&[0x50, 10, 3, 2, 6, 9, 0, 7, 0, 5]);
            let mut write_pstate = |slot: usize, lvl: u8, mhz: u16| {
                let off = 0x30a + slot * PSTATE_BYTES;
                rom[off] = lvl;
                for d in 0..DOMAIN_SLOTS {
                    let co = off + PSTATE_BASE_BYTES + d * CLOCK_BYTES;
                    rom[co..co + 2].copy_from_slice(&mhz.to_le_bytes());
                    let lim = u32::from(mhz) | (u32::from(mhz) << 14);
                    rom[co + 2..co + 6].copy_from_slice(&lim.to_le_bytes());
                }
            };
            write_pstate(0, 7, 1215);
            write_pstate(1, 15, 3822);

            // VPState 2.0 at 0x500: 3 records, base=0 (2960 MHz), turbo=turbo_idx.
            let h = usize::from(header_len);
            rom[0x500..0x508].copy_from_slice(&[0x20, header_len, 1, 3, 4, 10, 0, turbo_idx]);
            for b in &mut rom[0x508..0x500 + h] {
                *b = 0xff;
            }
            let mut write_vp = |idx: usize, lvl: u8, mhz_div4: u16| {
                let off = 0x500 + h + idx * BASE_CLOCK_RECORD_BYTES;
                rom[off] = lvl;
                rom[off + 3..off + 5].copy_from_slice(&mhz_div4.to_le_bytes());
            };
            write_vp(0, 15, 2960 / 4);
            write_vp(1, 15, 2960 / 4);
            write_vp(2, vp2_lvl, 3164 / 4);
            rom
        };

        let rom102 = make_rom(0x10, 2, 15);
        let ps = ClockPstates::from_rom(&rom102).unwrap();
        assert_eq!(ps.initial_id(), 8);
        assert_eq!(ps.highest_target(), 1);
        assert_eq!(
            ps.boost_clock(0),
            Some(BoostClock {
                pstate_id: 0,
                frequency_mhz: 2960,
            })
        );
        assert_eq!(
            ps.turbo_boost_clock(0),
            Some(BoostClock {
                pstate_id: 0,
                frequency_mhz: 3164,
            })
        );

        // 18-byte GP107 header leaves turbo_boost_clock disabled.
        let rom107 = make_rom(0x12, 2, 15);
        let ps107 = ClockPstates::from_rom(&rom107).unwrap();
        assert_eq!(ps107.boost_clock(0).unwrap().frequency_mhz, 2960);
        assert_eq!(ps107.turbo_boost_clock(0), None);

        // 0xff sentinel, mismatched P-state, or out-of-range turbo index falls back to None.
        let rom_none = make_rom(0x10, 0xff, 15);
        assert_eq!(
            ClockPstates::from_rom(&rom_none)
                .unwrap()
                .turbo_boost_clock(0),
            None
        );
        let rom_mismatch = make_rom(0x10, 2, 7);
        assert_eq!(
            ClockPstates::from_rom(&rom_mismatch)
                .unwrap()
                .turbo_boost_clock(0),
            None
        );
        let rom_oob = make_rom(0x10, 9, 15);
        assert_eq!(
            ClockPstates::from_rom(&rom_oob)
                .unwrap()
                .turbo_boost_clock(0),
            None
        );
    }
}
