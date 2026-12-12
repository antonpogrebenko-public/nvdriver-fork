//! BAR1 placement of the GP10x USERD array.

const MIN_APERTURE_BYTES: u64 = 0x40_0000;
/// The USERD base register holds the address in 4 KiB pages below bit 28.
const MAX_APERTURE_BYTES: u64 = 1 << 40;
const PAGE: u64 = 0x1000;

/// FIFO post-load places the USERD array downwards at 64 KiB alignment below
/// the reserved final page of the BAR1 aperture.
pub fn bar1_address(aperture_bytes: u64, pool_bytes: u64) -> Option<u64> {
    if !aperture_bytes.is_power_of_two()
        || !(MIN_APERTURE_BYTES..=MAX_APERTURE_BYTES).contains(&aperture_bytes)
    {
        return None;
    }
    Some((aperture_bytes - PAGE).checked_sub(pool_bytes)? & !0xffff)
}

/// Entry of `virtual_address` in each of the three upper page directories,
/// root first. The root has four entries; the last one's cover 512 MiB each.
pub fn directory_entries(virtual_address: u64) -> [u64; 3] {
    [(47, 0x3), (38, 0x1ff), (29, 0x1ff)].map(|(shift, mask)| (virtual_address >> shift) & mask)
}

#[cfg(test)]
mod tests {
    use super::*;

    const POOL: u64 = 0x20_0000;

    #[test]
    fn usable_apertures_place_the_array_at_their_end() {
        assert_eq!(bar1_address(0x40_0000, POOL), Some(0x1f_0000));
        assert_eq!(bar1_address(0x1000_0000, POOL), Some(0x0fdf_0000));
        assert_eq!(bar1_address(0x2000_0000, POOL), Some(0x1fdf_0000));
    }

    #[test]
    fn a_32_gib_aperture_matches_stock_on_a_tesla_p40() {
        // [O] Read from register 0x2254 on one Tesla P40 (32 GiB BAR1) under
        // 580.178.04, idle with persistence mode on: 0x107ffdf0.
        let address = bar1_address(0x8_0000_0000, POOL).unwrap();
        assert_eq!(0x1000_0000 | (address >> 12), 0x107f_fdf0);
        assert_eq!(directory_entries(address), [0, 0, 63]);
    }

    #[test]
    fn addresses_below_512_mib_use_the_first_entries() {
        assert_eq!(directory_entries(0x1fff_ffff), [0, 0, 0]);
    }

    #[test]
    fn invalid_apertures_are_rejected() {
        assert_eq!(bar1_address(0, POOL), None);
        assert_eq!(bar1_address(0x20_0000, POOL), None);
        assert_eq!(bar1_address(0x3000_0000, POOL), None);
        assert_eq!(bar1_address(1 << 41, POOL), None);
        assert_eq!(bar1_address(0x40_0000, 0x40_0000), None);
    }
}
