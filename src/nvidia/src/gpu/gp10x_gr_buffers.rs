//! Pascal GR attribute allocation arithmetic shared with context programming.

pub const BUNDLE_BYTES: u32 = 0x3000;
pub const PAGEPOOL_BYTES: u32 = 0x20000;
pub const PAGE_BYTES: usize = 0x1000;
pub const LEAF_BYTES: usize = 0x200000;

pub const fn attribute_bytes(
    alpha_max: u32,
    gfxp: u32,
    gpcs: u32,
    ppcs: u32,
    tpcs: u32,
    ppc_tpc_max: u32,
) -> u32 {
    let records = alpha_max * tpcs + gpcs * gfxp * ppcs * ppc_tpc_max;
    (records * 32).next_multiple_of(128)
}

pub const fn golden_bytes(attributes: u32) -> usize {
    ((BUNDLE_BYTES + PAGEPOOL_BYTES + attributes) as usize).next_multiple_of(PAGE_BYTES)
}

pub const fn instance_bytes(mapped_bytes: usize, virtual_base: u64) -> usize {
    let offset = (virtual_base % LEAF_BYTES as u64) as usize;
    (5 + (offset + mapped_bytes).div_ceil(LEAF_BYTES)) * PAGE_BYTES
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gp102_full_topology_exceeds_the_old_golden_allocation() {
        let ti = attribute_bytes(0xc00, 0xba8, 6, 3, 28, 2);
        assert_eq!(ti, 0x5e7400);
        assert_eq!(golden_bytes(ti), 0x60b000);
        let full = attribute_bytes(0xc00, 0xba8, 6, 3, 30, 2);
        assert_eq!(full, 0x617400);
        assert_eq!(BUNDLE_BYTES + PAGEPOOL_BYTES + full, 0x63a400);
        assert_eq!(golden_bytes(full), 0x63b000);
        assert!(golden_bytes(full) > 0x610000);
    }

    #[test]
    fn maximum_accepted_topology_fits_derived_page_tables() {
        let capacity = golden_bytes(attribute_bytes(0xc00, 0xba8, 6, 3, 30, 5));
        assert_eq!(capacity, 0xb26000);
        for gpcs in 1..=6 {
            for tpcs in gpcs..=gpcs * 5 {
                for ppc_tpc_max in 1..=5 {
                    assert!(
                        golden_bytes(attribute_bytes(0xc00, 0xba8, gpcs, 3, tpcs, ppc_tpc_max))
                            <= capacity
                    );
                }
            }
        }
        let mapped = 0x80000 + 0x2c0000 + 2 * PAGE_BYTES + capacity;
        assert_eq!(instance_bytes(mapped, 0x2000000), 13 * PAGE_BYTES);
        assert!(mapped <= 8 * LEAF_BYTES);
        assert!(mapped > 7 * LEAF_BYTES);
        assert_eq!(instance_bytes(LEAF_BYTES, 0x1000), 7 * PAGE_BYTES);
    }
}
