//! Pascal GR attribute allocation arithmetic shared with context programming.

use super::legacy_hal::chip::ChipId;

#[macro_export]
macro_rules! gp10x_firmware_file {
    ($chip:expr, $name:literal) => {
        match $chip {
            $crate::gpu::legacy_hal::chip::ChipId::Gp102 => {
                concat!("nvidia/gp102/", $name, ".bin\0").as_bytes()
            }
            $crate::gpu::legacy_hal::chip::ChipId::Gp104 => {
                concat!("nvidia/gp104/", $name, ".bin\0").as_bytes()
            }
            $crate::gpu::legacy_hal::chip::ChipId::Gp106 => {
                concat!("nvidia/gp106/", $name, ".bin\0").as_bytes()
            }
            _ => concat!("nvidia/gp107/", $name, ".bin\0").as_bytes(),
        }
    };
}

// Per-chip graphics context parameters (Nouveau gf100_grctx_func / gf100_gr_func):
// GP107 = ctxgp107.c + gp107.c; GP104 and GP106 = ctxgp104.c + gp104.c (Nouveau drives GP106 with gp104_gr).
// GP102 = ctxgp102.c:98-125 + gp102.c:123-125 (Linux v6.8): the GP104 numbers, and the one chip here
// with the r408840 hook (ctxgp102.c:32-37), which gf100_grctx_generate_main runs right after r419a3c
// (ctxgf100.c:1423-1426).
#[derive(Clone, Copy)]
pub struct ChipGr {
    pub gpc_nr: u32,      // func->gpc_nr (max GPCs; layout stride of 0x405ba0 table)
    pub tpc_nr: u32,      // func->tpc_nr (max TPCs per GPC; stride of 0x4041c4 mask)
    pub ppc_nr: usize,    // func->ppc_nr (max PPCs per GPC)
    pub alpha: u32,       // grctx->alpha_nr
    pub alpha_max: u32,   // grctx->alpha_nr_max
    pub beta: u32,        // grctx->attrib_nr
    pub gfxp: u32,        // grctx->gfxp_nr
    pub token_limit: u32, // grctx->bundle_token_limit
    pub r408840: bool,    // grctx->r408840 present
}

pub const GP107_GR: ChipGr = ChipGr {
    gpc_nr: 2,
    tpc_nr: 3,
    ppc_nr: 1,
    alpha: 0x800,
    alpha_max: 0xc00,
    beta: 0x540,
    gfxp: 0xe94,
    token_limit: 0x300,
    r408840: false,
};
pub const GP104_GR: ChipGr = ChipGr {
    gpc_nr: 6,
    tpc_nr: 5,
    ppc_nr: 3,
    alpha: 0x800,
    alpha_max: 0xc00,
    beta: 0x320,
    gfxp: 0xba8,
    token_limit: 0x900,
    r408840: false,
};
pub const GP102_GR: ChipGr = ChipGr {
    r408840: true,
    ..GP104_GR
};

pub const fn chip_gr(chip: ChipId) -> ChipGr {
    match chip {
        ChipId::Gp102 => GP102_GR,
        ChipId::Gp104 | ChipId::Gp106 => GP104_GR,
        _ => GP107_GR,
    }
}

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
    fn interleaved_adapters_keep_their_firmware_and_gr_parameters() {
        let chips = [ChipId::Gp102, ChipId::Gp104, ChipId::Gp106, ChipId::Gp107];
        let paths = [
            b"nvidia/gp102/gr/fecs_inst.bin\0".as_slice(),
            b"nvidia/gp104/gr/fecs_inst.bin\0".as_slice(),
            b"nvidia/gp106/gr/fecs_inst.bin\0".as_slice(),
            b"nvidia/gp107/gr/fecs_inst.bin\0".as_slice(),
        ];
        for (index, chip) in chips.into_iter().enumerate() {
            let gr = chip_gr(chip);
            for other in chips {
                let _ = gp10x_firmware_file!(other, "gr/fecs_inst");
                let _ = chip_gr(other);
                assert_eq!(gp10x_firmware_file!(chip, "gr/fecs_inst"), paths[index]);
                assert_eq!(chip_gr(chip).gfxp, gr.gfxp);
                assert_eq!(chip_gr(chip).r408840, chip == ChipId::Gp102);
            }
            let (gpcs, tpcs, ppcs, beta, gfxp, tokens) = if chip == ChipId::Gp107 {
                (2, 3, 1, 0x540, 0xe94, 0x300)
            } else {
                (6, 5, 3, 0x320, 0xba8, 0x900)
            };
            assert_eq!((gr.gpc_nr, gr.tpc_nr, gr.ppc_nr), (gpcs, tpcs, ppcs));
            assert_eq!((gr.beta, gr.gfxp, gr.token_limit), (beta, gfxp, tokens));
            assert_eq!((gr.alpha, gr.alpha_max), (0x800, 0xc00));
        }
    }

    #[test]
    fn selected_gr_parameters_reproduce_measured_allocations() {
        let gp102 = chip_gr(ChipId::Gp102);
        assert_eq!(
            attribute_bytes(gp102.alpha_max, gp102.gfxp, 6, gp102.ppc_nr as u32, 28, 2),
            0x5e7400
        );
        let gp106 = chip_gr(ChipId::Gp106);
        assert_eq!(
            attribute_bytes(gp106.alpha_max, gp106.gfxp, 2, gp106.ppc_nr as u32, 10, 2)
                + BUNDLE_BYTES
                + PAGEPOOL_BYTES,
            0x22ac00
        );
    }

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
