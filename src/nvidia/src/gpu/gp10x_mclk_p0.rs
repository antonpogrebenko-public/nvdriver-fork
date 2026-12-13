//! GP102 (GTX 1080 Ti, GDDR5X, strap 0) P8 (405 MHz) <-> P0 (5508 MHz) MCLK switch.
//!
//! Evidence classes:
//! - PMU SEQ opcodes and super-surface offset (`RM_PMU_UNIT_SEQ = 0x02`,
//!   `SEQ_SURFACE_OFFSET = 0x0020_6f60`): open sources (`envytools@f102b82`
//!   `docs/nvrm/pmu/seq.rst`, `linux-nvgpu@1ae0167` `gp106/mclk_gp106.c`),
//!   verified live on `gp107-pmu.fw` in Run 3.
//! - REFMPLL / DRAMPLL frequency decode and `dramdiv4_rec_clk1` counter:
//!   `linux-nvgpu@1ae0167` `gp106/clk_gp106.c:146-225`.
//! - Host FBIO shadow bank init, 96-entry GDDR5X training pattern RAM, host
//!   pre/post FBPA writes, and headless `SEQ1..SEQ4` register scripts:
//!   **original-driver mmiotrace observation**
//!   (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt`, NVIDIA 580.178.04
//!   on GP102 `10de:1b06`, Cycle 1 lines 445633-445842, 865556-868371,
//!   873062-875620, 1044065-1050081, 1083449-1087563; cross-checked against
//!   Cycle 4 lines 3893668-4098763). No NVIDIA binary or firmware was
//!   disassembled or decompiled.

use crate::le;
use nv_rs_abi::NvStatus;

pub const SEQ_SURFACE_OFFSET: u32 = 0x0020_6f60;
pub const SEQ_MAX_BYTES: usize = 0x0020_7a00 - SEQ_SURFACE_OFFSET as usize;
pub const SEQ_MAX_WORDS: usize = SEQ_MAX_BYTES / 4;

pub const PMU_UNIT_SEQ: u8 = 0x02;
pub const FBP_COUNT: usize = 6;
/// One bit per FBP.
pub const FBP_MASK: u8 = (1 << FBP_COUNT) - 1;
pub const FBP_STRIDE: u32 = 0x4000;
pub const FBPA_050_BASE: u32 = 0x0090_0050;
pub const PATTERN_ENTRIES: usize = 96;

/// Cold-boot THERM, FBPA clock-gating (`NV_PFB_FBPA_CG`, `NV_PFB_FBPA_CG1`), and LTC init.
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:445543,445584,445593,445626-445627`).
pub const FBPA_CG_INIT: [(u32, u32); 4] = [
    (0x0002_06b8, 0x0000_0000),
    (0x009a_0000, 0x0000_0043),
    (0x009a_0280, 0x0000_0000),
    (0x0017_e3a0, 0x0000_0e8c),
];

/// Cold-boot `FBPA_PAD_CAL_CFG` (`0x9a0b00`) and `FBPA_MRS14` (`0x9a035c`) values
/// already present before the warm-reload trace began.
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:866752,874579,1044293`
/// for `0x9a0b00=0x22222206`; `:866632,874449,1044161` for `0x9a035c=0x00e00000`).
pub const PAD_CAL_CFG_STOCK: u32 = 0x2222_2206;
pub const MRS14_STOCK: u32 = 0x00e0_0000;

/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:445633-445842`).
pub const FBIO_SHADOW_BANK_INIT: [(u32, u32); 72] = [
    // Delay bank 0 (L445633-445651)
    (0x0098_4d98, 0x2222_2222),
    (0x0098_4d9c, 0x2222_2222),
    (0x0098_4da0, 0x2222_2222),
    (0x0098_4da4, 0x2222_2222),
    (0x0098_4da8, 0x2222_2222),
    (0x0098_4dac, 0x2222_2222),
    (0x0098_4d70, 0x0000_0000),
    (0x0098_4d74, 0x0000_0000),
    (0x0098_4d78, 0x0000_0000),
    (0x0098_4d7c, 0x0000_0000),
    (0x0098_4d80, 0x0000_0000),
    (0x0098_4d84, 0x0000_0000),
    (0x0098_4d88, 0x0000_0000),
    (0x0098_4d8c, 0x0000_0000),
    (0x0098_4d90, 0x0000_0000),
    (0x0098_4d94, 0x0000_0000),
    // Delay bank 1 (L445659-445689)
    (0x009a_08e0, 0x0000_0010),
    (0x0098_4d98, 0x4444_4444),
    (0x0098_4d9c, 0x4444_4444),
    (0x0098_4da0, 0x4444_4444),
    (0x0098_4da4, 0x4444_4444),
    (0x0098_4da8, 0x4444_4444),
    (0x0098_4dac, 0x4444_4444),
    (0x0098_4d70, 0x2222_2222),
    (0x0098_4d74, 0x2222_2222),
    (0x0098_4d78, 0x2222_2222),
    (0x0098_4d7c, 0x2222_2222),
    (0x0098_4d80, 0x2222_2222),
    (0x0098_4d84, 0x2222_2222),
    (0x0098_4d88, 0x2222_2222),
    (0x0098_4d8c, 0x2222_2222),
    (0x0098_4d90, 0x2222_2222),
    (0x0098_4d94, 0x2222_2222),
    (0x009a_08e0, 0x0000_0000),
    // FBIO_DELAY Bank 1 = P5 (L445702-445733)
    (0x009a_065c, 0x0000_0010),
    (0x0098_467c, 0xfff1_0000),
    (0x0098_4708, 0x0003_0002),
    (0x009a_070c, 0x0000_4d4d),
    (0x0090_06a0, 0x1010_1010),
    (0x0090_06a4, 0x1010_1010),
    (0x0090_46a0, 0x1010_1010),
    (0x0090_46a4, 0x1010_1010),
    (0x0090_86a0, 0x1010_1010),
    (0x0090_86a4, 0x1010_1010),
    (0x0090_c6a0, 0x1010_1010),
    (0x0090_c6a4, 0x1010_1010),
    (0x0091_06a0, 0x1010_1010),
    (0x0091_06a4, 0x1010_1010),
    (0x0091_46a0, 0x1010_1010),
    (0x0091_46a4, 0x1010_1010),
    (0x0098_46a8, 0x0f0f_0f0f),
    (0x0098_46ac, 0x0f0f_0f0f),
    // FBIO_DELAY Bank 2 = P0 (L445741-445772)
    (0x009a_065c, 0x0000_0020),
    (0x0098_467c, 0xffff_0000),
    (0x0098_4708, 0x0003_0550),
    (0x009a_070c, 0x0000_5353),
    (0x0090_06a0, 0x0303_0303),
    (0x0090_06a4, 0x0303_0303),
    (0x0090_46a0, 0x0303_0303),
    (0x0090_46a4, 0x0303_0303),
    (0x0090_86a0, 0x0303_0303),
    (0x0090_86a4, 0x0303_0303),
    (0x0090_c6a0, 0x0303_0303),
    (0x0090_c6a4, 0x0303_0303),
    (0x0091_06a0, 0x0303_0303),
    (0x0091_06a4, 0x0303_0303),
    (0x0091_46a0, 0x0303_0303),
    (0x0091_46a4, 0x0303_0303),
    (0x0098_46a8, 0x0303_0303),
    (0x0098_46ac, 0x0303_0303),
    // Restore bank 0 + FBIO config (L445780, L445842)
    (0x009a_065c, 0x0000_0000),
    (0x009a_0584, 0x0400_4000),
];

/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:865636-866595`).
pub const TRAINING_PATTERN_BYTES: [u8; PATTERN_ENTRIES] = [
    0x0f, 0xff, 0xff, 0x05, 0xfa, 0x05, 0x0a, 0xf0, 0xff, 0x05, 0xff, 0x00, 0x0a, 0xf0, 0xfa, 0x05,
    0xfa, 0x00, 0x0a, 0xf5, 0xf5, 0x00, 0xfa, 0x05, 0x0a, 0xfa, 0xf5, 0x05, 0xfa, 0x0a, 0x05, 0xf5,
    0xf5, 0x05, 0xfa, 0x0a, 0x0f, 0xf5, 0xfa, 0x00, 0xff, 0x0a, 0x05, 0xf0, 0xfa, 0x05, 0xfa, 0x05,
    0x0f, 0xff, 0xff, 0x05, 0xfa, 0x05, 0x0a, 0xf0, 0xff, 0x05, 0x0f, 0xf0, 0x0a, 0xf0, 0xfa, 0x05,
    0xfa, 0x00, 0x0a, 0xf5, 0xf5, 0x00, 0xfa, 0x05, 0x0a, 0xfa, 0xf5, 0x05, 0xfa, 0x0a, 0x05, 0xf5,
    0xf5, 0x05, 0xfa, 0x0a, 0x0f, 0xf5, 0xfa, 0x00, 0xff, 0x0a, 0x05, 0xf0, 0xfa, 0x05, 0xfa, 0x05,
];

/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:865616-865626`).
pub const FBPA_04XX_SAFE: [(u32, u32); 6] = [
    (0x009a_0468, 0x39c0_1005),
    (0x009a_0420, 0x0000_0142),
    (0x009a_0400, 0x0000_1707),
    (0x009a_0410, 0x3001_8707),
    (0x009a_0440, 0x2244_4f40),
    (0x009a_0444, 0x0466_001f),
];

/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:875206-875216`).
pub const FBPA_04XX_P0: [(u32, u32); 6] = [
    (0x009a_0468, 0x39c4_0040),
    (0x009a_0420, 0x0000_0143),
    (0x009a_0400, 0x0000_171f),
    (0x009a_0410, 0x3001_8507),
    (0x009a_0440, 0x22e4_ff40),
    (0x009a_0444, 0x0466_443f),
];

/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:1048617-1048627`).
pub const FBPA_04XX_P5: [(u32, u32); 6] = [
    (0x009a_0468, 0x39c2_7027),
    (0x009a_0420, 0x0000_0142),
    (0x009a_0400, 0x0000_1700),
    (0x009a_0410, 0x3001_8507),
    (0x009a_0440, 0x22e8_4f40),
    (0x009a_0444, 0x0466_883f),
];

pub const fn pattern_word_for_byte(pat_b: u8) -> u32 {
    match pat_b & 0x0f {
        0x0 => 0x0000_0000,
        0x5 => 0x5555_5555,
        0xa => 0xaaaa_aaaa,
        _ => 0xffff_ffff,
    }
}

/// Builds the 10 BAR0 register writes for GDDR5X training pattern RAM entry `index`,
/// or `None` for an index outside the `PATTERN_ENTRIES` entries.
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:865636-866595`).
pub const fn pattern_ram_writes(index: usize) -> Option<[(u32, u32); 10]> {
    if index >= PATTERN_ENTRIES {
        return None;
    }
    let idx_val = (index as u32) << 8;
    let pat_b = TRAINING_PATTERN_BYTES[index] as u32;
    let pat_w = pattern_word_for_byte(TRAINING_PATTERN_BYTES[index]);
    Some([
        (0x009a_0968, idx_val),
        (0x009a_0920, pat_b),
        (0x009a_0918, pat_w),
        (0x009a_0920, pat_b | 0x100),
        (0x009a_0918, pat_w),
        (0x009a_096c, idx_val),
        (0x009a_0924, pat_b),
        (0x009a_091c, pat_w),
        (0x009a_0924, pat_b | 0x100),
        (0x009a_091c, pat_w),
    ])
}

/// Bits of `0x900974 + fbp*0x4000` that must read 0 once GDDR5X training has passed:
/// `0x0f` for an FBP with both subpartitions, `0x0c` when its subpartition 0 is fused off.
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:875199`).
pub const fn training_status_mask(active_subp0: u8, fbp: usize) -> u32 {
    if fbp < FBP_COUNT && (active_subp0 >> fbp) & 1 != 0 {
        0x0f
    } else {
        0x0c
    }
}

/// A BAR0 sample that a read-modify-write may store back.
///
/// `gr_golden::is_pri_error` (`0xbad0xxxx` or all ones) is the same failed read
/// `read_pri_status` rejects. It is not a register value: `fbpa_050_rmw` and
/// `pad_cal_rmw` would write the error pattern back. The status is the PMU
/// path's `IO_ERROR` (`NvStatus(0xffff)`).
pub const fn checked_sample(value: u32) -> Result<u32, NvStatus> {
    if super::gr_golden::is_pri_error(value) {
        Err(NvStatus(0xffff))
    } else {
        Ok(value)
    }
}

/// Word to note when a completed read of `0x132128`, after the saved configuration
/// was written back, is not that saved word. `None` when the readback matches.
///
/// The caller notes `Some` and still publishes the frequency sample. A mismatch
/// is diagnostic and does not fail the MCLK transition.
pub const fn mclk_counter_cfg_mismatch(saved: u32, readback: u32) -> Option<u32> {
    if saved == readback {
        None
    } else {
        Some(readback)
    }
}

/// `true` when every bit of `st` selected by `training_status_mask` is clear.
///
/// A PRI-error word is `Err`, not a pass. `0xbadf1100` has `0x0f` and `0x0c`
/// clear, so `st & mask == 0` would treat a failed read as trained and the P0
/// post-writes would run. A real `0` stays a pass.
pub const fn training_passed(st: u32, mask: u32) -> Result<bool, NvStatus> {
    match checked_sample(st) {
        Ok(word) => Ok(word & mask == 0),
        Err(status) => Err(status),
    }
}

/// Updates per-FBP `0x900050 + fbp*0x4000` speed bits (`0x4400` safe/P8, `0x5000` P5/P0).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:865556-865557,875609-875610,1044065-1044066,1050070-1050071`).
pub const fn fbpa_050_rmw(current: u32, high_speed: bool) -> u32 {
    (current & 0xffff_00ff) | if high_speed { 0x0000_5000 } else { 0x0000_4400 }
}

/// Replaces the upper-16 pad calibration field of `0x9a0b08` / `0x9a0b18` (`0x3333` P0, `0x5555` P5/P8).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:866759-866760,874586-874587,1044300-1044301`).
pub const fn pad_cal_rmw(current: u32, upper16: u16) -> u32 {
    (current & 0x0000_ffff) | ((upper16 as u32) << 16)
}

pub fn build_seq_rpc(script_bytes: u32) -> [u8; 0x20] {
    let mut rpc = [0u8; 0x20];
    rpc[0] = 0x00;
    rpc[1] = PMU_UNIT_SEQ;
    rpc[2] = 0x00;
    le::set::u32(&mut rpc, 0x18, script_bytes);
    rpc
}

pub fn refmpll_khz(coeff: u32, sdm: u32) -> Option<u32> {
    let m = u64::from(coeff & 0xff);
    let n = u64::from((coeff >> 8) & 0xff);
    let pl = u64::from((coeff >> 16) & 0x3f);
    if m == 0 || pl == 0 || n == 0 {
        return None;
    }
    let fn_raw = (sdm & 0xffff) as i16 as i64;
    let num = 27_000i64.checked_mul((n as i64) * 4096 + fn_raw)?;
    let den = (m * pl * 4096) as i64;
    if num <= 0 || den <= 0 {
        return None;
    }
    u32::try_from(num / den).ok()
}

pub fn drampll_khz(ref_khz: u32, dram_coeff: u32) -> Option<u32> {
    let m = u64::from(dram_coeff & 0xff);
    let n = u64::from((dram_coeff >> 8) & 0xff);
    let pl = u64::from((dram_coeff >> 16) & 0x3f);
    if m == 0 || pl == 0 || n == 0 || ref_khz == 0 {
        return None;
    }
    let out = u64::from(ref_khz).checked_mul(n)? / (m * pl);
    u32::try_from(out).ok()
}

pub fn mclk_khz(mux_f0: u32, ref_coeff: u32, ref_sdm: u32, dram_coeff: u32) -> Option<u32> {
    let ref_khz = refmpll_khz(ref_coeff, ref_sdm)?;
    match mux_f0 & 3 {
        1 => Some(ref_khz),
        2 => drampll_khz(ref_khz, dram_coeff),
        _ => None,
    }
}

/// One live memory clock sample for telemetry, or `None` when there is none to publish:
/// a register that could not be read (`read` returned `None`, or a PRI error word), a
/// transitional mux value, an undecodable coefficient or a decode outside 200..=6500 MHz.
pub fn live_mclk_khz(mut read: impl FnMut(u32) -> Option<u32>) -> Option<u32> {
    let mut read = |reg| read(reg).filter(|&value| !super::gr_golden::is_pri_error(value));
    let mux_f0 = read(0x0013_73f0)?;
    let ref_coeff = read(0x0013_2024)?;
    let ref_sdm = read(0x0013_2034)?;
    let dram_coeff = read(0x0013_2004)?;
    mclk_khz(mux_f0, ref_coeff, ref_sdm, dram_coeff)
        .filter(|khz| (200_000..=6_500_000).contains(khz))
}

struct SeqBuilder<'a> {
    out: &'a mut [u32],
    len: usize,
    overflow: bool,
}

impl<'a> SeqBuilder<'a> {
    fn new(out: &'a mut [u32]) -> Self {
        Self {
            out,
            len: 0,
            overflow: false,
        }
    }

    fn push(&mut self, w: u32) {
        if self.len < self.out.len() {
            self.out[self.len] = w;
            self.len += 1;
        } else {
            self.overflow = true;
        }
    }

    fn fb_stop(&mut self, pause: bool) {
        self.push(0x0003_0020);
        self.push(u32::from(pause));
        self.push(0);
    }

    fn wait_ns(&mut self, ns: u32) {
        self.push(0x0002_002e);
        self.push(ns);
    }

    fn wait_ns_13(&mut self, ns: u32) {
        self.push(0x0002_0013);
        self.push(ns);
    }

    fn poll_bitmask(&mut self, reg: u32, mask: u32, val: u32, timeout_ns: u32) {
        self.push(0x0002_0000);
        self.push(val);
        self.push(0x0002_0001);
        self.push(reg);
        self.push(0x0003_0015);
        self.push(mask);
        self.push(timeout_ns);
    }

    fn poll_next_reg(&mut self, reg: u32, mask: u32, timeout_ns: u32) {
        self.push(0x0002_0001);
        self.push(reg);
        self.push(0x0003_0015);
        self.push(mask);
        self.push(timeout_ns);
    }

    fn write_list(&mut self, pairs: &[(u32, u32)]) {
        if pairs.is_empty() {
            return;
        }
        let words = 1 + 2 * pairs.len();
        self.push(((words as u32) << 16) | 0x0021);
        for &(reg, val) in pairs {
            self.push(reg);
            self.push(val);
        }
    }

    fn write_list_with_subp(
        &mut self,
        prefix: &[(u32, u32)],
        active_subp0: u8,
        subp_val: u32,
        suffix: &[(u32, u32)],
    ) {
        let mut subp_pairs = [(0u32, 0u32); 12];
        let mut n = 0usize;
        for fbp in 0..FBP_COUNT {
            let base = 0x0090_0000 + (fbp as u32) * FBP_STRIDE;
            if (active_subp0 & (1 << fbp)) != 0 {
                subp_pairs[n] = (base + 0x910, subp_val);
                n += 1;
            }
            subp_pairs[n] = (base + 0x914, subp_val);
            n += 1;
        }
        let total = prefix.len() + n + suffix.len();
        let words = 1 + 2 * total;
        self.push(((words as u32) << 16) | 0x0021);
        for &(r, v) in prefix {
            self.push(r);
            self.push(v);
        }
        for &(r, v) in &subp_pairs[..n] {
            self.push(r);
            self.push(v);
        }
        for &(r, v) in suffix {
            self.push(r);
            self.push(v);
        }
    }

    fn poll_training_status(&mut self, active_subp0: u8, timeout_ns: u32) {
        for fbp in 0..FBP_COUNT {
            let status_reg = 0x0090_0974 + (fbp as u32) * FBP_STRIDE;
            let mask = training_status_mask(active_subp0, fbp);
            if fbp == 0 {
                self.poll_bitmask(status_reg, mask, 0, timeout_ns);
            } else {
                self.poll_next_reg(status_reg, mask, timeout_ns);
            }
        }
    }

    fn exit(&mut self) {
        self.push(0x0002_0016);
        self.push(0);
    }

    fn finish(self) -> Option<usize> {
        if self.overflow || self.len > SEQ_MAX_WORDS {
            None
        } else {
            Some(self.len)
        }
    }
}

pub fn build_probe_exit(out: &mut [u32]) -> Option<usize> {
    let mut b = SeqBuilder::new(out);
    b.exit();
    b.finish()
}

pub fn build_probe_fb_stop(out: &mut [u32]) -> Option<usize> {
    let mut b = SeqBuilder::new(out);
    b.fb_stop(true);
    b.wait_ns(1_000);
    b.fb_stop(false);
    b.exit();
    b.finish()
}

/// Headless `SEQ1_init` (initial P8 405 MHz GDDR5X calibration/training).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:866797-866902`,
/// kick `L867164`, headless omits PDISP vblank preamble and `0x62c000`).
pub fn build_seq1_init_p8(active_subp0: u8, out: &mut [u32]) -> Option<usize> {
    let mut b = SeqBuilder::new(out);
    b.fb_stop(true);
    b.write_list_with_subp(
        &[(0x009a_0200, 0x028f_9002)],
        active_subp0,
        0x080c_0000,
        &[(0x009a_0210, 0x0000_0000)],
    );
    b.wait_ns(1_000);
    b.write_list(&[(0x009a_0310, 0x0000_0001)]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0200, 0x828f_9002),
        (0x009a_0314, 0x0000_0001),
        (0x009a_0200, 0x028f_9002),
        (0x009a_0090, 0x0000_0061),
        (0x009a_0090, 0xc000_007f),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0698, 0x0000_0000),
        (0x009a_069c, 0x0000_0000),
        (0x009a_0824, 0x4087_8fe7),
        (0x009a_1f38, 0x0001_3f3f),
        (0x009a_1f34, 0x0001_0000),
        (0x009a_0d34, 0x0000_0000),
        (0x009a_0824, 0xc08f_8fe7),
        (0x009a_0824, 0x4087_8fe7),
        (0x0013_73f4, 0x0001_1111),
        (0x0013_73f4, 0x0001_1110),
        (0x0013_73f4, 0x0001_1100),
        (0x0013_73f4, 0x0001_1110),
        (0x0013_73ec, 0x0001_0000),
        (0x0013_73f4, 0x0001_1111),
        (0x0013_73f4, 0x0000_1111),
        (0x009a_065c, 0x0000_0000),
        (0x009a_0698, 0x0606_0606),
        (0x009a_069c, 0x0606_0606),
        (0x009a_0694, 0x060c_060c),
        (0x009a_0824, 0x4084_8fe7),
    ]);
    b.wait_ns_13(300);
    b.write_list(&[(0x009a_08e0, 0x0000_0000), (0x009a_0090, 0x4000_007e)]);
    b.wait_ns(2_000);
    b.write_list(&[
        (0x009a_0314, 0x0000_0001),
        (0x009a_0310, 0x0000_0001),
        (0x009a_0210, 0x8000_0000),
        (0x009a_0300, 0x0000_0025),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0200, 0x828f_9002),
        (0x009a_0318, 0x0000_0001),
        (0x009a_0200, 0x028f_9002),
    ]);
    b.wait_ns(1_000);
    b.write_list_with_subp(
        &[(0x009a_0978, 0x887a_3e4f), (0x009a_0830, 0x0027_1099)],
        active_subp0,
        0x880a_0000,
        &[],
    );
    b.poll_training_status(active_subp0, 500_000);
    b.write_list(&[(0x009a_0830, 0x0127_1099), (0x009a_0830, 0x0027_1099)]);
    b.fb_stop(false);
    b.write_list(&[(0x009a_0200, 0x028f_9802)]);
    b.exit();
    b.finish()
}

/// Headless `SEQ2_P8_to_P0` (P8 405 MHz -> P0 5508 MHz GDDR5X switch).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:874638-874819`,
/// kick `L875081`, cross-checked against Cycle 4 `L3900813`; headless omits
/// PDISP vblank preamble and `0x62c000`).
/// Cold-boot `DRAMPLL_COEFF` (`0x132004`) target for P0 (5508 MHz = 275.4 MHz * 20).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:874548`).
pub const DRAMPLL_COEFF_P0: u32 = 0x0001_1401;

pub fn build_seq2_p8_to_p0(
    active_subp0: u8,
    pad_b00: u32,
    pad_b08: u32,
    pad_b18: u32,
    dram_coeff: u32,
    mrs14: u32,
    out: &mut [u32],
) -> Option<usize> {
    let b08_p0 = pad_cal_rmw(pad_b08, 0x3333);
    let b18_p0 = pad_cal_rmw(pad_b18, 0x3333);
    let mut b = SeqBuilder::new(out);
    b.fb_stop(true);
    b.write_list(&[
        (0x009a_0330, 0x0010_0014),
        (0x0000_d638, 0x0000_6000),
        (0x0000_d604, 0x0000_0001),
    ]);
    b.wait_ns(20_000);
    b.write_list_with_subp(
        &[(0x009a_0200, 0x028f_9002)],
        active_subp0,
        0x080c_0000,
        &[(0x009a_0210, 0x0000_0000)],
    );
    b.wait_ns(1_000);
    b.write_list(&[(0x009a_0310, 0x0000_0001)]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0200, 0x828f_9002),
        (0x009a_0314, 0x0000_0001),
        (0x009a_0200, 0x028f_9002),
        (0x009a_0090, 0x0000_0061),
        (0x009a_0090, 0xc000_007f),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0698, 0x0000_0000),
        (0x009a_069c, 0x0000_0000),
        (0x009a_0824, 0xf78c_8fe7),
        (0x009a_0d40, 0x0001_e020),
        (0x009a_0800, 0x0000_0000),
        (0x0013_73f0, 0x0000_0003),
        (0x009a_0830, 0x0067_9098),
        (0x0013_73f4, 0x0001_1111),
        (0x0013_73f4, 0x0001_1110),
        (0x0013_73f4, 0x0001_1100),
        (0x0013_2020, 0x2003_0000),
        (0x0013_7320, 0x0000_0000),
        (0x0013_2030, 0x1000_0001),
        (0x0013_2034, 0x0e5f_1000),
        (0x0013_2024, 0x0005_3201),
        (0x0013_202c, 0x0000_0100),
        (0x0013_2028, 0x1008_0010),
        (0x0013_2020, 0x2003_0001),
    ]);
    b.poll_bitmask(0x0013_7390, 0x0002_0000, 0x0002_0000, 64_000);
    if dram_coeff == DRAMPLL_COEFF_P0 {
        b.write_list(&[
            (0x0013_202c, 0x0000_0300),
            (0x0013_2028, 0x1004_0010),
            (0x0013_73f4, 0x0000_1100),
            (0x0013_2000, 0x9801_0000),
            (0x0013_2000, 0x9801_0001),
        ]);
    } else {
        b.write_list(&[
            (0x0013_202c, 0x0000_0300),
            (0x0013_2028, 0x1004_0010),
            (0x0013_73f4, 0x0000_1100),
            (0x0013_2000, 0x9801_0000),
            (0x0013_2004, DRAMPLL_COEFF_P0),
            (0x0013_2000, 0x9801_0001),
        ]);
    }
    b.poll_bitmask(0x0013_7390, 0x0000_0002, 0x0000_0002, 64_000);
    b.write_list(&[
        (0x0013_73f4, 0x0000_1110),
        (0x0013_73ec, 0x0003_0000),
        (0x0013_73f0, 0x0000_0002),
        (0x0013_73f4, 0x0000_1112),
        (0x0013_73f4, 0x0000_0012),
        (0x009a_0808, 0x4808_0070),
        (0x009a_0200, 0x028f_1002),
        (0x009a_0824, 0xf78c_8fe5),
        (0x009a_0808, 0x4aa8_0070),
        (0x009a_0824, 0xf78c_8f85),
        (0x009a_1f38, 0x0001_3f3f),
        (0x009a_1f34, 0x0001_0000),
        (0x009a_0d34, 0x0000_0000),
    ]);
    b.wait_ns_13(300);
    b.write_list(&[(0x009a_065c, 0x0000_0022)]);
    b.wait_ns_13(300);
    if pad_b00 != PAD_CAL_CFG_STOCK {
        b.write_list(&[(0x009a_0b00, PAD_CAL_CFG_STOCK)]);
    }
    b.write_list(&[
        (0x009a_082c, 0x0005_0000),
        (0x009a_0830, 0x0067_a098),
        (0x009a_0248, 0x1c14_4444),
        (0x009a_0290, 0x1546_9838),
        (0x009a_0294, 0x3115_c393),
        (0x009a_0298, 0x5516_0800),
        (0x009a_029c, 0x2200_314a),
        (0x009a_02a0, 0x6d83_0032),
        (0x009a_02a4, 0x7472_70b2),
        (0x009a_02a8, 0x5100_0608),
        (0x009a_02cc, 0x0a06_3400),
        (0x009a_02e8, 0x0000_0007),
        (0x009a_0200, 0x0287_1003),
        (0x009a_0614, 0x6006_6e77),
        (0x009a_0610, 0x6006_6e77),
        (0x0010_0778, 0x8200_0666),
        (0x009a_024c, 0x1c04_062b),
        (0x009a_1f30, 0x002c_1c03),
        (0x009a_0590, 0x0b02_0f08),
        (0x009a_08e0, 0x0000_0011),
        (0x009a_0390, 0x2a80_052a),
        (0x009a_0394, 0x0000_3848),
        (0x009a_0508, 0x8000_0001),
        (0x009a_082c, 0x0005_8000),
        (0x009a_0b04, 0x3333_0000),
        (0x009a_0b14, 0x3333_0000),
        (0x009a_0b08, b08_p0),
        (0x009a_0b18, b18_p0),
        (0x009a_08d0, 0x000f_000f),
        (0x009a_0090, 0x4000_007e),
    ]);

    b.wait_ns(2_000);
    b.write_list(&[
        (0x009a_0314, 0x0000_0001),
        (0x009a_0310, 0x0000_0001),
        (0x009a_0210, 0x8000_0000),
        (0x009a_0390, 0x2a80_052b),
        (0x009a_0338, 0x0030_0103),
        (0x009a_0300, 0x0000_0177),
        (0x009a_0354, 0x0080_0622),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[(0x009a_0330, 0x0010_0094)]);
    b.wait_ns_13(2_000);
    if mrs14 == MRS14_STOCK {
        b.write_list(&[
            (0x009a_0340, 0x0050_08c0),
            (0x009a_0348, 0x0070_0000),
            (0x009a_0200, 0x8287_1003),
            (0x009a_0318, 0x0000_0001),
            (0x009a_0200, 0x0287_1003),
        ]);
    } else {
        b.write_list(&[
            (0x009a_0340, 0x0050_08c0),
            (0x009a_0348, 0x0070_0000),
            (0x009a_035c, MRS14_STOCK),
            (0x009a_0200, 0x8287_1003),
            (0x009a_0318, 0x0000_0001),
            (0x009a_0200, 0x0287_1003),
        ]);
    }
    b.wait_ns(1_000);
    b.write_list_with_subp(
        &[(0x009a_0978, 0x887e_1e4f)],
        active_subp0,
        0xa40e_0000,
        &[],
    );
    b.poll_training_status(active_subp0, 500_000);
    b.wait_ns(1_000);
    b.write_list_with_subp(
        &[(0x009a_0800, 0x0000_0004)],
        active_subp0,
        0x250c_0000,
        &[],
    );
    b.fb_stop(false);
    b.write_list(&[(0x0017_e298, 0x1551_1554)]);
    b.exit();
    b.finish()
}

/// Headless `SEQ3_P0_to_P5` (P0 5508 MHz -> P5 810 MHz GDDR5X step-down).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:1044352-1044533`,
/// kick `L1044795`, cross-checked against Cycle 4 `L4064439`; headless omits
/// PDISP vblank preamble and `0x62c000`).
pub fn build_seq3_p0_to_p5(
    active_subp0: u8,
    pad_b08: u32,
    pad_b18: u32,
    out: &mut [u32],
) -> Option<usize> {
    let b08_p5 = pad_cal_rmw(pad_b08, 0x5555);
    let b18_p5 = pad_cal_rmw(pad_b18, 0x5555);
    let mut b = SeqBuilder::new(out);
    b.fb_stop(true);
    b.write_list_with_subp(
        &[],
        active_subp0,
        0x240c_0000,
        &[(0x009a_0210, 0x0000_0000)],
    );
    b.wait_ns(1_000);
    b.write_list(&[(0x009a_0310, 0x0000_0001)]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0200, 0x8287_1003),
        (0x009a_0314, 0x0000_0001),
        (0x009a_0200, 0x0287_1003),
        (0x009a_0090, 0x0000_0061),
        (0x009a_0090, 0xc000_007f),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0698, 0x0000_0000),
        (0x009a_069c, 0x0000_0000),
        (0x009a_0824, 0xf78f_8f85),
        (0x009a_1f38, 0x0001_3f3f),
        (0x009a_1f34, 0x0001_0000),
        (0x009a_0d34, 0x0000_0000),
        (0x009a_0824, 0xf78f_8fe7),
        (0x009a_0d40, 0x0001_e000),
        (0x009a_0824, 0x4087_8fe7),
        (0x009a_0808, 0x4aa0_0070),
        (0x009a_0200, 0x0287_9003),
        (0x009a_0830, 0x0167_2098),
        (0x009a_0830, 0x0067_2098),
        (0x0013_73f4, 0x0000_1112),
        (0x0013_73f4, 0x0000_1110),
        (0x0013_73f4, 0x0000_1100),
        (0x0013_2000, 0x9803_0000),
        (0x0013_2000, 0x9803_0002),
        (0x0013_2020, 0x2003_0000),
        (0x0013_7320, 0x0000_0000),
        (0x0013_2030, 0x1000_0006),
        (0x0013_2034, 0x0667_1000),
        (0x0013_2024, 0x0002_3b01),
        (0x0013_202c, 0x0000_0100),
        (0x0013_2028, 0x1008_0010),
        (0x0013_2020, 0x2003_0001),
    ]);
    b.poll_bitmask(0x0013_7390, 0x0002_0000, 0x0002_0000, 64_000);
    b.write_list(&[
        (0x0013_202c, 0x0000_0300),
        (0x0013_2028, 0x1004_0010),
        (0x0013_73f4, 0x0001_1100),
        (0x0013_73f4, 0x0001_1110),
        (0x0013_73f0, 0x0000_0001),
        (0x0013_73ec, 0x0001_0000),
        (0x0013_73f4, 0x0001_1111),
        (0x0013_73f4, 0x0000_1111),
        (0x009a_0830, 0x0027_2099),
        (0x009a_065c, 0x0000_0011),
        (0x009a_0670, 0xb408_1306),
        (0x009a_0698, 0x0000_0000),
        (0x009a_069c, 0x0000_0000),
        (0x009a_0694, 0x060c_060c),
        (0x009a_0824, 0x4084_8fe7),
    ]);
    b.wait_ns_13(300);
    b.wait_ns(10_000);
    b.write_list(&[
        (0x009a_0670, 0x3408_1306),
        (0x009a_0590, 0x0b00_0f08),
        (0x009a_082c, 0x0015_8000),
        (0x009a_0830, 0x0027_1099),
        (0x009a_0248, 0x0914_4444),
        (0x009a_0290, 0x0716_2d12),
        (0x009a_0294, 0x2411_c289),
        (0x009a_0298, 0xaa07_0411),
        (0x009a_029c, 0x2200_194a),
        (0x009a_02a0, 0xd361_8032),
        (0x009a_02a4, 0xa6b2_70a2),
        (0x009a_02a8, 0x0100_860b),
        (0x009a_02cc, 0x0a02_3900),
        (0x009a_02e8, 0x0000_0006),
        (0x009a_0200, 0x028f_9002),
        (0x009a_0614, 0x4004_4e77),
        (0x009a_0610, 0x4004_4e77),
        (0x009a_0808, 0x4aa0_0050),
        (0x0010_0778, 0x8200_0444),
        (0x009a_024c, 0x0904_062b),
        (0x009a_1f30, 0x002c_1803),
        (0x009a_08e0, 0x0000_0000),
        (0x009a_0390, 0x0000_092a),
        (0x009a_0394, 0x0000_3041),
        (0x009a_0508, 0x8000_000a),
        (0x009a_082c, 0x0015_0000),
        (0x009a_0b04, 0x5555_0000),
        (0x009a_0b14, 0x5555_0000),
        (0x009a_0b08, b08_p5),
        (0x009a_0b18, b18_p5),
        (0x009a_08d0, 0x0033_0033),
        (0x009a_0090, 0x4000_007e),
    ]);
    b.wait_ns(2_000);
    b.write_list(&[
        (0x009a_0314, 0x0000_0001),
        (0x009a_0310, 0x0000_0001),
        (0x009a_0210, 0x8000_0000),
        (0x009a_0390, 0x0000_092a),
        (0x009a_0338, 0x0030_0123),
        (0x009a_0300, 0x0000_0325),
        (0x009a_0354, 0x0080_0400),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0330, 0x0010_0030),
        (0x009a_0340, 0x0050_02c0),
        (0x009a_0348, 0x0070_0080),
        (0x0000_d638, 0x0000_3000),
        (0x0000_d604, 0x0000_0001),
    ]);
    b.wait_ns(20_000);
    b.write_list(&[
        (0x009a_0200, 0x828f_9002),
        (0x009a_0318, 0x0000_0001),
        (0x009a_0200, 0x028f_9002),
    ]);
    b.wait_ns(1_000);
    b.write_list_with_subp(
        &[(0x009a_0978, 0x887a_1e4b), (0x009a_0830, 0x0027_1099)],
        active_subp0,
        0x980a_0000,
        &[],
    );
    b.poll_training_status(active_subp0, 500_000);
    b.write_list_with_subp(
        &[(0x009a_0830, 0x0127_1099), (0x009a_0830, 0x0027_1099)],
        active_subp0,
        0x1908_0000,
        &[],
    );
    b.fb_stop(false);
    b.write_list(&[(0x009a_0200, 0x028f_9802), (0x0017_e298, 0x0000_0000)]);
    b.exit();
    b.finish()
}

/// Headless `SEQ4_P5_to_P8` (P5 810 MHz -> P8 405 MHz boot-clock restore).
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:1083752-1083877`,
/// kick `L1084139`, cross-checked against Cycle 4 `L4098763`; headless omits
/// PDISP vblank preamble and `0x62c000`).
pub fn build_seq4_p5_to_p8(active_subp0: u8, out: &mut [u32]) -> Option<usize> {
    let mut b = SeqBuilder::new(out);
    b.fb_stop(true);
    b.write_list_with_subp(
        &[(0x009a_0200, 0x028f_9002)],
        active_subp0,
        0x180c_0000,
        &[(0x009a_0210, 0x0000_0000)],
    );
    b.wait_ns(1_000);
    b.write_list(&[(0x009a_0310, 0x0000_0001)]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0200, 0x828f_9002),
        (0x009a_0314, 0x0000_0001),
        (0x009a_0200, 0x028f_9002),
        (0x009a_0090, 0x0000_0061),
        (0x009a_0090, 0xc000_007f),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0698, 0x0000_0000),
        (0x009a_069c, 0x0000_0000),
        (0x009a_0824, 0x4087_8fe7),
        (0x009a_1f38, 0x0001_3f3f),
        (0x009a_1f34, 0x0001_0000),
        (0x009a_0d34, 0x0000_0000),
        (0x009a_0824, 0xc08f_8fe7),
        (0x009a_0824, 0x4087_8fe7),
        (0x0013_73f4, 0x0001_1111),
        (0x0013_73f4, 0x0001_1110),
        (0x0013_73f4, 0x0001_1100),
        (0x0013_2020, 0x2003_0000),
        (0x0013_7320, 0x0000_0000),
        (0x0013_2024, 0x0004_3b01),
        (0x0013_202c, 0x0000_0100),
        (0x0013_2028, 0x1008_0010),
        (0x0013_2020, 0x2003_0001),
    ]);
    b.poll_bitmask(0x0013_7390, 0x0002_0000, 0x0002_0000, 64_000);
    b.write_list(&[
        (0x0013_202c, 0x0000_0300),
        (0x0013_2028, 0x1004_0010),
        (0x0013_73f4, 0x0001_1110),
        (0x0013_73ec, 0x0001_0000),
        (0x0013_73f4, 0x0001_1111),
        (0x0013_73f4, 0x0000_1111),
        (0x009a_065c, 0x0000_0000),
        (0x009a_0698, 0x0606_0606),
        (0x009a_069c, 0x0606_0606),
        (0x009a_0694, 0x060c_060c),
        (0x009a_0824, 0x4084_8fe7),
    ]);
    b.wait_ns_13(300);
    b.write_list(&[
        (0x009a_0248, 0x0514_4444),
        (0x009a_0290, 0x040c_170a),
        (0x009a_0294, 0x2411_0289),
        (0x009a_0298, 0xaa04_0311),
        (0x009a_02cc, 0x0a01_3900),
        (0x009a_0808, 0x4800_0070),
        (0x009a_024c, 0x0504_062b),
        (0x009a_08e0, 0x0000_0000),
        (0x009a_0090, 0x4000_007e),
    ]);
    b.wait_ns(2_000);
    b.write_list(&[
        (0x009a_0314, 0x0000_0001),
        (0x009a_0310, 0x0000_0001),
        (0x009a_0210, 0x8000_0000),
        (0x009a_0338, 0x0030_0023),
        (0x009a_0300, 0x0000_0025),
    ]);
    b.wait_ns(1_000);
    b.write_list(&[
        (0x009a_0340, 0x0050_0180),
        (0x009a_0200, 0x828f_9002),
        (0x009a_0318, 0x0000_0001),
        (0x009a_0200, 0x028f_9002),
    ]);
    b.wait_ns(1_000);
    b.write_list_with_subp(
        &[(0x009a_0978, 0x887a_3e4f), (0x009a_0830, 0x0027_1099)],
        active_subp0,
        0x880a_0000,
        &[],
    );
    b.poll_training_status(active_subp0, 500_000);
    b.write_list(&[(0x009a_0830, 0x0127_1099), (0x009a_0830, 0x0027_1099)]);
    b.fb_stop(false);
    b.write_list(&[(0x009a_0200, 0x028f_9802)]);
    b.exit();
    b.finish()
}

/// BAR0 mirror of the PCI configuration space (word 0 = device ID << 16 | vendor ID).
///
/// Evidence class: open sources (Linux `v6.8` Nouveau `nvkm/subdev/pci/nv40.c`
/// `nv40_pci_rd32()` = `nvkm_rd32(device, 0x088000 + addr)`, used by
/// `nvkm/subdev/pci/gp100.c` `gp100_pci_func`).
pub const PCI_CONFIG_MIRROR: u32 = 0x0008_8000;

/// PCI ID word of the GTX 1080 Ti (`10de:1b06`), the only device the scripts were observed on.
pub const PCI_ID_GTX_1080_TI: u32 = 0x1b06_10de;

/// `active_subp0` of the traced board: subpartition 0 fused off on FBP0 only (11 of 12).
/// The per-FBP `0x910`/`0x914` writes and training masks of `SEQ1..SEQ4` were observed
/// for this layout alone.
///
/// Evidence class: original-driver mmiotrace observation
/// (`reports/original-mmiotrace-gp102-mclk-p0-summary.json`).
pub const TRACED_ACTIVE_SUBP0: u8 = 0x3e;

/// Raw register values the scope guard decides on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScopeProbe {
    /// `0x000000` `NV_PMC_BOOT_0`.
    pub boot0: u32,
    /// `PCI_CONFIG_MIRROR` word 0.
    pub pci_id: u32,
    /// `0x101000`; the RAM configuration strap is bits 5:2 (Nouveau `nvkm_fb_bios_memtype()`).
    pub strap: u32,
    /// `0x022438` FBP count.
    pub fbp_count: u32,
    /// `0x021c00`; a set bit in 5:0 is an FBP whose subpartition 0 is fused off.
    pub fuse_subp0: u32,
}

impl ScopeProbe {
    /// The strap word is a failed BAR0 access (`0xbadf....`, all ones), not a strap. Its
    /// bits 5:2 can then read as 0, the one strap in scope, so the caller reports a
    /// register access failure instead of taking the answer (and does not cache it).
    pub const fn strap_read_failed(&self) -> bool {
        super::gr_golden::is_pri_error(self.strap)
    }

    /// The first of the five probe words that is a failed BAR0 access, in read order
    /// (`boot0`, `pci_id`, `strap`, `fbp_count`, `fuse_subp0`). `None` when every word
    /// is a real value, including a readable layout this scope does not support.
    pub const fn failed_word(&self) -> Option<u32> {
        if super::gr_golden::is_pri_error(self.boot0) {
            Some(self.boot0)
        } else if super::gr_golden::is_pri_error(self.pci_id) {
            Some(self.pci_id)
        } else if self.strap_read_failed() {
            Some(self.strap)
        } else if super::gr_golden::is_pri_error(self.fbp_count) {
            Some(self.fbp_count)
        } else if super::gr_golden::is_pri_error(self.fuse_subp0) {
            Some(self.fuse_subp0)
        } else {
            None
        }
    }

    /// Any probe word failed to read. That is not a board identity: the caller returns
    /// a register-access error and does not cache it.
    pub const fn read_failed(&self) -> bool {
        self.failed_word().is_some()
    }
}

/// Scope guard of the MCLK switch: `Some(active_subp0)` only for a GTX 1080 Ti
/// (`10de:1b06`, GP102, six FBPs) with RAM strap 0 and the traced subpartition layout.
///
/// The device ID is what excludes the other GP102 boards, among them the GDDR5 ones
/// (Tesla P40 `10de:1b38`): the open sources give no memory-type register to test.
/// Nouveau derives the type from the VBIOS `M0203` table indexed by the same strap
/// (`nvkm_fb_bios_memtype()`), so no positive GDDR5X register check is made here.
///
/// A failed BAR0 read of any probe word (`boot0`, `pci_id`, `strap`, `fbp_count`,
/// `fuse_subp0`: `0xbad0xxxx` or all ones) is not a layout (`read_failed`).
/// [`mclk_probe_scope`] reports that as a register-access error so it is not cached.
/// A readable fuse word is still refused when it gives any layout other than
/// `TRACED_ACTIVE_SUBP0`: the scripts for another set of fused-off subpartitions were
/// never observed. Its bits above 5 are not interpreted.
pub fn gp102_strap0_scope(probe: &ScopeProbe) -> Option<u8> {
    if probe.read_failed() {
        return None;
    }
    let chip = (probe.boot0 >> 20) & 0x1ff;
    let strap = (probe.strap & 0x3c) >> 2;
    if chip != 0x132
        || probe.pci_id != PCI_ID_GTX_1080_TI
        || strap != 0
        || probe.fbp_count != FBP_COUNT as u32
    {
        return None;
    }
    let active_subp0 = !(probe.fuse_subp0 as u8) & FBP_MASK;
    if active_subp0 != TRACED_ACTIVE_SUBP0 {
        return None;
    }
    Some(active_subp0)
}

/// Latches the fail-closed MCLK state only for a failure that follows a hardware write.
///
/// `touched` is set immediately before the first FBPA/FBIO/SEQ write of an MCLK operation.
/// A failure before that point (scope refusal, register read error, script that does not
/// fit) leaves DRAM exactly as it was, so the core clocks and the logic rail can still be
/// restored; a failure after it leaves DRAM frequency unknown and must refuse them.
pub fn settle_mclk_operation<T>(
    touched: bool,
    mclk_restore_failed: &mut bool,
    result: Result<T, NvStatus>,
) -> Result<T, NvStatus> {
    if touched && result.is_err() {
        *mclk_restore_failed = true;
    }
    result
}

/// Hardware clock, rail, and MCLK state checked to decide whether a PMU transport failure
/// left the operating point intact at boot defaults.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DefaultClockState {
    pub transport_failed: bool,
    pub clock_changed: bool,
    pub voltage_changed: bool,
    pub mclk_p0_active: bool,
    pub mclk_restore_failed: bool,
}

/// True only when the PMU transport has failed while core clocks, logic rail, and DRAM
/// all remain intact at their boot defaults.
pub const fn failed_at_default_clocks(state: DefaultClockState) -> bool {
    state.transport_failed
        && !state.clock_changed
        && !state.voltage_changed
        && !state.mclk_p0_active
        && !state.mclk_restore_failed
}

/// The parameter generation a new runtime starts from. The idle tick services
/// `gp10x_mclk_p0` when the generation differs from the one it last saw, so a mode that
/// was configured before the runtime existed (at module load, or by a write before the
/// first open) must start as "not yet seen" or it is never serviced until rewritten.
/// Mode 0 needs no service and starts as seen, which keeps the default path unchanged.
///
/// A non-zero mode is therefore serviced once by every runtime that starts under it.
pub const fn initial_mclk_gen(mode: u32, current_gen: u32) -> u32 {
    if mode == 0 {
        current_gen
    } else {
        current_gen.wrapping_sub(1)
    }
}

/// Generation a new runtime has already consumed, sampled from the live parameter.
///
/// Required order: `read_gen`, then `read_mode`. The sysfs setter stores the mode,
/// `smp_wmb`, then increments the generation, and `read_gen` issues `smp_rmb` after
/// its load. Reading the mode first can pair the old mode with the new generation,
/// so [`initial_mclk_gen`] records that write as already serviced and the idle tick
/// drops it.
pub fn sample_initial_mclk_gen(
    read_gen: impl FnOnce() -> u32,
    read_mode: impl FnOnce() -> u32,
) -> MclkGenState {
    let generation = read_gen();
    let mode = read_mode();
    MclkGenState::new(mode, generation)
}

/// Maximum retries after an initial retryable pre-write error (such as a transient
/// scope-register read failure before any hardware write or latch) when servicing a
/// `gp10x_mclk_p0` generation change. Software policy bound only (not a hardware
/// constant), kept small on the same order as `LIVE_ROLLBACK_RETRIES`.
pub const MCLK_GEN_PREWRITE_RETRIES: u8 = 2;

/// Outcome of servicing one pending `gp10x_mclk_p0` generation change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MclkGenOutcome {
    /// The generation was consumed (success, terminal refusal/latch, or retry bound reached).
    Consumed,
    /// The generation remains pending for retry on the next idle tick.
    RetryPending,
}

/// Result metadata from one `service_mclk_p0` attempt, used by [`MclkGenState::record_attempt`]
/// to decide whether to consume the generation or leave it pending for a bounded retry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MclkGenAttempt {
    pub result: Result<(), NvStatus>,
    pub touched: bool,
    pub mclk_restore_failed: bool,
    pub transport_failed: bool,
}

/// Tracks the last consumed `gp10x_mclk_p0` parameter generation and bounded retries for
/// retryable pre-write errors on a pending generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MclkGenState {
    consumed_gen: u32,
    retry_gen: u32,
    retries: u8,
}

impl MclkGenState {
    pub const fn new(initial_mode: u32, current_gen: u32) -> Self {
        let consumed_gen = initial_mclk_gen(initial_mode, current_gen);
        Self {
            consumed_gen,
            retry_gen: consumed_gen,
            retries: 0,
        }
    }

    pub const fn is_pending(&self, observed_gen: u32) -> bool {
        observed_gen != self.consumed_gen
    }

    /// Consumes `observed_gen` on success, terminal refusal/latch/write, or once
    /// `MCLK_GEN_PREWRITE_RETRIES` retries for that generation are exhausted; otherwise
    /// keeps `observed_gen` pending so the next idle tick retries it.
    pub fn record_attempt(&mut self, observed_gen: u32, attempt: MclkGenAttempt) -> MclkGenOutcome {
        if !self.is_pending(observed_gen) {
            self.retry_gen = observed_gen;
            self.retries = 0;
            return MclkGenOutcome::Consumed;
        }
        if observed_gen != self.retry_gen {
            self.retry_gen = observed_gen;
            self.retries = 0;
        }
        let retryable = match attempt.result {
            Ok(()) => false,
            Err(status) => {
                !attempt.touched
                    && !attempt.mclk_restore_failed
                    && !attempt.transport_failed
                    && status != NvStatus::NOT_SUPPORTED
                    && status != NvStatus::INVALID_ARGUMENT
                    && status != NvStatus(0x40)
            }
        };
        if retryable && self.retries < MCLK_GEN_PREWRITE_RETRIES {
            self.retries += 1;
            MclkGenOutcome::RetryPending
        } else {
            self.consumed_gen = observed_gen;
            self.retry_gen = observed_gen;
            self.retries = 0;
            MclkGenOutcome::Consumed
        }
    }
}

/// Scope answer for one probe, before the PMU path caches it.
///
/// `Ok(Some(active_subp0))` is the traced GTX 1080 Ti layout. `Ok(None)` is a
/// readable layout outside that scope (the caller caches it as unsupported).
/// `Err(NvStatus(0xffff))` is a failed BAR0 read of any of the five probe words
/// (the PMU path's `IO_ERROR`): not a layout, and not cached, so the next
/// request reads the registers again.
pub fn mclk_probe_scope(probe: &ScopeProbe) -> Result<Option<u8>, NvStatus> {
    if probe.read_failed() {
        // Same status the PMU path returns as `IO_ERROR` (`NvStatus(0xffff)`).
        return Err(NvStatus(0xffff));
    }
    Ok(gp102_strap0_scope(probe))
}

/// Turns the scope check into "switch MCLK with this `active_subp0`" or "leave MCLK alone".
///
/// `NOT_SUPPORTED` is the scope guard refusing the board: it is not a failure of the boost.
/// Any other error is a register access failure and is returned as such.
pub fn mclk_scope_decision(scope: Result<u8, NvStatus>) -> Result<Option<u8>, NvStatus> {
    match scope {
        Ok(active_subp0) => Ok(Some(active_subp0)),
        Err(status) if status == NvStatus::NOT_SUPPORTED => Ok(None),
        Err(status) => Err(status),
    }
}

pub struct RestoreFlags<'a> {
    pub mclk_restore_failed: &'a mut bool,
    pub mclk_p0_active: bool,
    pub clock_changed: &'a mut bool,
    pub voltage_changed: &'a mut bool,
    pub raised: &'a mut bool,
}

/// Fail-closed restore ordering for GP102 MCLK, core FLL clocks, and logic-rail voltage.
///
/// If a prior MCLK transition failed, returns `INVALID_STATE` without touching hardware.
/// If DRAM is at P0 and the PMU transport is already poisoned, the SEQ scripts cannot run:
/// latches `mclk_restore_failed` and returns `INVALID_STATE` likewise. With DRAM at P8 a
/// poisoned transport is not an MCLK matter and the core clock and voltage restore is
/// attempted exactly as without this module.
/// Otherwise restores MCLK first; if MCLK restore fails, latches `mclk_restore_failed`
/// and refuses to lower core clocks or logic voltage while DRAM frequency is unknown.
pub fn restore_mclk_clock_and_voltage<Ctx, RestoreMclk, RestoreClock, RestoreVoltage>(
    ctx: &mut Ctx,
    transport_failed: bool,
    flags: RestoreFlags<'_>,
    restore_mclk: RestoreMclk,
    restore_clock: RestoreClock,
    restore_voltage: RestoreVoltage,
) -> Result<(), NvStatus>
where
    RestoreMclk: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
    RestoreClock: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
    RestoreVoltage: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
{
    if *flags.mclk_restore_failed {
        return Err(NvStatus(0x40));
    }
    if transport_failed && flags.mclk_p0_active {
        *flags.mclk_restore_failed = true;
        return Err(NvStatus(0x40));
    }
    if !flags.mclk_p0_active && !*flags.voltage_changed && !*flags.clock_changed {
        return Ok(());
    }
    *flags.raised = false;
    if flags.mclk_p0_active {
        if let Err(err) = restore_mclk(ctx) {
            *flags.mclk_restore_failed = true;
            return Err(err);
        }
    }
    if *flags.voltage_changed || *flags.clock_changed {
        super::gp107_clock_transition::restore_clock_and_voltage(
            ctx,
            flags.clock_changed,
            flags.voltage_changed,
            restore_clock,
            restore_voltage,
        )
    } else {
        Ok(())
    }
}

/// P8 memory clock: REFMPLL at 405 MHz, the state the board boots in.
///
/// Evidence class: original-driver mmiotrace observation (P8 bundle `0x132024=0x00043b01`,
/// `0x132034=0x06671000`), decoded with `refmpll_khz` (`linux-nvgpu@1ae0167`
/// `gp106/clk_gp106.c`).
pub const MCLK_P8_KHZ: u32 = 405_000;

/// True only when the clock registers positively read back as "DRAM on REFMPLL at P8"
/// (within 1 %): the one state in which the boot-point logic voltage is known to be
/// enough, because it is the state the board booted in.
///
/// A failed BAR0 read (`0xbadf....` or all ones) in any word, the DRAMPLL or a
/// transitional mux value, an undecodable coefficient, P5 (810 MHz) and a decode well
/// below P8 (which no traced state produces, but a half-failed read does) all answer
/// false.
pub fn mclk_reads_p8(mux_f0: u32, ref_coeff: u32, ref_sdm: u32) -> bool {
    if [mux_f0, ref_coeff, ref_sdm]
        .iter()
        .any(|&value| super::gr_golden::is_pri_error(value))
    {
        return false;
    }
    mux_f0 & 3 == 1
        && refmpll_khz(ref_coeff, ref_sdm)
            .is_some_and(|khz| khz.abs_diff(MCLK_P8_KHZ) <= MCLK_P8_KHZ / 100)
}

/// P0 memory clock: DRAMPLL at 5508 MHz, the state SEQ2 leaves and SEQ3 was traced from.
///
/// Evidence class: original-driver mmiotrace observation (P0 bundle `0x132024=0x00053201`,
/// `0x132034=0x0e5f1000`, `0x132004=0x00011401`), decoded with `mclk_khz`.
pub const MCLK_P0_KHZ: u32 = 5_508_000;

/// True only when the clock registers positively read back as "DRAM on DRAMPLL at P0"
/// (within 1 %): the one state the P0 -> P5 script (SEQ3) was observed to start from.
///
/// A failed BAR0 read, REFMPLL (P8 or P5), a transitional mux value and an undecodable
/// coefficient all answer false.
pub fn mclk_reads_p0(mux_f0: u32, ref_coeff: u32, ref_sdm: u32, dram_coeff: u32) -> bool {
    if [mux_f0, ref_coeff, ref_sdm, dram_coeff]
        .iter()
        .any(|&value| super::gr_golden::is_pri_error(value))
    {
        return false;
    }
    mux_f0 & 3 == 2
        && mclk_khz(mux_f0, ref_coeff, ref_sdm, dram_coeff)
            .is_some_and(|khz| khz.abs_diff(MCLK_P0_KHZ) <= MCLK_P0_KHZ / 100)
}

/// How the teardown last resort for a latched MCLK failure ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TeardownOutcome {
    /// DRAM read back at P8 and the core clocks and the logic rail are at the boot point.
    Restored,
    /// The PMU transport is poisoned: neither a SEQ script nor the clock and voltage
    /// requests can run. Nothing was attempted.
    TransportPoisoned,
    /// The P0 -> P8 scripts failed again. The rail was left raised.
    MclkRestoreFailed(NvStatus),
    /// The memory clock did not read back at P8. The rail was left raised.
    MclkNotAtP8,
    /// DRAM is at P8 but the core clock or the voltage restore failed. After a failed clock
    /// restore the rail was left raised.
    CoreRestoreFailed(NvStatus),
}

impl TeardownOutcome {
    /// Value of the teardown note: outcome in bits 31:28, status in the low bits.
    pub const fn note(self) -> u32 {
        match self {
            Self::Restored => 0,
            Self::TransportPoisoned => 0x1000_0000,
            Self::MclkRestoreFailed(status) => 0x2000_0000 | (status.0 & 0x0fff_ffff),
            Self::MclkNotAtP8 => 0x3000_0000,
            Self::CoreRestoreFailed(status) => 0x4000_0000 | (status.0 & 0x0fff_ffff),
        }
    }
}

pub struct TeardownFlags<'a> {
    pub transport_failed: bool,
    /// The bookkeeping says DRAM was left at P0 by a failure that predates this teardown.
    /// The registers have the last word: see `teardown_last_resort` step 1.
    pub retry_mclk: bool,
    pub clock_changed: &'a mut bool,
    pub voltage_changed: &'a mut bool,
}

/// Last resort at teardown once `mclk_restore_failed` is latched, so the next owner of
/// the GPU does not inherit a raised rail when that can be shown to be avoidable.
///
/// Order, with every step conditional on the one before:
/// 1. `retry_mclk` (DRAM was left at P0 by an earlier failure) and the memory clock reads
///    back at P0: run the P0 -> P8 scripts once more. A failure stops here. The flag alone
///    is not enough: a restore that failed after SEQ3 leaves it set with DRAM at P5 or P8,
///    and SEQ3 was only ever observed from P0. Without a positive P0 reading no script
///    runs and step 2 decides.
/// 2. Read the memory clock back. Anything other than a positive P8 reading stops here.
/// 3. Only then lower the core clocks and the logic rail to the boot point, clocks first
///    (`gp107_clock_transition::restore_clock_and_voltage`); a failed clock restore stops
///    here.
///
/// The rail is therefore never lowered while the memory clock may be above P8 or the core
/// clocks may be above the boot point.
pub fn teardown_last_resort<Ctx, MclkAtP0, RestoreMclk, MclkAtP8, RestoreClock, RestoreVoltage>(
    ctx: &mut Ctx,
    flags: TeardownFlags<'_>,
    mclk_at_p0: MclkAtP0,
    restore_mclk: RestoreMclk,
    mclk_at_p8: MclkAtP8,
    restore_clock: RestoreClock,
    restore_voltage: RestoreVoltage,
) -> TeardownOutcome
where
    MclkAtP0: FnOnce(&mut Ctx) -> bool,
    RestoreMclk: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
    MclkAtP8: FnOnce(&mut Ctx) -> bool,
    RestoreClock: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
    RestoreVoltage: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
{
    if flags.transport_failed {
        return TeardownOutcome::TransportPoisoned;
    }
    if flags.retry_mclk && mclk_at_p0(ctx) {
        if let Err(status) = restore_mclk(ctx) {
            return TeardownOutcome::MclkRestoreFailed(status);
        }
    }
    if !mclk_at_p8(ctx) {
        return TeardownOutcome::MclkNotAtP8;
    }
    match super::gp107_clock_transition::restore_clock_and_voltage(
        ctx,
        flags.clock_changed,
        flags.voltage_changed,
        restore_clock,
        restore_voltage,
    ) {
        Ok(()) => TeardownOutcome::Restored,
        Err(status) => TeardownOutcome::CoreRestoreFailed(status),
    }
}

/// How `Session::stop` should shut down the PMU after the GP102 runtime-clock teardown tail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TeardownStop {
    /// VFE was deactivated over the healthy transport; `Session::stop` may detach cleanly.
    Detach,
    /// The transport failed or could not retire a reply, and hardware readback confirmed
    /// saved clocks, VID, and safe P8 MCLK; `Session::stop` must reset the Falcon.
    ResetOnStop,
}

/// Transport liveness observed around the GP102 teardown tail.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TransportStatus {
    pub failed: bool,
    pub unretired_reply: bool,
}

impl TransportStatus {
    pub const fn unusable(self) -> bool {
        self.failed || self.unretired_reply
    }
}

/// Finishes GP102 runtime-clock teardown after `restore` (or a `Restored` last resort).
///
/// Mirrors the GP107 stop path while requiring safe-MCLK readback alongside saved clocks
/// and VID before choosing a Falcon reset:
/// - If `restored` failed on a healthy transport, returns that error without touching VFE
///   or resetting the Falcon.
/// - If `restored` failed on an unusable transport (failed or unretired reply), skips VFE
///   and verifies saved clocks, VID, and safe P8 MCLK by readback; succeeds with
///   [`TeardownStop::ResetOnStop`] only when readback passes.
/// - If `restored` succeeded and the transport has already failed (e.g. default-clock PMU
///   death where `restore` issued no RPC), skips the poisoned VFE RPC, verifies saved
///   clocks, VID, and safe P8 MCLK by readback, and succeeds with
///   [`TeardownStop::ResetOnStop`] only when readback passes.
/// - Otherwise disables VFE. On success returns [`TeardownStop::Detach`]. On failure with
///   an unusable transport, verifies readback and returns [`TeardownStop::ResetOnStop`]
///   only when readback passes; on failure with a healthy transport, returns that error.
pub fn finish_gp102_teardown<Ctx, TransportState, DisableVfe, VerifyReadback>(
    ctx: &mut Ctx,
    restored: Result<(), NvStatus>,
    mut transport_state: TransportState,
    disable_vfe: DisableVfe,
    verify_readback: VerifyReadback,
) -> Result<TeardownStop, NvStatus>
where
    TransportState: FnMut(&Ctx) -> TransportStatus,
    DisableVfe: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
    VerifyReadback: FnOnce(&mut Ctx) -> Result<(), NvStatus>,
{
    let before = transport_state(ctx);
    if let Err(status) = restored {
        if !before.unusable() {
            return Err(status);
        }
        verify_readback(ctx)?;
        return Ok(TeardownStop::ResetOnStop);
    }
    if before.failed {
        verify_readback(ctx)?;
        return Ok(TeardownStop::ResetOnStop);
    }
    match disable_vfe(ctx) {
        Ok(()) => Ok(TeardownStop::Detach),
        Err(status) => {
            if transport_state(ctx).unusable() {
                verify_readback(ctx)?;
                Ok(TeardownStop::ResetOnStop)
            } else {
                Err(status)
            }
        }
    }
}

/// Pascal GPU diode temperature register (`gp100_temp_get`, Nouveau `gp100.c:33-42`).
pub const GP100_THERM_SENSOR_REG: u32 = 0x0002_0460;
const GP100_THERM_VALID_BIT: u32 = 0x2000_0000;
const GP100_THERM_TEMP_MASK: u32 = 0x0001_fff8;

/// VBIOS BIT P+0x50 thermal policy limits (cross-checked against traced THERM class 0x24
/// payload at `mmiotrace.txt` L778169: 0x5400=84 C, 0x5a00=90 C, 0x5b00=91 C).
pub const THERMAL_COOLDOWN_DEFAULT_C: u32 = 84;
pub const THERMAL_STEPDOWN_DEFAULT_C: u32 = 90;
pub const THERMAL_HARD_LATCH_C: u32 = 91;
/// Lowest accepted `gp10x_thermal_trip_c` test override (driver policy, not a VBIOS value).
pub const THERMAL_TRIP_OVERRIDE_MIN_C: u32 = 30;
const THERMAL_COOLDOWN_GAP_C: u32 = THERMAL_STEPDOWN_DEFAULT_C - THERMAL_COOLDOWN_DEFAULT_C;
pub const THERMAL_STEPDOWN_SAMPLES: u32 = 3;
pub const THERMAL_COOLDOWN_SAMPLES: u32 = 30;
pub const THERMAL_SAMPLE_INTERVAL_NS: u64 = 1_000_000_000;

/// Decodes `0x020460` integer temperature in degrees C (`None` on bus error, cleared valid bit,
/// or out-of-range value).
pub fn decode_gp100_temp_c(raw: u32) -> Option<u32> {
    if (raw >> 20) == 0xbad || raw == u32::MAX || (raw & GP100_THERM_VALID_BIT) == 0 {
        return None;
    }
    let temp_c = (raw & GP100_THERM_TEMP_MASK) >> 8;
    if (1..=125).contains(&temp_c) {
        Some(temp_c)
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ThermalGuardDemand {
    pub mclk_mode_set: bool,
    pub boost3_set: bool,
    pub mclk_p0_active: bool,
    pub boost3_present: bool,
    pub mclk_restore_failed: bool,
    pub p0_denied: bool,
    pub raised: bool,
    pub clock_changed: bool,
    pub voltage_changed: bool,
}

pub const fn thermal_guard_wanted(demand: ThermalGuardDemand) -> bool {
    demand.mclk_mode_set
        || demand.boost3_set
        || demand.mclk_p0_active
        || demand.boost3_present
        || demand.mclk_restore_failed
        || demand.p0_denied
        || demand.raised
        || demand.clock_changed
        || demand.voltage_changed
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThermalAction {
    None,
    StepDownMclkP8,
    HardLatch,
    CooldownCleared,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ThermalGuard {
    over_limit_streak: u32,
    cooldown_streak: u32,
    p0_denied: bool,
    latched: bool,
    retire: bool,
    /// Effective soft-trip pair the streaks were counted against.
    stepdown_c: u32,
    cooldown_c: u32,
}

impl Default for ThermalGuard {
    fn default() -> Self {
        Self::new()
    }
}

impl ThermalGuard {
    pub const fn new() -> Self {
        Self::from_persisted_latch(false)
    }

    /// Creates a guard for a new runtime, seeding the hard latch from per-GPU state that
    /// outlives runtime restarts (e.g. suspend/resume). Soft-trip, cooldown, and retirement
    /// state start fresh for the new runtime.
    pub const fn from_persisted_latch(latched: bool) -> Self {
        Self {
            over_limit_streak: 0,
            cooldown_streak: 0,
            p0_denied: latched,
            latched,
            retire: false,
            stepdown_c: THERMAL_STEPDOWN_DEFAULT_C,
            cooldown_c: THERMAL_COOLDOWN_DEFAULT_C,
        }
    }

    /// True once a trip could not be acted on and the runtime has to be stopped; see
    /// [`Self::settle`]. It stays set for the life of the guard.
    pub const fn retirement_requested(&self) -> bool {
        self.retire
    }

    /// One sample for the tick. A latched MCLK failure means the memory clock is unverified,
    /// so the soft trip counts it as possibly at P0 and the guard keeps running while the
    /// latch refuses every transition.
    pub fn sample(
        &mut self,
        temp_c: Option<u32>,
        mclk_p0_active: bool,
        mclk_latched: bool,
        trip_override_c: u32,
    ) -> ThermalAction {
        self.step(temp_c, mclk_p0_active || mclk_latched, trip_override_c)
    }

    /// Records what came of acting on `action`. A step-down or hard-latch restore that failed
    /// (or was refused by a latch or a dead transport) while the operating point is not known
    /// to be the baseline leaves the GPU above the temperature limit with nothing the tick may
    /// still do, so it requests retirement: teardown runs the readback-gated last resort.
    /// Returns whether this call made the request.
    pub fn settle(
        &mut self,
        action: ThermalAction,
        acted: Result<(), NvStatus>,
        at_baseline: bool,
    ) -> bool {
        let tripped = matches!(
            action,
            ThermalAction::StepDownMclkP8 | ThermalAction::HardLatch
        );
        if !tripped || acted.is_ok() || at_baseline || self.retire {
            return false;
        }
        self.retire = true;
        true
    }

    pub const fn is_latched(&self) -> bool {
        self.latched
    }

    pub const fn p0_denied(&self) -> bool {
        self.p0_denied || self.latched
    }

    /// Soft-trip and cooldown thresholds. An override outside
    /// `THERMAL_TRIP_OVERRIDE_MIN_C..=THERMAL_STEPDOWN_DEFAULT_C` is ignored: a lower one
    /// puts the cooldown threshold below any temperature the die reaches, so a trip would
    /// never clear, and a higher one would put the soft trip behind the 91 C hard latch.
    pub const fn thresholds(trip_override_c: u32) -> (u32, u32) {
        if trip_override_c < THERMAL_TRIP_OVERRIDE_MIN_C
            || trip_override_c > THERMAL_STEPDOWN_DEFAULT_C
        {
            (THERMAL_STEPDOWN_DEFAULT_C, THERMAL_COOLDOWN_DEFAULT_C)
        } else {
            (trip_override_c, trip_override_c - THERMAL_COOLDOWN_GAP_C)
        }
    }

    /// Evaluates one 1-second thermal sample.
    ///
    /// - `None` (invalid sensor) or `>= 91 C` on 1 sample: hard-latches until reload.
    /// - `>= stepdown_c` for 3 consecutive samples while `mclk_p0_active`: requests P0 -> P8
    ///   step-down and denies P0 until 30 consecutive samples at `<= cooldown_c`.
    ///
    /// The cooldown only lifts the denial. It does not raise the memory clock again: a boost
    /// that is still held stays at P8, and P0 returns with the next boost acquisition. A
    /// re-raise under load is a P8 -> P0 transition the stock trace does not show.
    ///
    /// When the effective `(stepdown_c, cooldown_c)` pair changes, both streaks restart.
    /// The denial and the hard latch do not.
    pub fn step(
        &mut self,
        temp_c: Option<u32>,
        mclk_p0_active: bool,
        trip_override_c: u32,
    ) -> ThermalAction {
        if self.latched {
            return ThermalAction::None;
        }
        let Some(c) = temp_c else {
            self.latched = true;
            self.p0_denied = true;
            self.over_limit_streak = 0;
            self.cooldown_streak = 0;
            return ThermalAction::HardLatch;
        };
        if c >= THERMAL_HARD_LATCH_C {
            self.latched = true;
            self.p0_denied = true;
            self.over_limit_streak = 0;
            self.cooldown_streak = 0;
            return ThermalAction::HardLatch;
        }
        let (stepdown_c, cooldown_c) = Self::thresholds(trip_override_c);
        // A streak counted against the previous pair must not finish against this one.
        if self.stepdown_c != stepdown_c || self.cooldown_c != cooldown_c {
            self.over_limit_streak = 0;
            self.cooldown_streak = 0;
            self.stepdown_c = stepdown_c;
            self.cooldown_c = cooldown_c;
        }
        if self.p0_denied {
            if c <= cooldown_c {
                self.cooldown_streak = self.cooldown_streak.saturating_add(1);
                if self.cooldown_streak >= THERMAL_COOLDOWN_SAMPLES {
                    self.p0_denied = false;
                    self.cooldown_streak = 0;
                    return ThermalAction::CooldownCleared;
                }
            } else {
                self.cooldown_streak = 0;
            }
            return ThermalAction::None;
        }
        if mclk_p0_active && c >= stepdown_c {
            self.over_limit_streak = self.over_limit_streak.saturating_add(1);
            if self.over_limit_streak >= THERMAL_STEPDOWN_SAMPLES {
                self.over_limit_streak = 0;
                self.cooldown_streak = 0;
                self.p0_denied = true;
                return ThermalAction::StepDownMclkP8;
            }
        } else {
            self.over_limit_streak = 0;
        }
        ThermalAction::None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn validate_seq_stream(words: &[u32]) {
        assert!(!words.is_empty());
        assert!(words.len() <= SEQ_MAX_WORDS);
        let mut i = 0;
        let mut saw_exit = false;
        while i < words.len() {
            let hdr = words[i];
            let opc = hdr & 0xff;
            let sz = (hdr >> 16) as usize;
            assert!(sz >= 2, "invalid SEQ instruction size {sz} at {i}");
            assert!(i + sz <= words.len(), "truncated SEQ instruction at {i}");
            if opc == 0x16 {
                assert_eq!(i + sz, words.len(), "EXIT must be last instruction");
                saw_exit = true;
            }
            i += sz;
        }
        assert!(saw_exit, "SEQ stream missing EXIT");
    }

    #[test]
    fn live_sample_needs_every_register_read_to_succeed() {
        let p8 = |reg| match reg {
            0x0013_73f0 => Some(1),
            0x0013_2024 => Some(0x0004_3b01),
            0x0013_2034 => Some(0x0667_1000),
            0x0013_2004 => Some(0x0001_1401),
            _ => None,
        };
        assert_eq!(live_mclk_khz(p8), Some(405_000));
        // A failed read of any one register yields no sample. A failed SDM read used to
        // be taken as 0 and published as 398250 kHz.
        for failed in [0x0013_73f0, 0x0013_2024, 0x0013_2034, 0x0013_2004] {
            assert_eq!(
                live_mclk_khz(|reg| if reg == failed { None } else { p8(reg) }),
                None
            );
            for word in [0xbadf_1100, u32::MAX] {
                assert_eq!(
                    live_mclk_khz(|reg| if reg == failed { Some(word) } else { p8(reg) }),
                    None,
                    "{failed:#x} {word:#x}"
                );
            }
        }
        // Transitional mux value.
        assert_eq!(
            live_mclk_khz(|reg| if reg == 0x0013_73f0 { Some(0) } else { p8(reg) }),
            None
        );
    }

    #[test]
    fn clock_decoders_match_p8_p5_p0_trace_bundles() {
        assert_eq!(
            mclk_khz(1, 0x0004_3b01, 0x0667_1000, 0x0001_1401),
            Some(405_000)
        );
        assert_eq!(
            mclk_khz(1, 0x0002_3b01, 0x0667_1000, 0x0001_1401),
            Some(810_000)
        );
        assert_eq!(
            mclk_khz(2, 0x0005_3201, 0x0e5f_1000, 0x0001_1401),
            Some(5_508_000)
        );
        assert_eq!(mclk_khz(0, 0x0004_3b01, 0x0667_1000, 0x0001_1401), None);
        assert_eq!(refmpll_khz(0, 0), None);
        assert_eq!(drampll_khz(275_400, 0), None);
    }

    #[test]
    fn rmw_helpers_preserve_unmodified_bits() {
        assert_eq!(fbpa_050_rmw(0xff00_44f9, true), 0xff00_50f9);
        assert_eq!(fbpa_050_rmw(0xff00_50fd, false), 0xff00_44fd);
        assert_eq!(pad_cal_rmw(0x5555_d4eb, 0x3333), 0x3333_d4eb);
        assert_eq!(pad_cal_rmw(0x3333_e3e3, 0x5555), 0x5555_e3e3);
    }

    #[test]
    fn mclk_counter_cfg_mismatch_notes_a_mock_readback_that_differs() {
        // Stand-in for the `0x132128` programming the diagnostic saved, and the
        // word a later read of that register returns. Both images are values the
        // counter sequence already writes.
        struct MockCfg {
            saved: u32,
            readback: u32,
        }
        let restored = MockCfg {
            saved: 0x0100_0000,
            readback: 0x0100_0000,
        };
        assert_eq!(
            mclk_counter_cfg_mismatch(restored.saved, restored.readback),
            None
        );
        // The armed measurement word is still present: the restore did not stick.
        // One flipped bit is also a mismatch; the compare is the whole word.
        let drifted = MockCfg {
            saved: 0x0100_0000,
            readback: 0x3011_6978,
        };
        assert_eq!(
            mclk_counter_cfg_mismatch(drifted.saved, drifted.readback),
            Some(drifted.readback)
        );
        assert_eq!(
            mclk_counter_cfg_mismatch(drifted.saved, drifted.saved | 1),
            Some(drifted.saved | 1)
        );
    }

    #[test]
    fn pattern_ram_writes_match_first_and_last_trace_entries() {
        let w0 = pattern_ram_writes(0).unwrap();
        assert_eq!(
            w0,
            [
                (0x009a_0968, 0x0000_0000),
                (0x009a_0920, 0x0000_000f),
                (0x009a_0918, 0xffff_ffff),
                (0x009a_0920, 0x0000_010f),
                (0x009a_0918, 0xffff_ffff),
                (0x009a_096c, 0x0000_0000),
                (0x009a_0924, 0x0000_000f),
                (0x009a_091c, 0xffff_ffff),
                (0x009a_0924, 0x0000_010f),
                (0x009a_091c, 0xffff_ffff),
            ]
        );
        let w95 = pattern_ram_writes(95).unwrap();
        assert_eq!(pattern_ram_writes(PATTERN_ENTRIES), None);
        assert_eq!(pattern_ram_writes(usize::MAX), None);
        assert_eq!(w95[0], (0x009a_0968, 0x0000_5f00));
        assert_eq!(w95[1], (0x009a_0920, 0x0000_0005));
        assert_eq!(w95[2], (0x009a_0918, 0x5555_5555));
        assert_eq!(w95[8], (0x009a_0924, 0x0000_0105));
        assert_eq!(w95[9], (0x009a_091c, 0x5555_5555));
    }

    #[test]
    fn seq_scripts_valid_and_exact_sizes_for_11_subpartitions() {
        let mut buf = [0u32; SEQ_MAX_WORDS];
        let active_subp0 = 0x3e;

        let n_exit = build_probe_exit(&mut buf).unwrap();
        validate_seq_stream(&buf[..n_exit]);
        assert_eq!(n_exit, 2);

        let n_fb = build_probe_fb_stop(&mut buf).unwrap();
        validate_seq_stream(&buf[..n_fb]);
        assert_eq!(n_fb, 10);

        let n1 = build_seq1_init_p8(active_subp0, &mut buf).unwrap();
        validate_seq_stream(&buf[..n1]);
        assert_eq!(n1, 209 - 17);

        let n2 = build_seq2_p8_to_p0(
            active_subp0,
            PAD_CAL_CFG_STOCK,
            0x5555_d4eb,
            0x5555_e4e4,
            DRAMPLL_COEFF_P0,
            MRS14_STOCK,
            &mut buf,
        )
        .unwrap();
        validate_seq_stream(&buf[..n2]);
        assert_eq!(n2, 362 - 17);
        assert!(buf[..n2]
            .windows(2)
            .any(|w| w == [0x0013_2024, 0x0005_3201]));
        assert!(buf[..n2]
            .windows(2)
            .any(|w| w == [0x0000_d638, 0x0000_6000]));
        assert!(buf[..n2]
            .windows(2)
            .any(|w| w == [0x0013_2000, 0x9801_0001]));
        assert!(buf[..n2]
            .windows(2)
            .any(|w| w == [0x009a_0b18, 0x3333_e4e4]));
        assert!(buf[..n2]
            .windows(2)
            .any(|w| w == [0x0017_e298, 0x1551_1554]));

        let n3 = build_seq3_p0_to_p5(active_subp0, 0x3333_d4ea, 0x3333_e3e3, &mut buf).unwrap();
        validate_seq_stream(&buf[..n3]);
        assert_eq!(n3, 362 - 17);
        assert!(buf[..n3]
            .windows(2)
            .any(|w| w == [0x0013_2024, 0x0002_3b01]));
        assert!(buf[..n3]
            .windows(2)
            .any(|w| w == [0x0000_d638, 0x0000_3000]));
        assert!(buf[..n3]
            .windows(2)
            .any(|w| w == [0x009a_0b18, 0x5555_e3e3]));
        assert!(buf[..n3]
            .windows(2)
            .any(|w| w == [0x0017_e298, 0x0000_0000]));

        let n4 = build_seq4_p5_to_p8(active_subp0, &mut buf).unwrap();
        validate_seq_stream(&buf[..n4]);
        assert_eq!(n4, 251 - 17);
        assert!(buf[..n4]
            .windows(2)
            .any(|w| w == [0x0013_2024, 0x0004_3b01]));
    }

    fn fnv1a_words(words: &[u32]) -> u32 {
        let mut h: u32 = 0x811c_9dc5;
        for &w in words {
            for b in w.to_le_bytes() {
                h ^= u32::from(b);
                h = h.wrapping_mul(0x0100_0193);
            }
        }
        h
    }

    #[test]
    fn seq_scripts_are_bit_identical_to_trace_cycle1() {
        let mut buf = [0u32; SEQ_MAX_WORDS];
        let active_subp0 = 0x3e;

        let n1 = build_seq1_init_p8(active_subp0, &mut buf).unwrap();
        assert_eq!(fnv1a_words(&buf[..n1]), 0x49ef_c8eb);

        let n2 = build_seq2_p8_to_p0(
            active_subp0,
            PAD_CAL_CFG_STOCK,
            0x5555_d4eb,
            0x5555_e4e4,
            DRAMPLL_COEFF_P0,
            MRS14_STOCK,
            &mut buf,
        )
        .unwrap();
        assert_eq!(fnv1a_words(&buf[..n2]), 0xe938_41ef);

        let n3 = build_seq3_p0_to_p5(active_subp0, 0x3333_d4ea, 0x3333_e3e3, &mut buf).unwrap();
        assert_eq!(fnv1a_words(&buf[..n3]), 0x7a96_6151);

        let n4 = build_seq4_p5_to_p8(active_subp0, &mut buf).unwrap();
        assert_eq!(fnv1a_words(&buf[..n4]), 0x5b59_dd08);
    }

    #[test]
    fn small_buffer_returns_none() {
        let mut tiny = [0u32; 8];
        assert!(build_seq1_init_p8(0x3e, &mut tiny).is_none());
        assert!(build_seq2_p8_to_p0(
            0x3e,
            PAD_CAL_CFG_STOCK,
            0,
            0,
            DRAMPLL_COEFF_P0,
            MRS14_STOCK,
            &mut tiny
        )
        .is_none());
        assert!(build_seq3_p0_to_p5(0x3e, 0, 0, &mut tiny).is_none());
        assert!(build_seq4_p5_to_p8(0x3e, &mut tiny).is_none());
    }

    #[test]
    fn seq2_cold_boot_programs_drampll_coeff_when_needed() {
        let mut buf = [0u32; SEQ_MAX_WORDS];
        let n_cold = build_seq2_p8_to_p0(
            0x3e,
            PAD_CAL_CFG_STOCK,
            0x5555_0000,
            0x5555_0000,
            0x0001_0801,
            MRS14_STOCK,
            &mut buf,
        )
        .unwrap();
        validate_seq_stream(&buf[..n_cold]);
        assert_eq!(n_cold, (362 - 17) + 2);
        assert!(buf[..n_cold].windows(6).any(|w| w
            == [
                0x0013_2000,
                0x9801_0000,
                0x0013_2004,
                DRAMPLL_COEFF_P0,
                0x0013_2000,
                0x9801_0001,
            ]));
    }

    #[test]
    fn seq2_cold_boot_programs_pad_cal_cfg_and_mrs14_when_needed() {
        let mut buf = [0u32; SEQ_MAX_WORDS];
        let n_cold = build_seq2_p8_to_p0(
            0x3e,
            0x0122_2206,
            0x5555_0000,
            0x5555_0000,
            0x0001_0801,
            0x00e0_0802,
            &mut buf,
        )
        .unwrap();
        validate_seq_stream(&buf[..n_cold]);
        assert_eq!(n_cold, (362 - 17) + 2 + 3 + 2);
        let pos_b00 = buf[..n_cold]
            .windows(2)
            .position(|w| w == [0x009a_0b00, PAD_CAL_CFG_STOCK])
            .expect("missing cold-boot 0x9a0b00 write");
        let pos_b04 = buf[..n_cold]
            .windows(2)
            .position(|w| w == [0x009a_0b04, 0x3333_0000])
            .expect("missing 0x9a0b04 write");
        assert!(
            pos_b00 < pos_b04,
            "0x9a0b00 must be programmed before 0x9a0b04..b18"
        );
        assert!(buf[..n_cold]
            .windows(4)
            .any(|w| w == [0x009a_0348, 0x0070_0000, 0x009a_035c, MRS14_STOCK]));
    }

    #[test]
    fn seq_rpc_encodes_unit_and_length() {
        let rpc = build_seq_rpc(1380);
        assert_eq!(rpc[0], 0x00);
        assert_eq!(rpc[1], PMU_UNIT_SEQ);
        assert_eq!(rpc[2], 0x00);
        assert_eq!(
            u32::from_le_bytes(rpc[0x18..0x1c].try_into().unwrap()),
            1380
        );
    }

    /// Synthetic in-scope probe (GP102, `10de:1b06`, strap 0, FBP0 subpartition 0 fused off).
    const IN_SCOPE: ScopeProbe = ScopeProbe {
        boot0: 0x1320_00a1,
        pci_id: PCI_ID_GTX_1080_TI,
        strap: 0x0000_0000,
        fbp_count: 6,
        fuse_subp0: 0x0000_0001,
    };

    #[test]
    fn scope_guard_accepts_only_gtx_1080_ti_strap0() {
        assert_eq!(gp102_strap0_scope(&IN_SCOPE), Some(0x3e));
        // Bits of 0x101000 outside the RAM strap do not matter.
        let other_straps = ScopeProbe {
            strap: 0xffff_ffc3,
            ..IN_SCOPE
        };
        assert_eq!(gp102_strap0_scope(&other_straps), Some(0x3e));
        for refused in [
            // Tesla P40 (GP102, GDDR5), TITAN X, TITAN Xp, Quadro P6000: same chip, other device.
            ScopeProbe {
                pci_id: 0x1b38_10de,
                ..IN_SCOPE
            },
            ScopeProbe {
                pci_id: 0x1b00_10de,
                ..IN_SCOPE
            },
            ScopeProbe {
                pci_id: 0x1b02_10de,
                ..IN_SCOPE
            },
            ScopeProbe {
                pci_id: 0x1b30_10de,
                ..IN_SCOPE
            },
            // A failed read of the configuration mirror.
            ScopeProbe {
                pci_id: 0xbadf_1100,
                ..IN_SCOPE
            },
            // GP104 and GP107 chips.
            ScopeProbe {
                boot0: 0x1340_00a1,
                ..IN_SCOPE
            },
            ScopeProbe {
                boot0: 0x1370_00a1,
                ..IN_SCOPE
            },
            // Another RAM strap.
            ScopeProbe {
                strap: 0x0000_0004,
                ..IN_SCOPE
            },
            ScopeProbe {
                fbp_count: 4,
                ..IN_SCOPE
            },
        ] {
            assert_eq!(gp102_strap0_scope(&refused), None, "{refused:x?}");
        }
    }

    #[test]
    fn a_mode_configured_before_the_runtime_starts_unserviced() {
        // Mode 0: nothing to service, the current generation counts as seen.
        assert_eq!(initial_mclk_gen(0, 0), 0);
        assert_eq!(initial_mclk_gen(0, 7), 7);
        // Modes 1..=3 set at load (generation 1) or never rewritten since (any value,
        // including the wrapping case) differ from the current generation.
        for mode in 1..=3 {
            for current in [0, 1, 7, u32::MAX] {
                assert_ne!(initial_mclk_gen(mode, current), current, "{mode} {current}");
            }
        }
        assert_eq!(initial_mclk_gen(2, 0), u32::MAX);
    }

    #[test]
    fn sample_initial_mclk_gen_reads_generation_before_mode() {
        use core::cell::Cell;
        // A sysfs write lands between the two reads: mode 0 -> 3, generation 4 -> 5.
        // Whichever read runs first observes the old value and then publishes, so the
        // second read observes the write. Generation-first keeps mode 3 pending;
        // mode-first pairs mode 0 with generation 5 and drops the write.
        let mode = Cell::new(0u32);
        let generation = Cell::new(4u32);
        let published = Cell::new(false);
        let order = Cell::new([0u8; 2]);
        let n = Cell::new(0usize);
        let note = |tag: u8| {
            let i = n.get();
            let mut seen = order.get();
            seen[i] = tag;
            order.set(seen);
            n.set(i + 1);
        };
        let publish = || {
            if !published.replace(true) {
                mode.set(3);
                generation.set(5);
            }
        };
        let state = sample_initial_mclk_gen(
            || {
                let seen = generation.get();
                note(1);
                publish();
                seen
            },
            || {
                let seen = mode.get();
                note(2);
                publish();
                seen
            },
        );
        assert_eq!(order.get(), [1, 2], "generation must be read before mode");
        assert_eq!(state, MclkGenState::new(3, 4));
        assert!(state.is_pending(generation.get()));
    }

    #[test]
    fn mclk_gen_retryable_prewrite_error_keeps_pending_up_to_bound_then_consumes() {
        let mut state = MclkGenState::new(3, 1);
        assert!(state.is_pending(1));

        let prewrite_io_err = MclkGenAttempt {
            result: Err(NvStatus(0xffff)),
            touched: false,
            mclk_restore_failed: false,
            transport_failed: false,
        };

        // Initial attempt + (MCLK_GEN_PREWRITE_RETRIES - 1) retries stay pending.
        for _ in 0..MCLK_GEN_PREWRITE_RETRIES {
            assert_eq!(
                state.record_attempt(1, prewrite_io_err),
                MclkGenOutcome::RetryPending
            );
            assert!(state.is_pending(1));
        }

        // The final retry at the bound consumes the generation so retries stay bounded.
        assert_eq!(
            state.record_attempt(1, prewrite_io_err),
            MclkGenOutcome::Consumed
        );
        assert!(!state.is_pending(1));

        // A later rewrite to a new generation gets a fresh retry budget.
        assert!(state.is_pending(2));
        assert_eq!(
            state.record_attempt(2, prewrite_io_err),
            MclkGenOutcome::RetryPending
        );
        assert!(state.is_pending(2));
        assert_eq!(
            state.record_attempt(
                2,
                MclkGenAttempt {
                    result: Ok(()),
                    touched: false,
                    mclk_restore_failed: false,
                    transport_failed: false,
                }
            ),
            MclkGenOutcome::Consumed
        );
        assert!(!state.is_pending(2));
    }

    #[test]
    fn mclk_gen_new_generation_resets_retry_budget() {
        let mut state = MclkGenState::new(0, 5);
        assert!(!state.is_pending(5));

        let prewrite_io_err = MclkGenAttempt {
            result: Err(NvStatus(0xffff)),
            touched: false,
            mclk_restore_failed: false,
            transport_failed: false,
        };

        // Exhaust all retries short of consumption on generation 6.
        for _ in 0..MCLK_GEN_PREWRITE_RETRIES {
            assert_eq!(
                state.record_attempt(6, prewrite_io_err),
                MclkGenOutcome::RetryPending
            );
        }
        // Before the final attempt on gen 6, the parameter is rewritten to gen 7:
        // gen 7 gets its own full retry budget.
        for _ in 0..MCLK_GEN_PREWRITE_RETRIES {
            assert_eq!(
                state.record_attempt(7, prewrite_io_err),
                MclkGenOutcome::RetryPending
            );
            assert!(state.is_pending(7));
        }
        assert_eq!(
            state.record_attempt(7, prewrite_io_err),
            MclkGenOutcome::Consumed
        );
        assert!(!state.is_pending(7));
    }

    #[test]
    fn mclk_gen_consumes_immediately_on_success_or_terminal_failure() {
        let cases = [
            // Success.
            MclkGenAttempt {
                result: Ok(()),
                touched: false,
                mclk_restore_failed: false,
                transport_failed: false,
            },
            // Terminal pre-write refusals: board out of scope, unknown mode, invalid state.
            MclkGenAttempt {
                result: Err(NvStatus::NOT_SUPPORTED),
                touched: false,
                mclk_restore_failed: false,
                transport_failed: false,
            },
            MclkGenAttempt {
                result: Err(NvStatus::INVALID_ARGUMENT),
                touched: false,
                mclk_restore_failed: false,
                transport_failed: false,
            },
            MclkGenAttempt {
                result: Err(NvStatus(0x40)),
                touched: false,
                mclk_restore_failed: false,
                transport_failed: false,
            },
            // Hardware was written, failure was latched, or PMU transport is poisoned.
            MclkGenAttempt {
                result: Err(NvStatus(0xffff)),
                touched: true,
                mclk_restore_failed: false,
                transport_failed: false,
            },
            MclkGenAttempt {
                result: Err(NvStatus(0xffff)),
                touched: false,
                mclk_restore_failed: true,
                transport_failed: false,
            },
            MclkGenAttempt {
                result: Err(NvStatus(0xffff)),
                touched: false,
                mclk_restore_failed: false,
                transport_failed: true,
            },
        ];

        for (idx, attempt) in cases.into_iter().enumerate() {
            let generation = (idx as u32) + 1;
            let mut state = MclkGenState::new(0, 0);
            assert!(state.is_pending(generation));
            assert_eq!(
                state.record_attempt(generation, attempt),
                MclkGenOutcome::Consumed,
                "case {idx}: {attempt:?}"
            );
            assert!(!state.is_pending(generation), "case {idx}: {attempt:?}");
        }
    }

    #[test]
    fn scope_guard_refuses_a_failed_strap_read() {
        // Bits 5:2 of these PRI error words are 0, the in-scope strap.
        for strap in [0xbadf_1100, 0xbadf_0000, 0xbad0_0200] {
            let probe = ScopeProbe { strap, ..IN_SCOPE };
            assert_eq!((strap & 0x3c) >> 2, 0);
            assert!(probe.strap_read_failed(), "{strap:#x}");
            assert_eq!(gp102_strap0_scope(&probe), None, "{strap:#x}");
        }
        let probe = ScopeProbe {
            strap: u32::MAX,
            ..IN_SCOPE
        };
        assert!(probe.strap_read_failed());
        assert_eq!(gp102_strap0_scope(&probe), None);
        // A real strap word, in scope or not, is not a read failure.
        assert!(!IN_SCOPE.strap_read_failed());
        assert!(!ScopeProbe {
            strap: IN_SCOPE.strap | 0x4,
            ..IN_SCOPE
        }
        .strap_read_failed());
    }

    #[test]
    fn probe_read_failure_is_an_error_and_unsupported_layout_is_none() {
        // `0xbad0xxxx` (including a low half that aliases an in-scope field) and all ones.
        for bad in [0xbad0_0000u32, 0xbad0_0006, 0xbad0_0200, 0xffff_ffff] {
            for probe in [
                ScopeProbe {
                    fuse_subp0: bad,
                    ..IN_SCOPE
                },
                ScopeProbe {
                    fbp_count: bad,
                    ..IN_SCOPE
                },
                ScopeProbe {
                    pci_id: bad,
                    ..IN_SCOPE
                },
                ScopeProbe {
                    boot0: bad,
                    ..IN_SCOPE
                },
                ScopeProbe {
                    strap: bad,
                    ..IN_SCOPE
                },
            ] {
                let decision = mclk_probe_scope(&probe);
                assert_eq!(decision, Err(NvStatus(0xffff)), "{probe:x?}");
                assert_ne!(decision, Ok(None), "{probe:x?}");
            }
        }
        // Readable words with an untraced layout stay a cacheable refusal.
        for probe in [
            ScopeProbe {
                pci_id: 0x1b38_10de,
                ..IN_SCOPE
            },
            ScopeProbe {
                boot0: 0x1340_00a1,
                ..IN_SCOPE
            },
            ScopeProbe {
                strap: 0x0000_0004,
                ..IN_SCOPE
            },
            ScopeProbe {
                fbp_count: 4,
                ..IN_SCOPE
            },
            ScopeProbe {
                fuse_subp0: 0,
                ..IN_SCOPE
            },
        ] {
            assert_eq!(mclk_probe_scope(&probe), Ok(None), "{probe:x?}");
        }
        assert_eq!(mclk_probe_scope(&IN_SCOPE), Ok(Some(TRACED_ACTIVE_SUBP0)));
    }

    #[test]
    fn scope_guard_refuses_unusable_subpartition_fuse_word() {
        for fuse in [0xffff_ffff, 0xbadf_5040, 0x0000_003f, 0x0000_00ff] {
            let probe = ScopeProbe {
                fuse_subp0: fuse,
                ..IN_SCOPE
            };
            assert_eq!(gp102_strap0_scope(&probe), None, "{fuse:#x}");
        }
        // Untraced layouts: all twelve subpartitions, or a different FBP fused off.
        for fuse in [0x0000_0000, 0x0000_0020, 0x0000_0002, 0x0000_0003] {
            let probe = ScopeProbe {
                fuse_subp0: fuse,
                ..IN_SCOPE
            };
            assert_eq!(gp102_strap0_scope(&probe), None, "{fuse:#x}");
        }
        // Bits above the six FBPs are not interpreted.
        let probe = ScopeProbe {
            fuse_subp0: 0x0000_0041,
            ..IN_SCOPE
        };
        assert_eq!(gp102_strap0_scope(&probe), Some(TRACED_ACTIVE_SUBP0));
    }

    #[test]
    fn p8_readback_is_positive_only_for_refmpll_at_405_mhz() {
        // P8 bundle of the trace.
        assert!(mclk_reads_p8(1, 0x0004_3b01, 0x0667_1000));
        // Other mux bits do not matter.
        assert!(mclk_reads_p8(0x0000_0101, 0x0004_3b01, 0x0667_1000));
        // P5 (810 MHz) on REFMPLL, P0 on DRAMPLL, transitional and unknown mux values.
        assert!(!mclk_reads_p8(1, 0x0002_3b01, 0x0667_1000));
        assert!(!mclk_reads_p8(2, 0x0005_3201, 0x0e5f_1000));
        assert!(!mclk_reads_p8(3, 0x0004_3b01, 0x0667_1000));
        assert!(!mclk_reads_p8(0, 0x0004_3b01, 0x0667_1000));
        // Undecodable coefficient and failed BAR0 reads.
        assert!(!mclk_reads_p8(1, 0, 0));
        assert!(!mclk_reads_p8(0xbadf_1301, 0x0004_3b01, 0x0667_1000));
        assert!(!mclk_reads_p8(1, 0xbadf_3b01, 0x0667_1000));
        assert!(!mclk_reads_p8(1, 0x0004_3b01, 0xbadf_1000));
        // All ones in one word only: the coefficient then decodes to about 430 kHz and the
        // SDM to 398248 kHz, both "at or below P8" and neither a P8 reading.
        assert!(!mclk_reads_p8(1, 0xffff_ffff, 0x0667_1000));
        assert!(!mclk_reads_p8(1, 0x0004_3b01, 0xffff_ffff));
        // A decode far below P8 is not a P8 reading either (N 29 instead of 59: about 199 MHz).
        assert!(!mclk_reads_p8(1, 0x0004_1d01, 0x0667_1000));
        // An SDM whose low word alone reads 0xffff is not a PRI error word; the window
        // refuses its 398248 kHz decode.
        assert!(!mclk_reads_p8(1, 0x0004_3b01, 0x0667_ffff));
    }

    /// Runs the teardown last resort and returns the outcome with the steps it took.
    fn teardown(
        transport_failed: bool,
        retry_mclk: bool,
        mclk: Result<(), NvStatus>,
        at_p8: bool,
        core: Result<(), NvStatus>,
        voltage: Result<(), NvStatus>,
    ) -> (TeardownOutcome, [&'static str; 5], usize, bool, bool) {
        teardown_from(
            transport_failed,
            retry_mclk,
            true,
            mclk,
            at_p8,
            core,
            voltage,
        )
    }

    /// As `teardown`, with the P0 reading that gates the script replay given explicitly.
    fn teardown_from(
        transport_failed: bool,
        retry_mclk: bool,
        at_p0: bool,
        mclk: Result<(), NvStatus>,
        at_p8: bool,
        core: Result<(), NvStatus>,
        voltage: Result<(), NvStatus>,
    ) -> (TeardownOutcome, [&'static str; 5], usize, bool, bool) {
        let mut events = [""; 5];
        let mut n = 0usize;
        let mut clock_changed = true;
        let mut voltage_changed = true;
        let outcome = teardown_last_resort(
            &mut (&mut events, &mut n),
            TeardownFlags {
                transport_failed,
                retry_mclk,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
            },
            |(ev, len)| {
                ev[**len] = "phase";
                **len += 1;
                at_p0
            },
            |(ev, len)| {
                ev[**len] = "mclk";
                **len += 1;
                mclk
            },
            |(ev, len)| {
                ev[**len] = "readback";
                **len += 1;
                at_p8
            },
            |(ev, len)| {
                ev[**len] = "core";
                **len += 1;
                core
            },
            |(ev, len)| {
                ev[**len] = "voltage";
                **len += 1;
                voltage
            },
        );
        (outcome, events, n, clock_changed, voltage_changed)
    }

    #[test]
    fn teardown_lowers_the_rail_only_after_a_positive_p8_readback() {
        let (outcome, events, n, clock_changed, voltage_changed) =
            teardown(false, true, Ok(()), true, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::Restored);
        assert_eq!(
            &events[..n],
            &["phase", "mclk", "readback", "core", "voltage"]
        );
        assert!(!clock_changed && !voltage_changed);

        // DRAM was never taken to P0: no script, but the readback still decides.
        let (outcome, events, n, ..) = teardown(false, false, Ok(()), true, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::Restored);
        assert_eq!(&events[..n], &["readback", "core", "voltage"]);
    }

    #[test]
    fn teardown_leaves_the_rail_raised_when_mclk_is_not_shown_at_p8() {
        // The scripts fail again: no readback, no core, no voltage.
        let (outcome, events, n, clock_changed, voltage_changed) =
            teardown(false, true, Err(NvStatus(0x65)), true, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::MclkRestoreFailed(NvStatus(0x65)));
        assert_eq!(&events[..n], &["phase", "mclk"]);
        assert!(clock_changed && voltage_changed);

        // The scripts report success but the clock does not read back at P8.
        let (outcome, events, n, clock_changed, voltage_changed) =
            teardown(false, true, Ok(()), false, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::MclkNotAtP8);
        assert_eq!(&events[..n], &["phase", "mclk", "readback"]);
        assert!(clock_changed && voltage_changed);

        // A poisoned transport can run neither the scripts nor the voltage request.
        let (outcome, _, n, clock_changed, voltage_changed) =
            teardown(true, true, Ok(()), true, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::TransportPoisoned);
        assert_eq!(n, 0);
        assert!(clock_changed && voltage_changed);
    }

    #[test]
    fn teardown_replays_the_scripts_only_from_a_positive_p0_readback() {
        // A restore that failed after SEQ3 left the flag set with DRAM already at P8: no
        // script runs and the P8 readback lets the rail down.
        let (outcome, events, n, clock_changed, voltage_changed) =
            teardown_from(false, true, false, Ok(()), true, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::Restored);
        assert_eq!(&events[..n], &["phase", "readback", "core", "voltage"]);
        assert!(!clock_changed && !voltage_changed);

        // The same failure with DRAM at P5 (or unreadable): no script, and the rail stays.
        let (outcome, events, n, clock_changed, voltage_changed) =
            teardown_from(false, true, false, Ok(()), false, Ok(()), Ok(()));
        assert_eq!(outcome, TeardownOutcome::MclkNotAtP8);
        assert_eq!(&events[..n], &["phase", "readback"]);
        assert!(clock_changed && voltage_changed);
    }

    #[test]
    fn p0_readback_is_positive_only_for_drampll_at_5508_mhz() {
        // P0 bundle of the trace.
        assert!(mclk_reads_p0(2, 0x0005_3201, 0x0e5f_1000, 0x0001_1401));
        // P8 and P5 on REFMPLL, and transitional or unset mux values.
        assert!(!mclk_reads_p0(1, 0x0004_3b01, 0x0667_1000, 0x0001_1401));
        assert!(!mclk_reads_p0(1, 0x0002_3b01, 0x0667_1000, 0x0001_1401));
        assert!(!mclk_reads_p0(3, 0x0005_3201, 0x0e5f_1000, 0x0001_1401));
        assert!(!mclk_reads_p0(0, 0x0005_3201, 0x0e5f_1000, 0x0001_1401));
        // DRAMPLL selected but not at the P0 frequency (N halved), or undecodable.
        assert!(!mclk_reads_p0(2, 0x0005_3201, 0x0e5f_1000, 0x0001_0a01));
        assert!(!mclk_reads_p0(2, 0x0005_3201, 0x0e5f_1000, 0));
        // Failed BAR0 reads in any of the four words.
        assert!(!mclk_reads_p0(
            0xbadf_1302,
            0x0005_3201,
            0x0e5f_1000,
            0x0001_1401
        ));
        assert!(!mclk_reads_p0(2, 0xbadf_3201, 0x0e5f_1000, 0x0001_1401));
        assert!(!mclk_reads_p0(2, 0x0005_3201, 0xffff_ffff, 0x0001_1401));
        assert!(!mclk_reads_p0(2, 0x0005_3201, 0x0e5f_1000, 0xffff_ffff));
    }

    #[test]
    fn teardown_reports_a_core_restore_failure_and_leaves_the_rail_raised() {
        // The baseline clocks were not confirmed, so the rail must not be lowered under them.
        let (outcome, events, n, clock_changed, voltage_changed) =
            teardown(false, false, Ok(()), true, Err(NvStatus(0x40)), Ok(()));
        assert_eq!(outcome, TeardownOutcome::CoreRestoreFailed(NvStatus(0x40)));
        assert_eq!(&events[..n], &["readback", "core"]);
        assert!(clock_changed && voltage_changed);
    }

    #[test]
    fn teardown_notes_are_distinct_per_outcome() {
        assert_eq!(TeardownOutcome::Restored.note(), 0);
        assert_eq!(TeardownOutcome::TransportPoisoned.note(), 0x1000_0000);
        assert_eq!(
            TeardownOutcome::MclkRestoreFailed(NvStatus(0x65)).note(),
            0x2000_0065
        );
        assert_eq!(TeardownOutcome::MclkNotAtP8.note(), 0x3000_0000);
        assert_eq!(
            TeardownOutcome::CoreRestoreFailed(NvStatus(0x40)).note(),
            0x4000_0040
        );
    }

    #[test]
    fn training_status_mask_follows_active_subpartitions() {
        for fbp in 0..FBP_COUNT {
            let expected = if fbp == 0 { 0x0c } else { 0x0f };
            assert_eq!(training_status_mask(0x3e, fbp), expected);
            assert_eq!(training_status_mask(0x3f, fbp), 0x0f);
            assert_eq!(training_status_mask(0x00, fbp), 0x0c);
        }
        // Out of range FBP indexes neither shift out of range nor claim a subpartition.
        assert_eq!(training_status_mask(0xff, FBP_COUNT), 0x0c);
        assert_eq!(training_status_mask(0xff, usize::MAX), 0x0c);
    }

    #[test]
    fn training_passed_rejects_pri_errors_and_keeps_a_real_zero() {
        // `0xbadf1100 & 0x0f == 0` and `& 0x0c == 0`: a mask test alone accepts it.
        for mask in [0x0f, 0x0c] {
            assert_eq!(
                training_passed(0xbadf_1100, mask),
                Err(NvStatus(0xffff)),
                "{mask:#x}"
            );
            assert_eq!(
                training_passed(0xffff_ffff, mask),
                Err(NvStatus(0xffff)),
                "{mask:#x}"
            );
            assert_eq!(training_passed(0, mask), Ok(true), "{mask:#x}");
            assert_eq!(training_passed(0x4, mask), Ok(false), "{mask:#x}");
        }
    }

    #[test]
    fn checked_sample_rejects_pri_error_rmw_inputs() {
        for word in [0xbadf_1100, 0xffff_ffff] {
            assert_eq!(checked_sample(word), Err(NvStatus(0xffff)), "{word:#x}");
        }
        // Traced FBPA `0x900050` and pad-cal samples, plus a real zero.
        for word in [0xff00_44f9, 0xff00_50fd, 0x5555_d4eb, 0x3333_e3e3, 0] {
            assert_eq!(checked_sample(word), Ok(word), "{word:#x}");
        }
    }

    #[test]
    fn scope_refusal_skips_mclk_and_other_errors_propagate() {
        assert_eq!(mclk_scope_decision(Ok(0x3e)), Ok(Some(0x3e)));
        assert_eq!(mclk_scope_decision(Err(NvStatus::NOT_SUPPORTED)), Ok(None));
        assert_eq!(
            mclk_scope_decision(Err(NvStatus(0x40))),
            Err(NvStatus(0x40))
        );
    }

    #[test]
    fn untouched_failure_does_not_latch_and_touched_failure_does() {
        let mut failed = false;
        assert_eq!(
            settle_mclk_operation::<()>(false, &mut failed, Err(NvStatus::NOT_SUPPORTED)),
            Err(NvStatus::NOT_SUPPORTED)
        );
        assert!(!failed);
        assert_eq!(settle_mclk_operation(true, &mut failed, Ok(7)), Ok(7));
        assert!(!failed);
        assert_eq!(
            settle_mclk_operation::<()>(true, &mut failed, Err(NvStatus(0x65))),
            Err(NvStatus(0x65))
        );
        assert!(failed);
        // The latch is sticky: a later success or untouched failure does not clear it.
        assert_eq!(settle_mclk_operation(false, &mut failed, Ok(())), Ok(()));
        assert!(failed);
    }

    #[test]
    fn failed_at_default_clocks_stays_false_when_mclk_latched_or_active() {
        // Read-only PMU transport failure at boot defaults disables runtime clock control.
        let base = DefaultClockState {
            transport_failed: true,
            ..DefaultClockState::default()
        };
        assert!(failed_at_default_clocks(base));
        assert!(!failed_at_default_clocks(DefaultClockState {
            transport_failed: false,
            ..base
        }));
        assert!(!failed_at_default_clocks(DefaultClockState {
            clock_changed: true,
            ..base
        }));
        assert!(!failed_at_default_clocks(DefaultClockState {
            voltage_changed: true,
            ..base
        }));

        // Failed mode-2 probe: touched hardware, transport failed, core clock/voltage untouched,
        // MCLK latched. Must return false so the caller keeps clock_available=true and the 1 Hz
        // tick armed.
        let mut mclk_restore_failed = false;
        let _ = settle_mclk_operation::<()>(true, &mut mclk_restore_failed, Err(NvStatus(0x65)));
        assert!(mclk_restore_failed);
        assert!(!failed_at_default_clocks(DefaultClockState {
            mclk_restore_failed,
            ..base
        }));

        // Active P0 memory clock is also not at default clocks.
        assert!(!failed_at_default_clocks(DefaultClockState {
            mclk_p0_active: true,
            ..base
        }));

        // A successful mode-2 probe leaves DRAM at P8 unlatched; a later read-only transport
        // failure is still at default clocks.
        let mut clean_latch = false;
        assert_eq!(
            settle_mclk_operation(true, &mut clean_latch, Ok(())),
            Ok(())
        );
        assert!(!clean_latch);
        assert!(failed_at_default_clocks(DefaultClockState {
            mclk_restore_failed: clean_latch,
            ..base
        }));
    }

    /// The boost path: scope refusal before the rail moves, then a restore that must run.
    #[test]
    fn refused_board_keeps_core_and_voltage_restorable() {
        let mut failed = false;
        let scope = mclk_scope_decision(Err(NvStatus::NOT_SUPPORTED));
        assert_eq!(scope, Ok(None));
        let mut clock_changed = true;
        let mut voltage_changed = true;
        let mut raised = true;
        let mut calls = 0u32;
        let res = restore_mclk_clock_and_voltage(
            &mut calls,
            false,
            RestoreFlags {
                mclk_restore_failed: &mut failed,
                mclk_p0_active: false,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |_| Err(NvStatus(0x65)),
            |calls| {
                *calls += 1;
                Ok(())
            },
            |calls| {
                *calls += 1;
                Ok(())
            },
        );
        assert_eq!(res, Ok(()));
        assert_eq!(calls, 2);
        assert!(!failed && !clock_changed && !voltage_changed && !raised);
    }

    #[test]
    fn restore_fail_closed_latches_and_skips_core_and_voltage() {
        let mut events = [""; 8];
        let mut n = 0usize;
        let mut failed = false;
        let mut clock_changed = true;
        let mut voltage_changed = true;
        let mut raised = true;

        let res = restore_mclk_clock_and_voltage(
            &mut (&mut events, &mut n),
            false,
            RestoreFlags {
                mclk_restore_failed: &mut failed,
                mclk_p0_active: true,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |(ev, len)| {
                ev[**len] = "mclk";
                **len += 1;
                Err(NvStatus(0x65))
            },
            |(ev, len)| {
                ev[**len] = "core";
                **len += 1;
                Ok(())
            },
            |(ev, len)| {
                ev[**len] = "voltage";
                **len += 1;
                Ok(())
            },
        );
        assert_eq!(res, Err(NvStatus(0x65)));
        assert!(failed);
        assert!(clock_changed && voltage_changed);
        assert_eq!(&events[..n], &["mclk"]);

        for _ in 0..3 {
            let replay = restore_mclk_clock_and_voltage(
                &mut (&mut events, &mut n),
                false,
                RestoreFlags {
                    mclk_restore_failed: &mut failed,
                    mclk_p0_active: true,
                    clock_changed: &mut clock_changed,
                    voltage_changed: &mut voltage_changed,
                    raised: &mut raised,
                },
                |(ev, len)| {
                    ev[**len] = "mclk";
                    **len += 1;
                    Ok(())
                },
                |(ev, len)| {
                    ev[**len] = "core";
                    **len += 1;
                    Ok(())
                },
                |(ev, len)| {
                    ev[**len] = "voltage";
                    **len += 1;
                    Ok(())
                },
            );
            assert_eq!(replay, Err(NvStatus(0x40)));
        }
        assert_eq!(&events[..n], &["mclk"]);
    }

    #[test]
    fn restore_refuses_when_transport_poisoned() {
        let mut touched = false;
        let mut failed = false;
        let mut clock_changed = true;
        let mut voltage_changed = true;
        let mut raised = true;
        let res = restore_mclk_clock_and_voltage(
            &mut touched,
            true,
            RestoreFlags {
                mclk_restore_failed: &mut failed,
                mclk_p0_active: true,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |t| {
                *t = true;
                Ok(())
            },
            |t| {
                *t = true;
                Ok(())
            },
            |t| {
                *t = true;
                Ok(())
            },
        );
        assert_eq!(res, Err(NvStatus(0x40)));
        assert!(failed);
        assert!(!touched);
    }

    /// With DRAM at P8 a poisoned transport must not latch or pre-empt the restore attempts.
    #[test]
    fn poisoned_transport_with_mclk_at_p8_keeps_the_plain_restore() {
        let mut failed = false;
        let mut raised = true;
        let mut calls = 0u32;

        let mut clock_changed = false;
        let mut voltage_changed = false;
        let idle = restore_mclk_clock_and_voltage(
            &mut calls,
            true,
            RestoreFlags {
                mclk_restore_failed: &mut failed,
                mclk_p0_active: false,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |_| Err(NvStatus(0x65)),
            |_| Err(NvStatus(0x65)),
            |_| Err(NvStatus(0x65)),
        );
        assert_eq!(idle, Ok(()));
        assert!(!failed && raised);

        clock_changed = true;
        voltage_changed = true;
        let res = restore_mclk_clock_and_voltage(
            &mut calls,
            true,
            RestoreFlags {
                mclk_restore_failed: &mut failed,
                mclk_p0_active: false,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |_| Ok(()),
            |calls| {
                *calls += 1;
                Err(NvStatus(0x40))
            },
            |calls| {
                *calls += 1;
                Err(NvStatus(0x40))
            },
        );
        assert_eq!(res, Err(NvStatus(0x40)));
        // The failed clock restore stops the restore before the rail.
        assert_eq!(calls, 1);
        assert!(!failed && !raised && clock_changed && voltage_changed);
    }

    #[test]
    fn restore_success_orders_mclk_core_then_voltage() {
        let mut events = [""; 4];
        let mut n = 0usize;
        let mut failed = false;
        let mut clock_changed = true;
        let mut voltage_changed = true;
        let mut raised = true;
        let res = restore_mclk_clock_and_voltage(
            &mut (&mut events, &mut n),
            false,
            RestoreFlags {
                mclk_restore_failed: &mut failed,
                mclk_p0_active: true,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |(ev, len)| {
                ev[**len] = "mclk";
                **len += 1;
                Ok(())
            },
            |(ev, len)| {
                ev[**len] = "core";
                **len += 1;
                Ok(())
            },
            |(ev, len)| {
                ev[**len] = "voltage";
                **len += 1;
                Ok(())
            },
        );
        assert_eq!(res, Ok(()));
        assert!(!failed && !clock_changed && !voltage_changed && !raised);
        assert_eq!(&events[..n], &["mclk", "core", "voltage"]);
    }

    #[test]
    fn gp102_teardown_resets_falcon_after_default_clock_pmu_death_when_readback_passes() {
        let mut mclk_restore_failed = false;
        let mut clock_changed = false;
        let mut voltage_changed = false;
        let mut raised = false;
        assert!(failed_at_default_clocks(DefaultClockState {
            transport_failed: true,
            clock_changed,
            voltage_changed,
            mclk_p0_active: false,
            mclk_restore_failed,
        }));

        // Default-clock PMU death: restore succeeds without issuing any PMU request.
        let mut restore_calls = 0u32;
        let restored = restore_mclk_clock_and_voltage(
            &mut restore_calls,
            true,
            RestoreFlags {
                mclk_restore_failed: &mut mclk_restore_failed,
                mclk_p0_active: false,
                clock_changed: &mut clock_changed,
                voltage_changed: &mut voltage_changed,
                raised: &mut raised,
            },
            |c| {
                *c += 1;
                Err(NvStatus(0x40))
            },
            |c| {
                *c += 1;
                Err(NvStatus(0x40))
            },
            |c| {
                *c += 1;
                Err(NvStatus(0x40))
            },
        );
        assert_eq!(restored, Ok(()));
        assert_eq!(restore_calls, 0);
        assert!(!mclk_restore_failed);

        // Passing readback (clocks, VID, safe P8 MCLK) reaches ResetOnStop without calling
        // set_vfe_active(false) on the poisoned FBQ.
        let mut events = [""; 4];
        let mut n = 0usize;
        let mut status = TransportStatus {
            failed: true,
            unretired_reply: false,
        };
        let stop = finish_gp102_teardown(
            &mut (&mut events, &mut n, &mut status),
            restored,
            |(_, _, st)| **st,
            |(ev, len, _)| {
                ev[**len] = "vfe";
                **len += 1;
                Err(NvStatus(0x40))
            },
            |(ev, len, _)| {
                ev[**len] = "readback";
                **len += 1;
                assert!(mclk_reads_p8(1, 0x0004_3b01, 0x0667_1000));
                Ok(())
            },
        );
        assert_eq!(stop, Ok(TeardownStop::ResetOnStop));
        assert_eq!(&events[..n], &["readback"]);

        // A failed readback (e.g. MCLK not at P8, FLL/VID mismatch, or BAR0 I/O error)
        // must never be bypassed.
        for readback_err in [NvStatus(0x40), NvStatus(0xffff)] {
            let mut n = 0usize;
            let stop = finish_gp102_teardown(
                &mut (&mut events, &mut n, &mut status),
                Ok(()),
                |(_, _, st)| **st,
                |(ev, len, _)| {
                    ev[**len] = "vfe";
                    **len += 1;
                    Err(NvStatus(0x40))
                },
                |(ev, len, _)| {
                    ev[**len] = "readback";
                    **len += 1;
                    Err(readback_err)
                },
            );
            assert_eq!(stop, Err(readback_err));
            assert_eq!(&events[..n], &["readback"]);
        }
    }

    #[test]
    fn gp102_teardown_mirrors_gp107_for_vfe_and_restore_failures() {
        let mut events = [""; 4];

        // Healthy transport: VFE disable succeeds -> clean detach, no extra readback.
        let mut n = 0usize;
        let mut st = TransportStatus::default();
        let stop = finish_gp102_teardown(
            &mut (&mut events, &mut n, &mut st),
            Ok(()),
            |(_, _, st)| **st,
            |(ev, len, _)| {
                ev[**len] = "vfe";
                **len += 1;
                Ok(())
            },
            |(ev, len, _)| {
                ev[**len] = "readback";
                **len += 1;
                Ok(())
            },
        );
        assert_eq!(stop, Ok(TeardownStop::Detach));
        assert_eq!(&events[..n], &["vfe"]);

        // VFE disable poisons transport or leaves an unretired reply -> readback decides.
        for after in [
            TransportStatus {
                failed: true,
                unretired_reply: false,
            },
            TransportStatus {
                failed: false,
                unretired_reply: true,
            },
        ] {
            let mut n = 0usize;
            let mut st = TransportStatus::default();
            let stop = finish_gp102_teardown(
                &mut (&mut events, &mut n, &mut st),
                Ok(()),
                |(_, _, st)| **st,
                |(ev, len, st)| {
                    ev[**len] = "vfe";
                    **len += 1;
                    **st = after;
                    Err(NvStatus(0x65))
                },
                |(ev, len, _)| {
                    ev[**len] = "readback";
                    **len += 1;
                    Ok(())
                },
            );
            assert_eq!(stop, Ok(TeardownStop::ResetOnStop));
            assert_eq!(&events[..n], &["vfe", "readback"]);

            let mut n = 0usize;
            let mut st = TransportStatus::default();
            let stop = finish_gp102_teardown(
                &mut (&mut events, &mut n, &mut st),
                Ok(()),
                |(_, _, st)| **st,
                |(ev, len, st)| {
                    ev[**len] = "vfe";
                    **len += 1;
                    **st = after;
                    Err(NvStatus(0x65))
                },
                |(ev, len, _)| {
                    ev[**len] = "readback";
                    **len += 1;
                    Err(NvStatus(0x40))
                },
            );
            assert_eq!(stop, Err(NvStatus(0x40)));
            assert_eq!(&events[..n], &["vfe", "readback"]);
        }

        // VFE disable fails over a healthy transport -> error propagates, no readback.
        let mut n = 0usize;
        let mut st = TransportStatus::default();
        let stop = finish_gp102_teardown(
            &mut (&mut events, &mut n, &mut st),
            Ok(()),
            |(_, _, st)| **st,
            |(ev, len, _)| {
                ev[**len] = "vfe";
                **len += 1;
                Err(NvStatus(0x22))
            },
            |(ev, len, _)| {
                ev[**len] = "readback";
                **len += 1;
                Ok(())
            },
        );
        assert_eq!(stop, Err(NvStatus(0x22)));
        assert_eq!(&events[..n], &["vfe"]);

        // Restore failed on a healthy transport -> error propagates, no VFE or readback.
        let mut n = 0usize;
        let mut st = TransportStatus::default();
        let stop = finish_gp102_teardown(
            &mut (&mut events, &mut n, &mut st),
            Err(NvStatus(0x65)),
            |(_, _, st)| **st,
            |(ev, len, _)| {
                ev[**len] = "vfe";
                **len += 1;
                Ok(())
            },
            |(ev, len, _)| {
                ev[**len] = "readback";
                **len += 1;
                Ok(())
            },
        );
        assert_eq!(stop, Err(NvStatus(0x65)));
        assert_eq!(n, 0);

        // Restore failed on an unusable transport (lost reply) -> skips VFE, readback decides.
        for before in [
            TransportStatus {
                failed: true,
                unretired_reply: false,
            },
            TransportStatus {
                failed: false,
                unretired_reply: true,
            },
        ] {
            let mut n = 0usize;
            let mut st = before;
            let stop = finish_gp102_teardown(
                &mut (&mut events, &mut n, &mut st),
                Err(NvStatus(0x65)),
                |(_, _, st)| **st,
                |(ev, len, _)| {
                    ev[**len] = "vfe";
                    **len += 1;
                    Ok(())
                },
                |(ev, len, _)| {
                    ev[**len] = "readback";
                    **len += 1;
                    Ok(())
                },
            );
            assert_eq!(stop, Ok(TeardownStop::ResetOnStop));
            assert_eq!(&events[..n], &["readback"]);

            let mut n = 0usize;
            let mut st = before;
            let stop = finish_gp102_teardown(
                &mut (&mut events, &mut n, &mut st),
                Err(NvStatus(0x65)),
                |(_, _, st)| **st,
                |(ev, len, _)| {
                    ev[**len] = "vfe";
                    **len += 1;
                    Ok(())
                },
                |(ev, len, _)| {
                    ev[**len] = "readback";
                    **len += 1;
                    Err(NvStatus(0x40))
                },
            );
            assert_eq!(stop, Err(NvStatus(0x40)));
            assert_eq!(&events[..n], &["readback"]);
        }

        // Unretired reply (not failed) after successful restore still lets VFE retire cleanly.
        let mut n = 0usize;
        let mut st = TransportStatus {
            failed: false,
            unretired_reply: true,
        };
        let stop = finish_gp102_teardown(
            &mut (&mut events, &mut n, &mut st),
            Ok(()),
            |(_, _, st)| **st,
            |(ev, len, st)| {
                ev[**len] = "vfe";
                **len += 1;
                st.unretired_reply = false;
                Ok(())
            },
            |(ev, len, _)| {
                ev[**len] = "readback";
                **len += 1;
                Ok(())
            },
        );
        assert_eq!(stop, Ok(TeardownStop::Detach));
        assert_eq!(&events[..n], &["vfe"]);
    }

    #[test]
    fn decode_gp100_temp_valid_and_invalid() {
        assert_eq!(decode_gp100_temp_c(0x2000_2ce8), Some(44));
        assert_eq!(decode_gp100_temp_c(0x2000_5a00), Some(90));
        assert_eq!(decode_gp100_temp_c(0x2000_5b00), Some(91));
        assert_eq!(decode_gp100_temp_c(0x0000_2ce8), None); // valid bit clear
        assert_eq!(decode_gp100_temp_c(0xbadf_0000), None);
        assert_eq!(decode_gp100_temp_c(u32::MAX), None);
        assert_eq!(decode_gp100_temp_c(0x2000_0000), None); // 0 C out of range
        assert_eq!(decode_gp100_temp_c(0x2000_8000), None); // 128 C out of range
    }

    #[test]
    fn thermal_guard_soft_stepdown_and_30s_cooldown_hysteresis() {
        let mut g = ThermalGuard::new();
        // Does not trip when MCLK is not at P0.
        for _ in 0..5 {
            assert_eq!(g.step(Some(90), false, 0), ThermalAction::None);
        }
        assert!(!g.p0_denied());

        // Streak resets if a sample drops below 90 C before 3 consecutive samples.
        assert_eq!(g.step(Some(90), true, 0), ThermalAction::None);
        assert_eq!(g.step(Some(90), true, 0), ThermalAction::None);
        assert_eq!(g.step(Some(89), true, 0), ThermalAction::None);
        assert_eq!(g.step(Some(90), true, 0), ThermalAction::None);
        assert_eq!(g.step(Some(90), true, 0), ThermalAction::None);
        assert_eq!(g.step(Some(90), true, 0), ThermalAction::StepDownMclkP8);
        assert!(g.p0_denied());
        assert!(!g.is_latched());

        // Cooldown requires 30 consecutive samples at <= 84 C; 85 C resets streak.
        for _ in 0..29 {
            assert_eq!(g.step(Some(84), false, 0), ThermalAction::None);
        }
        assert_eq!(g.step(Some(85), false, 0), ThermalAction::None);
        assert!(g.p0_denied());
        for _ in 0..29 {
            assert_eq!(g.step(Some(84), false, 0), ThermalAction::None);
        }
        assert_eq!(g.step(Some(84), false, 0), ThermalAction::CooldownCleared);
        assert!(!g.p0_denied());
    }

    #[test]
    fn thermal_guard_runs_while_the_default_cuda_boost_is_raised() {
        let idle = ThermalGuardDemand::default();
        assert!(!thermal_guard_wanted(idle));
        assert!(thermal_guard_wanted(ThermalGuardDemand {
            raised: true,
            ..idle
        }));
        assert!(thermal_guard_wanted(ThermalGuardDemand {
            clock_changed: true,
            ..idle
        }));
        assert!(thermal_guard_wanted(ThermalGuardDemand {
            voltage_changed: true,
            ..idle
        }));
        for demand in [
            ThermalGuardDemand {
                mclk_mode_set: true,
                ..idle
            },
            ThermalGuardDemand {
                boost3_set: true,
                ..idle
            },
            ThermalGuardDemand {
                mclk_p0_active: true,
                ..idle
            },
            ThermalGuardDemand {
                boost3_present: true,
                ..idle
            },
            ThermalGuardDemand {
                mclk_restore_failed: true,
                ..idle
            },
            ThermalGuardDemand {
                p0_denied: true,
                ..idle
            },
        ] {
            assert!(thermal_guard_wanted(demand), "{demand:?}");
        }
        let mut guard = ThermalGuard::default();
        for _ in 0..THERMAL_STEPDOWN_SAMPLES + 2 {
            assert_eq!(guard.sample(Some(90), false, false, 0), ThermalAction::None);
        }
        assert_eq!(
            guard.sample(Some(THERMAL_HARD_LATCH_C), false, false, 0),
            ThermalAction::HardLatch
        );
        assert!(guard.is_latched());
    }

    #[test]
    fn thermal_guard_hard_latch_at_91c_and_invalid_sensor() {
        let mut g1 = ThermalGuard::new();
        assert_eq!(g1.step(Some(91), false, 0), ThermalAction::HardLatch);
        assert!(g1.is_latched());
        assert!(g1.p0_denied());
        // Never clears after cooldown.
        for _ in 0..60 {
            assert_eq!(g1.step(Some(40), false, 0), ThermalAction::None);
        }
        assert!(g1.is_latched());
        assert!(g1.p0_denied());

        let mut g2 = ThermalGuard::new();
        assert_eq!(g2.step(None, true, 0), ThermalAction::HardLatch);
        assert!(g2.is_latched());
        assert!(g2.p0_denied());
        assert_eq!(g2.step(Some(40), false, 0), ThermalAction::None);
    }

    #[test]
    fn thermal_guard_test_override_lowers_soft_trip_only() {
        let mut g = ThermalGuard::new();
        assert_eq!(ThermalGuard::thresholds(0), (90, 84));
        assert_eq!(ThermalGuard::thresholds(60), (60, 54));
        assert_eq!(ThermalGuard::thresholds(30), (30, 24));
        assert_eq!(ThermalGuard::thresholds(90), (90, 84));
        // Out of range: 6 would need a cooldown at 0 C, 95 lies behind the hard latch.
        for ignored in [1, 6, 29, 91, 95, u32::MAX] {
            assert_eq!(ThermalGuard::thresholds(ignored), (90, 84));
        }

        assert_eq!(g.step(Some(60), true, 60), ThermalAction::None);
        assert_eq!(g.step(Some(60), true, 60), ThermalAction::None);
        assert_eq!(g.step(Some(60), true, 60), ThermalAction::StepDownMclkP8);
        assert!(g.p0_denied() && !g.is_latched());

        // Clearing override back to 0 allows recovery at <= 84 C after 30 s.
        for _ in 0..29 {
            assert_eq!(g.step(Some(60), false, 0), ThermalAction::None);
        }
        assert_eq!(g.step(Some(60), false, 0), ThermalAction::CooldownCleared);
        assert!(!g.p0_denied());

        // 91 C hard latch still fires immediately under override.
        assert_eq!(g.step(Some(91), true, 60), ThermalAction::HardLatch);
        assert!(g.is_latched());
    }

    #[test]
    fn thermal_guard_override_change_does_not_finish_old_cooldown() {
        let mut g = ThermalGuard::new();
        let old_override = 60;
        let (old_stepdown, old_cooldown) = ThermalGuard::thresholds(old_override);
        for _ in 0..2 {
            assert_eq!(
                g.step(Some(old_stepdown), true, old_override),
                ThermalAction::None
            );
        }
        assert_eq!(
            g.step(Some(old_stepdown), true, old_override),
            ThermalAction::StepDownMclkP8
        );
        assert!(g.p0_denied() && !g.is_latched());

        // 29 samples at the old cooldown. The 30th at that pair would clear.
        for _ in 0..29 {
            assert_eq!(
                g.step(Some(old_cooldown), false, old_override),
                ThermalAction::None
            );
        }
        assert!(g.p0_denied());

        // Raising the override moves cooldown 54 C -> 84 C. This sample is still
        // at or under the new cooldown, so a carried streak would clear the denial.
        let new_override = 90;
        let (_, new_cooldown) = ThermalGuard::thresholds(new_override);
        assert!(old_cooldown <= new_cooldown);
        assert_eq!(
            g.step(Some(old_cooldown), false, new_override),
            ThermalAction::None
        );
        assert!(g.p0_denied());
        assert!(!g.is_latched());
    }

    #[test]
    fn thermal_guard_override_change_does_not_finish_old_stepdown() {
        let mut g = ThermalGuard::new();
        // Two samples at a 60 C override. A third at >= 60 C would step down.
        assert_eq!(g.step(Some(60), true, 60), ThermalAction::None);
        assert_eq!(g.step(Some(60), true, 60), ThermalAction::None);
        assert!(!g.p0_denied());

        // Change to 90 C. One sample at the new threshold must not step down.
        assert_eq!(g.step(Some(90), true, 90), ThermalAction::None);
        assert!(!g.p0_denied());
        assert!(!g.is_latched());
    }

    /// Models the tick: the step-down and the restore are refused while an MCLK failure is
    /// latched, as `ClockHardware::restore_mclk_p8` and `restore` do.
    fn thermal_tick(
        g: &mut ThermalGuard,
        temp_c: Option<u32>,
        mclk_p0_active: bool,
        mclk_latched: &mut bool,
        step_down: Result<(), NvStatus>,
    ) -> bool {
        let action = g.sample(temp_c, mclk_p0_active, *mclk_latched, 0);
        let acted = match action {
            ThermalAction::StepDownMclkP8 | ThermalAction::HardLatch => {
                if *mclk_latched {
                    Err(NvStatus(0x40))
                } else {
                    if step_down.is_err() {
                        *mclk_latched = true;
                    }
                    step_down
                }
            }
            _ => Ok(()),
        };
        g.settle(action, acted, !mclk_p0_active && !*mclk_latched)
    }

    #[test]
    fn thermal_guard_requests_retirement_when_the_step_down_fails() {
        let mut g = ThermalGuard::new();
        let mut latched = false;
        assert!(!thermal_tick(&mut g, Some(90), true, &mut latched, Ok(())));
        assert!(!thermal_tick(&mut g, Some(90), true, &mut latched, Ok(())));
        let failed = Err(NvStatus(0x65));
        assert!(thermal_tick(&mut g, Some(90), true, &mut latched, failed));
        assert!(g.retirement_requested());

        // A step-down that works is not a reason to stop the runtime.
        let mut g = ThermalGuard::new();
        let mut latched = false;
        for _ in 0..3 {
            assert!(!thermal_tick(&mut g, Some(90), true, &mut latched, Ok(())));
        }
        assert!(g.p0_denied() && !g.retirement_requested());

        // Neither is a failed restore with the operating point already at the baseline.
        let mut g = ThermalGuard::new();
        let action = g.sample(Some(91), false, false, 0);
        assert_eq!(action, ThermalAction::HardLatch);
        assert!(!g.settle(action, Err(NvStatus(0x40)), true));
        assert!(!g.retirement_requested());
    }

    #[test]
    fn thermal_guard_stays_armed_while_an_mclk_failure_is_latched() {
        // Latched and cool: sampled every tick, never a retirement.
        let mut g = ThermalGuard::new();
        let mut latched = true;
        for _ in 0..120 {
            assert!(!thermal_tick(&mut g, Some(70), false, &mut latched, Ok(())));
        }
        assert!(!g.retirement_requested() && !g.p0_denied());

        // Latched, then a soft trip: the memory clock is unverified, so it counts as P0, and
        // the step-down the latch refuses becomes a retirement request.
        assert!(!thermal_tick(&mut g, Some(90), false, &mut latched, Ok(())));
        assert!(!thermal_tick(&mut g, Some(90), false, &mut latched, Ok(())));
        assert!(thermal_tick(&mut g, Some(90), false, &mut latched, Ok(())));
        assert!(g.retirement_requested());
        // The request is made once and stays.
        assert!(!thermal_tick(&mut g, Some(91), false, &mut latched, Ok(())));
        assert!(g.retirement_requested() && g.is_latched());

        // Latched, then the 91 C hard latch (or an unreadable sensor) directly.
        for temp_c in [Some(91), None] {
            let mut g = ThermalGuard::new();
            let mut latched = true;
            assert!(thermal_tick(&mut g, temp_c, false, &mut latched, Ok(())));
            assert!(g.retirement_requested() && g.is_latched());
        }
    }

    #[test]
    fn thermal_guard_hard_latch_survives_restart_while_cooldown_resets() {
        // 1) Soft trip + partial cooldown: does not set the per-GPU hard latch, so a
        // runtime restart resets p0_denied, over-limit streak, and cooldown counters.
        let mut gpu_hard_latched = false;
        let mut g = ThermalGuard::from_persisted_latch(gpu_hard_latched);
        for _ in 0..2 {
            assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        }
        assert_eq!(
            g.sample(Some(90), true, false, 0),
            ThermalAction::StepDownMclkP8
        );
        assert!(g.p0_denied() && !g.is_latched());
        assert!(!gpu_hard_latched);
        // Partial cooldown (10 of 30 samples) before a runtime restart.
        for _ in 0..10 {
            assert_eq!(g.sample(Some(84), false, false, 0), ThermalAction::None);
        }
        assert!(g.p0_denied());

        // Simulated restart (e.g. suspend/resume): new ThermalGuard from per-GPU latch.
        let mut g = ThermalGuard::from_persisted_latch(gpu_hard_latched);
        assert!(!g.is_latched());
        assert!(!g.p0_denied());
        assert!(!g.retirement_requested());
        // Over-limit streak also started fresh (2 samples do not trip, 3rd does).
        assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        assert_eq!(
            g.sample(Some(90), true, false, 0),
            ThermalAction::StepDownMclkP8
        );
        // Cooldown requires the full 30 samples, not 20 leftover from the prior runtime.
        for _ in 0..29 {
            assert_eq!(g.sample(Some(84), false, false, 0), ThermalAction::None);
        }
        assert_eq!(
            g.sample(Some(84), false, false, 0),
            ThermalAction::CooldownCleared
        );

        // 2) Partial over-limit streak before restart resets to 0.
        assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        let mut g = ThermalGuard::from_persisted_latch(gpu_hard_latched);
        assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        assert_eq!(g.sample(Some(90), true, false, 0), ThermalAction::None);
        assert!(!g.p0_denied());

        // 3) Hard latch (both 91 C and invalid sensor) survives a runtime restart, while
        // the old runtime's retirement request does not carry over.
        for trigger in [Some(91), None] {
            gpu_hard_latched = false;
            let mut g = ThermalGuard::from_persisted_latch(gpu_hard_latched);
            let action = g.sample(trigger, true, false, 0);
            assert_eq!(action, ThermalAction::HardLatch);
            if action == ThermalAction::HardLatch {
                gpu_hard_latched = true;
            }
            assert!(g.settle(action, Err(NvStatus(0x40)), false));
            assert!(g.retirement_requested() && g.is_latched());

            // Simulated restart (suspend/resume or post-retirement restart).
            let mut g = ThermalGuard::from_persisted_latch(gpu_hard_latched);
            assert!(g.is_latched());
            assert!(g.p0_denied());
            assert!(!g.retirement_requested());
            // Never clears after cooldown and never re-emits HardLatch.
            for _ in 0..60 {
                assert_eq!(g.sample(Some(40), false, false, 0), ThermalAction::None);
            }
            assert_eq!(g.sample(Some(91), true, false, 0), ThermalAction::None);
            assert_eq!(g.sample(None, true, false, 0), ThermalAction::None);
            assert!(g.is_latched() && g.p0_denied());
        }
    }
}
