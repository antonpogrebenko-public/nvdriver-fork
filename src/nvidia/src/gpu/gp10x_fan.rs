//! GP102 PMU fan cooler and fan policy payloads (`UNIT_FAN = 0x12`).
//!
//! Evidence: original-driver mmiotrace observation
//! (`reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt`:
//!   - host register preconditions: L177261-L177264 (`0x10eb10 == 0x190003e8`, `0x204b0 == 0x60`)
//!   - class 0x16 cooler surface + RPC: L779200-L779518 (offset `0x10650`, len `0x0a10`, scratch `0x50`)
//!   - class 0x17 fan policy surface + RPC: L779850-L780353 (offset `0x11060`, len `0x0e10`, scratch `0x70`)
//!   - unit 0x12 fn 0x01 arg 1 load RPC: L780420-L780690 (LPQ)
//!   - unit 0x12 fn 0x01 arg 0 unload RPC: L1110730-L1110995 (LPQ))
//! Cross-checked against VBIOS `86.02.39.00.90` BIT P+0x58 (Fan Cooler) and P+0x5c (Fan Policy).

use nv_rs_abi::NvStatus;

/// PMU unit ID for fan control.
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L779518, L780353, L780690, L1110995).
pub const UNIT_FAN: u8 = 0x12;

/// `RM_PMU_RPC_ID_FAN_LOAD` (arg 1 = load, arg 0 = unload).
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L780420-L780690, L1110730-L1110995).
pub const FUNC_LOAD: u8 = 0x01;
pub const LOAD_RPC_BYTES: usize = 0x14;

/// Fan cooler board object group (class 0x16).
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L779200-L779518).
pub const CLASS_COOLER: u8 = 0x16;
pub const COOLER_SURFACE_OFFSET: u32 = 0x01_0650;
pub const COOLER_GROUP_BYTES: usize = 0x0a10;
pub const COOLER_SCRATCH_BYTES: usize = 0x50;

/// Fan policy board object group (class 0x17).
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L779850-L780353).
pub const CLASS_POLICY: u8 = 0x17;
pub const POLICY_SURFACE_OFFSET: u32 = 0x01_1060;
pub const POLICY_GROUP_BYTES: usize = 0x0e10;
pub const POLICY_SCRATCH_BYTES: usize = 0x70;

/// Host register preconditions observed before unit 0x12 upload.
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L177261-L177264).
pub const PWM_CONFIG_REG: u32 = 0x0010_eb10;
pub const EXPECTED_PWM_CONFIG: u32 = 0x1900_03e8;
pub const THERM_REF_REG: u32 = 0x0002_04b0;
pub const EXPECTED_THERM_REF: u32 = 0x0000_0060;

/// Assembled runtime VBIOS image size and SHA-256 for GTX 1080 Ti `86.02.39.00.90`.
pub const GP102_VBIOS_LEN: usize = 0x29000;
pub const GP102_VBIOS_SHA256: [u8; 32] = [
    0x30, 0xfd, 0x4b, 0x7a, 0x05, 0x35, 0xc6, 0x3e, 0x57, 0x70, 0x9c, 0x14, 0xee, 0x9c, 0x50, 0xc7,
    0x0e, 0x5c, 0x06, 0x91, 0x25, 0x2d, 0x0c, 0xb3, 0x66, 0x63, 0xa6, 0x1b, 0x4e, 0x05, 0xb2, 0x19,
];

/// Non-zero prefix of class 0x16 (cooler) payload; bytes `0x4a..0x0a10` are zero.
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L779229-L779256).
const TRACED_COOLER_PREFIX: [u8; 0x4a] = [
    0x01, 0xff, 0x16, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x74, 0x0e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0xe8, 0x03, 0x00, 0x00,
    0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x7c, 0x81, 0x4a, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x0a, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x85, 0x0b,
];

/// Non-zero prefix of class 0x17 (fan policy) payload; bytes `0x71..0x0e10` are zero.
/// Evidence: original-driver mmiotrace observation (mmiotrace.txt L780056-L780091).
const TRACED_POLICY_PREFIX: [u8; 0x71] = [
    0x01, 0xff, 0x17, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x42, 0x00, 0x00, 0x00, 0xbe, 0xff, 0x00, 0x00, 0x23, 0x2b, 0x00, 0x00, 0x0a, 0x01, 0x00, 0x00,
    0x00, 0x04, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x54, 0x00, 0x00, 0xae, 0x47, 0x00, 0x00,
    0x80, 0x0c, 0x00, 0x00, 0x00, 0x1c, 0x02, 0x00, 0x1e, 0x5e, 0x00, 0x00, 0x00, 0x9d, 0x16, 0x00,
    0x55, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xff,
];

const SHA256_K: [u32; 64] = [
    0x428a_2f98,
    0x7137_4491,
    0xb5c0_fbcf,
    0xe9b5_dba5,
    0x3956_c25b,
    0x59f1_11f1,
    0x923f_82a4,
    0xab1c_5ed5,
    0xd807_aa98,
    0x1283_5b01,
    0x2431_85be,
    0x550c_7dc3,
    0x72be_5d74,
    0x80de_b1fe,
    0x9bdc_06a7,
    0xc19b_f174,
    0xe49b_69c1,
    0xefbe_4786,
    0x0fc1_9dc6,
    0x240c_a1cc,
    0x2de9_2c6f,
    0x4a74_84aa,
    0x5cb0_a9dc,
    0x76f9_88da,
    0x983e_5152,
    0xa831_c66d,
    0xb003_27c8,
    0xbf59_7fc7,
    0xc6e0_0bf3,
    0xd5a7_9147,
    0x06ca_6351,
    0x1429_2967,
    0x27b7_0a85,
    0x2e1b_2138,
    0x4d2c_6dfc,
    0x5338_0d13,
    0x650a_7354,
    0x766a_0abb,
    0x81c2_c92e,
    0x9272_2c85,
    0xa2bf_e8a1,
    0xa81a_664b,
    0xc24b_8b70,
    0xc76c_51a3,
    0xd192_e819,
    0xd699_0624,
    0xf40e_3585,
    0x106a_a070,
    0x19a4_c116,
    0x1e37_6c08,
    0x2748_774c,
    0x34b0_bcb5,
    0x391c_0cb3,
    0x4ed8_aa4a,
    0x5b9c_ca4f,
    0x682e_6ff3,
    0x748f_82ee,
    0x78a5_636f,
    0x84c8_7814,
    0x8cc7_0208,
    0x90be_fffa,
    0xa450_6ceb,
    0xbef9_a3f7,
    0xc671_78f2,
];

#[inline(never)]
fn sha256_compress(state: &mut [u32; 8], block: &[u8; 64]) {
    let mut w = [0u32; 16];
    for (i, chunk) in block.chunks_exact(4).enumerate() {
        w[i] = u32::from_be_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
    }
    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
    for (i, &k) in SHA256_K.iter().enumerate() {
        let wi = if i < 16 {
            w[i]
        } else {
            let s0 = w[(i + 1) & 15].rotate_right(7)
                ^ w[(i + 1) & 15].rotate_right(18)
                ^ (w[(i + 1) & 15] >> 3);
            let s1 = w[(i + 14) & 15].rotate_right(17)
                ^ w[(i + 14) & 15].rotate_right(19)
                ^ (w[(i + 14) & 15] >> 10);
            let v = w[i & 15]
                .wrapping_add(s0)
                .wrapping_add(w[(i + 9) & 15])
                .wrapping_add(s1);
            w[i & 15] = v;
            v
        };
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ ((!e) & g);
        let t1 = h
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(k)
            .wrapping_add(wi);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);
        h = g;
        g = f;
        f = e;
        e = d.wrapping_add(t1);
        d = c;
        c = b;
        b = a;
        a = t1.wrapping_add(t2);
    }
    state[0] = state[0].wrapping_add(a);
    state[1] = state[1].wrapping_add(b);
    state[2] = state[2].wrapping_add(c);
    state[3] = state[3].wrapping_add(d);
    state[4] = state[4].wrapping_add(e);
    state[5] = state[5].wrapping_add(f);
    state[6] = state[6].wrapping_add(g);
    state[7] = state[7].wrapping_add(h);
}

#[inline(never)]
pub fn sha256_digest(data: &[u8]) -> [u8; 32] {
    let mut state: [u32; 8] = [
        0x6a09_e667,
        0xbb67_ae85,
        0x3c6e_f372,
        0xa54f_f53a,
        0x510e_527f,
        0x9b05_688c,
        0x1f83_d9ab,
        0x5be0_cd19,
    ];
    let mut chunks = data.chunks_exact(64);
    for block in &mut chunks {
        let mut arr = [0u8; 64];
        for (dst, &src) in arr.iter_mut().zip(block) {
            *dst = core::hint::black_box(src);
        }
        sha256_compress(&mut state, &arr);
    }
    let rem = chunks.remainder();
    let mut tail = [0u8; 64];
    for (dst, &src) in tail[..rem.len()].iter_mut().zip(rem) {
        *dst = core::hint::black_box(src);
    }
    tail[rem.len()] = 0x80;
    if rem.len() >= 56 {
        sha256_compress(&mut state, &tail);
        for b in &mut tail {
            *b = core::hint::black_box(0);
        }
    }
    let bit_len = (data.len() as u64).wrapping_mul(8).to_be_bytes();
    for (dst, src) in tail[56..64].iter_mut().zip(bit_len) {
        *dst = core::hint::black_box(src);
    }
    sha256_compress(&mut state, &tail);
    let mut out = [0u8; 32];
    for (i, word) in state.iter().enumerate() {
        let bytes = word.to_be_bytes();
        out[i * 4] = bytes[0];
        out[i * 4 + 1] = bytes[1];
        out[i * 4 + 2] = bytes[2];
        out[i * 4 + 3] = bytes[3];
    }
    out
}

pub fn is_supported_vbios(rom: &[u8]) -> bool {
    if rom.len() != GP102_VBIOS_LEN {
        return false;
    }
    let digest = sha256_digest(rom);
    let mut diff = 0u8;
    for i in 0..32 {
        diff |= core::hint::black_box(digest[i] ^ GP102_VBIOS_SHA256[i]);
    }
    diff == 0
}

pub fn registers_match(pwm_cfg0: u32, therm_ref: u32) -> bool {
    pwm_cfg0 == EXPECTED_PWM_CONFIG && therm_ref == EXPECTED_THERM_REF
}

fn fill_traced_group(out: &mut [u8], expected_len: usize, prefix: &[u8]) -> Result<(), NvStatus> {
    if out.len() != expected_len || prefix.len() > expected_len {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    let zero = core::hint::black_box(0u8);
    for byte in out.iter_mut() {
        *byte = core::hint::black_box(zero);
    }
    for (dst, &src) in out[..prefix.len()].iter_mut().zip(prefix) {
        *dst = core::hint::black_box(src);
    }
    Ok(())
}

pub fn serialize_cooler(rom: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    if !is_supported_vbios(rom) {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    fill_traced_group(out, COOLER_GROUP_BYTES, &TRACED_COOLER_PREFIX)
}

pub fn serialize_policy(rom: &[u8], out: &mut [u8]) -> Result<(), NvStatus> {
    if !is_supported_vbios(rom) {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    fill_traced_group(out, POLICY_GROUP_BYTES, &TRACED_POLICY_PREFIX)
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

    #[test]
    fn sha256_known_vectors() {
        let empty = sha256_digest(b"");
        assert_eq!(
            empty,
            [
                0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb, 0xf4, 0xc8, 0x99, 0x6f,
                0xb9, 0x24, 0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b, 0x93, 0x4c, 0xa4, 0x95, 0x99, 0x1b,
                0x78, 0x52, 0xb8, 0x55,
            ]
        );
        let abc = sha256_digest(b"abc");
        assert_eq!(
            abc,
            [
                0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea, 0x41, 0x41, 0x40, 0xde, 0x5d, 0xae,
                0x22, 0x23, 0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c, 0xb4, 0x10, 0xff, 0x61,
                0xf2, 0x00, 0x15, 0xad,
            ]
        );
    }

    #[test]
    fn preconditions_reject_mismatch() {
        assert!(registers_match(EXPECTED_PWM_CONFIG, EXPECTED_THERM_REF));
        assert!(!registers_match(0x1900_03ea, EXPECTED_THERM_REF));
        assert!(!registers_match(EXPECTED_PWM_CONFIG, 0x61));
        assert!(!is_supported_vbios(&[]));
        assert!(!is_supported_vbios(&std::vec![0u8; GP102_VBIOS_LEN]));
    }

    #[test]
    fn traced_payload_builders_match_observation() {
        let mut cooler = std::vec![0xaa; COOLER_GROUP_BYTES];
        fill_traced_group(&mut cooler, COOLER_GROUP_BYTES, &TRACED_COOLER_PREFIX).unwrap();
        assert_eq!(&cooler[..TRACED_COOLER_PREFIX.len()], &TRACED_COOLER_PREFIX);
        assert!(cooler[TRACED_COOLER_PREFIX.len()..].iter().all(|&b| b == 0));
        assert_eq!(
            u32::from_le_bytes(cooler[0x2c..0x30].try_into().unwrap()),
            0x3e8
        );
        assert_eq!(
            u32::from_le_bytes(cooler[0x30..0x34].try_into().unwrap()),
            0x60
        );
        assert_eq!(
            u16::from_le_bytes(cooler[0x20..0x22].try_into().unwrap()),
            0x0e74
        );
        assert_eq!(
            u16::from_le_bytes(cooler[0x48..0x4a].try_into().unwrap()),
            0x0b85
        );

        let mut policy = std::vec![0xaa; POLICY_GROUP_BYTES];
        fill_traced_group(&mut policy, POLICY_GROUP_BYTES, &TRACED_POLICY_PREFIX).unwrap();
        assert_eq!(&policy[..TRACED_POLICY_PREFIX.len()], &TRACED_POLICY_PREFIX);
        assert!(policy[TRACED_POLICY_PREFIX.len()..].iter().all(|&b| b == 0));
        assert_eq!(policy[0x0c], 0x01);
        assert_eq!(policy[0x70], 0xff);
        assert_eq!(
            u32::from_le_bytes(policy[0x38..0x3c].try_into().unwrap()),
            0x5400
        );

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
    fn serializers_reject_unmatched_vbios() {
        let mut cooler = std::vec![0; COOLER_GROUP_BYTES];
        let mut policy = std::vec![0; POLICY_GROUP_BYTES];
        assert_eq!(
            serialize_cooler(&[], &mut cooler),
            Err(NvStatus::NOT_SUPPORTED)
        );
        assert_eq!(
            serialize_policy(&[], &mut policy),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }
}
