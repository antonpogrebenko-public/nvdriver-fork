//! Little-endian scalar reads that zero-fill a short buffer instead of
//! panicking. This is the same contract as the original formatted readers
//! (`gpu::rom_bit::read`) and the ABI codecs' length-checked paths: malformed
//! or truncated hardware/oracle data reads as zero rather than taking the
//! driver down. Callers that must reject a short buffer check its length first.

/// Copy `N` bytes at `offset`, zero-filling any byte outside `bytes`.
pub(crate) fn array<const N: usize>(bytes: &[u8], offset: usize) -> [u8; N] {
    let mut out = [0u8; N];
    for (index, slot) in out.iter_mut().enumerate() {
        *slot = bytes
            .get(offset.saturating_add(index))
            .copied()
            .unwrap_or(0);
    }
    out
}

/// Read a `u16`; bytes past the end of `bytes` are zero.
pub(crate) fn u16(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes(array(bytes, offset))
}

/// Read a `u32`; bytes past the end of `bytes` are zero.
pub(crate) fn u32(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(array(bytes, offset))
}

/// Read a `u64`; bytes past the end of `bytes` are zero.
pub(crate) fn u64(bytes: &[u8], offset: usize) -> u64 {
    u64::from_le_bytes(array(bytes, offset))
}

/// Bounds-checked little-endian reads for decoders that reject a short buffer:
/// `None` when the value does not lie wholly inside `bytes`.
pub(crate) mod get {
    /// The `N` bytes at `off`.
    #[inline]
    pub(crate) fn array<const N: usize>(bytes: &[u8], off: usize) -> Option<[u8; N]> {
        bytes.get(off..)?.first_chunk().copied()
    }

    /// Read a `u16` at `off`.
    #[inline]
    pub(crate) fn u16(bytes: &[u8], off: usize) -> Option<u16> {
        array(bytes, off).map(u16::from_le_bytes)
    }

    /// Read a `u32` at `off`.
    #[inline]
    pub(crate) fn u32(bytes: &[u8], off: usize) -> Option<u32> {
        array(bytes, off).map(u32::from_le_bytes)
    }

    /// Read a `u64` at `off`.
    #[inline]
    pub(crate) fn u64(bytes: &[u8], off: usize) -> Option<u64> {
        array(bytes, off).map(u64::from_le_bytes)
    }
}

/// Little-endian writes that store nothing when the value does not lie wholly
/// inside `bytes`, the counterpart of [`get`] for length-checked encoders.
pub(crate) mod set {
    /// Store `value` at `off` if all `N` bytes fit.
    #[inline]
    pub(crate) fn array<const N: usize>(bytes: &mut [u8], off: usize, value: [u8; N]) {
        if let Some(slot) = bytes.get_mut(off..).and_then(|tail| tail.first_chunk_mut()) {
            *slot = value;
        }
    }

    /// Write `v` as a little-endian `u16` at `off` if it fits.
    #[inline]
    pub(crate) fn u16(bytes: &mut [u8], off: usize, v: u16) {
        array(bytes, off, v.to_le_bytes());
    }

    /// Write `v` as a little-endian `u32` at `off` if it fits.
    #[inline]
    pub(crate) fn u32(bytes: &mut [u8], off: usize, v: u32) {
        array(bytes, off, v.to_le_bytes());
    }

    /// Write `v` as a little-endian `u64` at `off` if it fits.
    #[inline]
    pub(crate) fn u64(bytes: &mut [u8], off: usize, v: u64) {
        array(bytes, off, v.to_le_bytes());
    }
}

/// Little-endian accessors that index the slice directly, so an offset past the end panics
/// (a `UD2` in the kernel build) exactly like the open-coded `bytes[off]` reads they replace.
/// Use these where the caller has already sized the buffer and a short one is a driver bug;
/// use the zero-fill readers above for untrusted data. The copy and zero loops go byte by byte
/// through `black_box` so the kernel object never calls `memcpy`/`memset`.
pub mod idx {
    /// Read a `u16` at `off`.
    #[inline]
    pub fn u16(bytes: &[u8], off: usize) -> u16 {
        u16::from_le_bytes([bytes[off], bytes[off + 1]])
    }

    /// Read a `u32` at `off`.
    #[inline]
    pub fn u32(bytes: &[u8], off: usize) -> u32 {
        u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
    }

    /// Read a `u64` at `off`.
    #[inline]
    pub fn u64(bytes: &[u8], off: usize) -> u64 {
        u64::from_le_bytes([
            bytes[off],
            bytes[off + 1],
            bytes[off + 2],
            bytes[off + 3],
            bytes[off + 4],
            bytes[off + 5],
            bytes[off + 6],
            bytes[off + 7],
        ])
    }

    /// Write `v` as a little-endian `u16` at `off`.
    #[inline]
    pub fn put_u16(bytes: &mut [u8], off: usize, v: u16) {
        let b = v.to_le_bytes();
        bytes[off] = b[0];
        bytes[off + 1] = b[1];
    }

    /// Write `v` as a little-endian `u32` at `off`.
    #[inline]
    pub fn put_u32(bytes: &mut [u8], off: usize, v: u32) {
        let b = v.to_le_bytes();
        bytes[off] = b[0];
        bytes[off + 1] = b[1];
        bytes[off + 2] = b[2];
        bytes[off + 3] = b[3];
    }

    /// Write `v` as a little-endian `u64` at `off`.
    #[inline]
    pub fn put_u64(bytes: &mut [u8], off: usize, v: u64) {
        let b = v.to_le_bytes();
        let mut i = 0usize;
        while i < 8 {
            bytes[off + i] = b[i];
            i += 1;
        }
    }

    /// Write `v` as a little-endian `u32` at `off`, each byte through `black_box` so a run of
    /// these stores is never merged into a `memset` call.
    #[inline(always)]
    pub fn put_u32_opaque(bytes: &mut [u8], off: usize, v: u32) {
        let b = v.to_le_bytes();
        bytes[off] = core::hint::black_box(b[0]);
        bytes[off + 1] = core::hint::black_box(b[1]);
        bytes[off + 2] = core::hint::black_box(b[2]);
        bytes[off + 3] = core::hint::black_box(b[3]);
    }

    /// Byte-wise equality of `a` and `b` (lengths included), through `black_box` so the loop
    /// never becomes a `memcmp`/`bcmp` call.
    pub fn eq(a: &[u8], b: &[u8]) -> bool {
        if a.len() != b.len() {
            return false;
        }
        let mut i = 0;
        while i < a.len() {
            if core::hint::black_box(a[i]) != b[i] {
                return false;
            }
            i += 1;
        }
        true
    }

    /// Copy `min(dst.len(), src.len())` elements from the start of `src` to the start of `dst`.
    /// Generic so word arrays (for example GPU id lists) share the same no-`memcpy` loop.
    #[inline]
    pub fn copy<T: Copy>(dst: &mut [T], src: &[T]) {
        let n = dst.len().min(src.len());
        let mut i = 0usize;
        while i < n {
            dst[i] = core::hint::black_box(src[i]);
            i += 1;
        }
    }

    /// Copy `len` bytes from `buf[src..src + len]` to `buf[dst..dst + len]`, handling overlap
    /// byte-by-byte through `black_box` so the kernel object never calls `memmove`/`memcpy`.
    #[inline]
    pub fn copy_within(buf: &mut [u8], src: usize, len: usize, dst: usize) {
        assert!(src.checked_add(len).is_some_and(|end| end <= buf.len()));
        assert!(dst.checked_add(len).is_some_and(|end| end <= buf.len()));
        if dst > src {
            let mut i = len;
            while i > 0 {
                i -= 1;
                buf[dst + i] = core::hint::black_box(buf[src + i]);
            }
        } else if dst < src {
            let mut i = 0usize;
            while i < len {
                buf[dst + i] = core::hint::black_box(buf[src + i]);
                i += 1;
            }
        }
    }

    /// Zero every byte of `dst`.
    #[inline]
    pub fn zero(dst: &mut [u8]) {
        let mut i = 0usize;
        while i < dst.len() {
            dst[i] = core::hint::black_box(0);
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::idx;

    #[test]
    fn copy_within_handles_overlap_forward_backward_and_noop() {
        let mut buf = [0u8, 1, 2, 3, 4, 5, 6, 7];
        idx::copy_within(&mut buf, 1, 4, 3);
        assert_eq!(buf, [0, 1, 2, 1, 2, 3, 4, 7]);

        idx::copy_within(&mut buf, 3, 4, 1);
        assert_eq!(buf, [0, 1, 2, 3, 4, 3, 4, 7]);

        idx::copy_within(&mut buf, 2, 3, 2);
        assert_eq!(buf, [0, 1, 2, 3, 4, 3, 4, 7]);

        idx::copy_within(&mut buf, 8, 0, 8);
        assert_eq!(buf, [0, 1, 2, 3, 4, 3, 4, 7]);
    }
}
