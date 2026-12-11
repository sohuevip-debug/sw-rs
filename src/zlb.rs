//! ZLB envelope decompression.
//!
//! Some SolidWorks streams are stored wrapped in a "ZLB" envelope: a 16-byte
//! hash, two little-endian 32-bit lengths and a zlib stream. Sections whose
//! name ends in `__ZLB` use it, and legacy OLE containers store their
//! display lists the same way.
//!
//! The envelope layout is:
//!
//! ```text
//!  [0..16]  hash
//!  [16..20] uncompressed length
//!  [20..24] compressed length
//!  [24..]   zlib payload
//! ```

/// Header size of the ZLB envelope.
const HEADER_BYTES: usize = 24;

/// Upper bound on a decompressed payload (512 MiB).
const MAX_INFLATED: usize = 512 << 20;

/// Decompress a ZLB envelope.
///
/// Returns `None` when the payload is not a well-formed envelope.
pub fn decompress(payload: &[u8]) -> Option<Vec<u8>> {
    if payload.len() < HEADER_BYTES {
        return None;
    }
    let raw_len = u32::from_le_bytes([payload[16], payload[17], payload[18], payload[19]]) as usize;
    let comp_len = u32::from_le_bytes([payload[20], payload[21], payload[22], payload[23]]) as usize;
    if raw_len > MAX_INFLATED || comp_len > MAX_INFLATED {
        return None;
    }
    let body = payload.get(HEADER_BYTES..HEADER_BYTES + comp_len)?;
    let mut out = Vec::with_capacity(raw_len.min(1 << 20));
    let mut decoder = flate2::bufread::ZlibDecoder::new(body);
    use std::io::Read;
    if decoder.by_ref().take((MAX_INFLATED + 1) as u64).read_to_end(&mut out).is_err() {
        return None;
    }
    if raw_len != 0 && out.len() != raw_len {
        return None;
    }
    Some(out)
}

/// True when the payload looks like a ZLB envelope.
pub fn is_zlb(payload: &[u8]) -> bool {
    payload.len() > HEADER_BYTES && decompress(payload).is_some()
}
