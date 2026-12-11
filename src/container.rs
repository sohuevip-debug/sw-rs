//! Minimal reader for the SolidWorks native block container used by both
//! `.sldprt` and `.sldasm`: an 8-byte header followed by CRC-32-checked,
//! raw-DEFLATE blocks, each with an obfuscated section name.
//!
//! Deliberately independent of any format crate. Only the inflated payloads
//! of the sections we care about are kept.

use std::io::Read;

/// Marker preceding one framed section record.
const BLOCK_MARKER: [u8; 6] = [0x14, 0x00, 0x06, 0x00, 0x08, 0x00];
/// Upper bound on a single inflated section (512 MiB).
const MAX_SECTION_BYTES: usize = 512 << 20;

/// One named, inflated section.
#[derive(Clone, Debug)]
pub struct Section {
    pub name: String,
    pub payload: Vec<u8>,
}

fn u32_le(bytes: &[u8], at: usize) -> Option<u32> {
    bytes.get(at..at + 4).and_then(|s| s.try_into().ok()).map(u32::from_le_bytes)
}

/// Reverse the block-name obfuscation: each byte was rotated left by 4.
fn decode_name(raw: &[u8]) -> String {
    let decoded: Vec<u8> = raw.iter().map(|b| b.rotate_left(4)).collect();
    String::from_utf8_lossy(&decoded).into_owned()
}

/// Inflate all framed sections in `bytes`.
pub fn read_sections(bytes: &[u8]) -> Result<Vec<Section>, String> {
    let mut sections = Vec::new();
    let mut cursor = 0usize;
    while let Some(relative) = memchr::memmem::find(&bytes[cursor..], &BLOCK_MARKER) {
        let at = cursor + relative;
        cursor = at + 1;
        let (Some(crc), Some(compressed), Some(size), Some(name_len)) = (
            u32_le(bytes, at + 10),
            u32_le(bytes, at + 14),
            u32_le(bytes, at + 18),
            u32_le(bytes, at + 22),
        ) else {
            continue;
        };
        if name_len == 0 || name_len > 512 {
            continue;
        }
        let name_len = name_len as usize;
        let name_at = at + 26;
        let Some(name_raw) = bytes.get(name_at..name_at + name_len) else { continue };
        let name = decode_name(name_raw);
        let (compressed, size) = (compressed as usize, size as usize);
        // Cache-index false positive: L*2 / L/2 / L.
        if size > 0 && size.checked_mul(2) == Some(crc as usize) && compressed == size / 2 {
            continue;
        }
        if size == 0 || size > MAX_SECTION_BYTES || compressed > MAX_SECTION_BYTES {
            continue;
        }
        let data_at = name_at + name_len;
        let Some(blob) = bytes.get(data_at..data_at + compressed) else { continue };
        let mut decoder = flate2::bufread::DeflateDecoder::new(blob);
        let mut raw = Vec::with_capacity(size.min(1 << 20));
        if decoder.by_ref().take((MAX_SECTION_BYTES + 1) as u64).read_to_end(&mut raw).is_err() {
            continue;
        }
        if raw.len() != size || crc32fast::hash(&raw) != crc {
            continue;
        }
        sections.push(Section { name, payload: raw });
    }
    Ok(sections)
}
