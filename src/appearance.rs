//! Material and appearance records stored inside a SolidWorks document.
//!
//! SolidWorks writes per-body appearance data as `moVisualProperties_c`
//! records inside the display list (and in the configuration / third-party
//! stores). Each record carries the body's diffuse colour as three bytes
//! followed by the material name as a UTF-16 string.
//!
//! The colour matters: an RVM-style viewer that falls back to a fixed
//! neutral grey hides the real per-component appearance. Most plant parts
//! are authored in a light industrial grey (`#C0C0C0`), which is what
//! SolidWorks itself shows.

/// One appearance record recovered from the document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Appearance {
    /// Diffuse colour, 0-255 per channel.
    pub rgb: [u8; 3],
    /// Material / appearance name, when the record carries one.
    pub name: String,
}

/// Marker that precedes one appearance record.
const VISUAL_MARKER: &[u8] = b"moVisualProperties_c";

/// Parse every appearance record in `payload`.
///
/// Records are self-delimiting through their marker, so a partial or
/// unrelated payload simply yields fewer records instead of an error.
pub fn parse_visual_properties(payload: &[u8]) -> Vec<Appearance> {
    let mut out = Vec::new();
    let mut at = 0usize;
    while let Some(relative) = memchr::memmem::find(&payload[at..], VISUAL_MARKER) {
        let start = at + relative;
        at = start + VISUAL_MARKER.len();
        let body = start + VISUAL_MARKER.len();
        let Some(record) = record_at(payload, body) else { continue };
        out.push(record);
    }
    out
}

/// Decode one record that starts at `body`.
///
/// Layout after the marker:
/// ```text
///  u16  record tag
///  u32  flags
///  u16  reserved
///  u8   diffuse red
///  u8   diffuse green
///  u8   diffuse blue
///  u8   reserved
///  ...  separator bytes
///  u8   material name length in UTF-16 code units
///  utf16 material name
/// ```
fn record_at(payload: &[u8], body: usize) -> Option<Appearance> {
    // tag (2) + flags (4) + reserved (2), then the three colour bytes.
    let colour = payload.get(body + 8..body + 11)?;
    let rgb = [colour[0], colour[1], colour[2]];

    // The name length byte sits right before the UTF-16 payload. Locate it by
    // walking the fixed-size fields: the record uses a stable 13-byte header
    // before the name, which the length byte terminates.
    let name_len_at = body + 19;
    let name_len = *payload.get(name_len_at)? as usize;
    if name_len == 0 || name_len > 512 {
        return Some(Appearance { rgb, name: String::new() });
    }
    let name_at = name_len_at + 1;
    let bytes = payload.get(name_at..name_at + name_len * 2)?;
    let units: Vec<u16> = bytes
        .chunks_exact(2)
        .map(|pair| u16::from_le_bytes([pair[0], pair[1]]))
        .collect();
    let name = String::from_utf16_lossy(&units);
    // Only keep names that are actually text; the field is reused for
    // numeric appearance parameters in some records.
    let name = if name.chars().all(|c| !c.is_control()) {
        name
    } else {
        String::new()
    };
    Some(Appearance { rgb, name })
}

/// The dominant appearance of a document, if any.
pub fn dominant(payload: &[u8]) -> Option<Appearance> {
    let records = parse_visual_properties(payload);
    if records.is_empty() {
        return None;
    }
    let mut counts: std::collections::HashMap<[u8; 3], usize> = std::collections::HashMap::new();
    for record in &records {
        *counts.entry(record.rgb).or_insert(0) += 1;
    }
    let best = counts
        .into_iter()
        .max_by_key(|(_, count)| *count)
        .map(|(rgb, _)| rgb)?;
    records.into_iter().find(|record| record.rgb == best)
}
