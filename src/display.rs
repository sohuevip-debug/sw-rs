//! Display-list tessellation reader for `.sldprt` / `.sldasm`.
//!
//! SolidWorks stores a faceted display mesh in the `Contents/DisplayLists`
//! section as a sequence of "face tables". Each face is announced by the
//! `uoTempFaceTessData_c` class token followed by six fixed descriptors:
//!
//! | lane | item size | kind | payload |
//! |------|-----------|------|---------|
//! | 0    | 4         | 8    | strip vertex counts (u32) |
//! | 1    | 12        | 100  | positions, 3×f32, in metres |
//! | 2    | 12        | 100  | normals, 3×f32 |
//! | 3-5  | 4/4/1     | 8    | auxiliary channels |
//!
//! One marker may be followed by many consecutive tables (found by scanning
//! for the next `04 00 00 00` descriptor). Positions are converted from
//! metres to millimetres here.

use crate::Mesh;

const FACE_MARKER: &[u8] = b"uoTempFaceTessData_c";
const DESCRIPTORS: [(usize, u32, u32); 6] = [
    (4, 8, 2),
    (12, 100, 2),
    (12, 100, 2),
    (4, 8, 2),
    (4, 8, 2),
    (1, 8, 2),
];

fn u32_le(bytes: &[u8], at: usize) -> Option<u32> {
    bytes.get(at..at + 4).and_then(|s| s.try_into().ok()).map(u32::from_le_bytes)
}

/// One parsed face table: positions (mm), normals, and strip vertex counts.
struct Table {
    positions: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    strips: Vec<u32>,
}

/// Parse the six descriptors starting at `at`. Returns the table and the byte
/// offset immediately after its last lane.
fn parse_table(payload: &[u8], at: usize) -> Option<(Table, usize)> {
    let mut cursor = at;
    let mut strips = Vec::new();
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    for (lane, &(item_size, kind, flags)) in DESCRIPTORS.iter().enumerate() {
        let (isz, k, f, count) = (
            u32_le(payload, cursor)?,
            u32_le(payload, cursor + 4)?,
            u32_le(payload, cursor + 8)?,
            u32_le(payload, cursor + 12)? as usize,
        );
        if (isz as usize, k, f) != (item_size, kind, flags) {
            return None;
        }
        let data = cursor + 16;
        let end = data.checked_add(item_size.checked_mul(count)?)?;
        let lane_bytes = payload.get(data..end)?;
        match lane {
            0 => {
                for chunk in lane_bytes.chunks_exact(4) {
                    strips.push(u32::from_le_bytes(chunk.try_into().ok()?));
                }
            }
            1 => {
                for chunk in lane_bytes.chunks_exact(12) {
                    let x = f32::from_le_bytes(chunk[0..4].try_into().ok()?);
                    let y = f32::from_le_bytes(chunk[4..8].try_into().ok()?);
                    let z = f32::from_le_bytes(chunk[8..12].try_into().ok()?);
                    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                        return None;
                    }
                    // Source positions are metres; output is millimetres.
                    positions.push([x as f64 * 1000.0, y as f64 * 1000.0, z as f64 * 1000.0]);
                }
            }
            2 => {
                for chunk in lane_bytes.chunks_exact(12) {
                    let x = f32::from_le_bytes(chunk[0..4].try_into().ok()?);
                    let y = f32::from_le_bytes(chunk[4..8].try_into().ok()?);
                    let z = f32::from_le_bytes(chunk[8..12].try_into().ok()?);
                    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                        return None;
                    }
                    normals.push([x as f64, y as f64, z as f64]);
                }
            }
            _ => {}
        }
        cursor = end;
    }
    if positions.is_empty() || strips.is_empty() {
        return None;
    }
    Some((Table { positions, normals, strips }, cursor))
}

/// Expand a strip's vertex runs into triangles. A strip of `n` vertices
/// produces `n - 2` triangles with alternating winding.
fn expand_strips(table: &Table, base: u32, out: &mut Vec<u32>) {
    let mut cursor = base;
    for &length in &table.strips {
        let triangles = length.saturating_sub(2);
        let mut index = 0u32;
        for _ in 0..triangles {
            let a = cursor + index;
            if index % 2 == 0 {
                out.push(a);
                out.push(a + 1);
                out.push(a + 2);
            } else {
                out.push(a);
                out.push(a + 2);
                out.push(a + 1);
            }
            index += 1;
        }
        cursor = cursor.wrapping_add(index).wrapping_add(2);
    }
}

/// Build one fused display mesh from all face tables in `payload`.
pub fn parse_display_lists(payload: &[u8]) -> Result<Option<Mesh>, String> {
    let mut positions: Vec<[f64; 3]> = Vec::new();
    let mut normals: Vec<[f64; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut search = 0usize;

    while let Some(relative) = memchr::memmem::find(&payload[search..], FACE_MARKER) {
        let marker_at = search + relative;
        search = marker_at + FACE_MARKER.len();
        let header = marker_at + FACE_MARKER.len();
        let (Some(triangle_count), Some(strip_count)) = (u32_le(payload, header), u32_le(payload, header + 4)) else {
            continue;
        };
        // Extended form starts with form=1 and three zero words; compact is 8 B.
        let extended = u32_le(payload, header + 8) == Some(1)
            && u32_le(payload, header + 12) == Some(0)
            && u32_le(payload, header + 16) == Some(0);
        let mut at = header + if extended { 40 } else { 8 };
        let limit = memchr::memmem::find(&payload[search..], FACE_MARKER)
            .map_or(payload.len(), |r| search + r);

        let Some((first, end)) = parse_table(payload, at) else { continue };
        if first.positions.is_empty() || triangle_count == 0 && strip_count == 0 {
            continue;
        }
        append_table(&first, &mut positions, &mut normals, &mut indices);
        at = end;

        // Consecutive tables in the same face sequence are located by the
        // next `item_size = 4` descriptor.
        while at + 16 <= limit {
            let Some(relative) = memchr::memmem::find(&payload[at..limit], &[4, 0, 0, 0]) else {
                break;
            };
            at += relative;
            if let Some((next, next_end)) = parse_table(payload, at) {
                if next_end <= limit && !next.positions.is_empty() {
                    append_table(&next, &mut positions, &mut normals, &mut indices);
                    at = next_end;
                } else {
                    at += 4;
                }
            } else {
                at += 4;
            }
        }
    }

    if indices.is_empty() {
        return Ok(None);
    }
    // Drop normals that don't cover every vertex; a partial normal lane is unusable.
    let normals = if normals.len() == positions.len() { normals } else { Vec::new() };
    Ok(Some(Mesh { positions, normals, indices }))
}

fn append_table(table: &Table, positions: &mut Vec<[f64; 3]>, normals: &mut Vec<[f64; 3]>, indices: &mut Vec<u32>) {
    let base = u32::try_from(positions.len()).unwrap_or(u32::MAX);
    positions.extend_from_slice(&table.positions);
    if normals.len() == positions.len() - table.positions.len() {
        normals.extend_from_slice(&table.normals);
    }
    expand_strips(table, base, indices);
}
