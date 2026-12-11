//! Preview images embedded in a SolidWorks document.
//!
//! SolidWorks stores a rendered preview in up to two sections:
//!
//! - `PreviewPNG` — a ready-to-use PNG file;
//! - `Preview` — a Windows DIB, either a plain uncompressed bitmap or an
//!   8-bit RLE8-compressed one, sometimes prefixed by its own byte length.
//!
//! Both forms are normalised to PNG bytes here so callers never have to know
//! which one the document happened to carry.

/// A preview image recovered from the document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Preview {
    /// Image bytes. Always PNG when the source was PNG or a DIB.
    pub png: Vec<u8>,
    /// Pixel width of the source image.
    pub width: u32,
    /// Pixel height of the source image.
    pub height: u32,
}

/// PNG signature.
const PNG_MAGIC: &[u8] = b"\x89PNG\r\n\x1a\n";

/// `BITMAPINFOHEADER` size for a plain DIB.
const DIB_HEADER_BYTES: usize = 40;

/// Extract a preview image from a section payload.
///
/// Returns `None` when the payload is not a recognised image.
pub fn parse_preview(payload: &[u8]) -> Option<Preview> {
    if payload.starts_with(PNG_MAGIC) {
        let (width, height) = png_dimensions(payload).unwrap_or((0, 0));
        return Some(Preview { png: payload.to_vec(), width, height });
    }
    dib_preview(payload)
}

/// True when the payload is a PNG file.
pub fn is_png(payload: &[u8]) -> bool {
    payload.starts_with(PNG_MAGIC)
}

/// Pick the best preview out of a document's candidate section payloads.
///
/// `PreviewPNG` is a plain PNG while `Preview` is a DIB that may need
/// decoding, so a PNG payload always wins.
pub fn select_preview(payloads: &[&[u8]]) -> Option<Preview> {
    for payload in payloads {
        if is_png(payload) {
            if let Some(preview) = parse_preview(payload) {
                return Some(preview);
            }
        }
    }
    for payload in payloads {
        if let Some(preview) = parse_preview(payload) {
            return Some(preview);
        }
    }
    None
}

/// Read the width and height out of a PNG's IHDR chunk.
fn png_dimensions(png: &[u8]) -> Option<(u32, u32)> {
    if png.len() < 24 || &png[12..16] != b"IHDR" {
        return None;
    }
    let width = u32::from_be_bytes([png[16], png[17], png[18], png[19]]);
    let height = u32::from_be_bytes([png[20], png[21], png[22], png[23]]);
    Some((width, height))
}

/// Decode a DIB payload, with or without a leading byte-length prefix.
fn dib_preview(payload: &[u8]) -> Option<Preview> {
    // Some documents prefix the DIB with its own length; strip it.
    let body = if payload.len() > DIB_HEADER_BYTES && payload[0..4] != [0x28, 0x00, 0x00, 0x00]
        && u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) as usize
            == payload.len() - 4
    {
        &payload[4..]
    } else {
        payload
    };
    if body.len() < DIB_HEADER_BYTES || body[0..4] != [0x28, 0x00, 0x00, 0x00] {
        return None;
    }
    let width = i32::from_le_bytes([body[4], body[5], body[6], body[7]]);
    let height = i32::from_le_bytes([body[8], body[9], body[10], body[11]]);
    let bpp = u16::from_le_bytes([body[14], body[15]]);
    let compression = u32::from_le_bytes([body[16], body[17], body[18], body[19]]);
    if width <= 0 || height == 0 {
        return None;
    }
    // A negative height means the rows are stored top-down.
    let flip = height > 0;
    let width = width as u32;
    let height = height.unsigned_abs();

    let rgb = match (bpp, compression) {
        (24 | 32, 0) => dib_rgb(width, height, bpp, &body[DIB_HEADER_BYTES..], flip),
        (8, 1) => {
            let palette_bytes = u32::from_le_bytes([body[32], body[33], body[34], body[35]]) as usize;
            let entries = if palette_bytes == 0 { 256 } else { palette_bytes / 4 };
            let palette_end = DIB_HEADER_BYTES + entries * 4;
            let palette = body
                .get(DIB_HEADER_BYTES..palette_end)?
                .chunks_exact(4)
                .map(|c| [c[2], c[1], c[0]])
                .collect::<Vec<_>>();
            rle8_rgb(&palette, width, height, body.get(palette_end..)?, flip)
        }
        _ => None,
    }?;
    let png = rgb_to_png(width, height, &rgb)?;
    Some(Preview { png, width, height })
}

/// Convert an uncompressed 24/32-bit DIB into top-down RGB bytes.
fn dib_rgb(width: u32, height: u32, bpp: u16, pixels: &[u8], flip: bool) -> Option<Vec<u8>> {
    let bytes_per_pixel = (bpp / 8) as usize;
    let row_bytes = width as usize * bytes_per_pixel;
    let padded = row_bytes.div_ceil(4) * 4;
    if pixels.len() < padded * height as usize {
        return None;
    }
    let mut rgb = Vec::with_capacity(row_bytes / bytes_per_pixel * 3 * height as usize);
    for row in 0..height as usize {
        let source_row = if flip { height as usize - 1 - row } else { row };
        let line = pixels.get(source_row * padded..source_row * padded + row_bytes)?;
        for pixel in line.chunks_exact(bytes_per_pixel) {
            rgb.extend_from_slice(&[pixel[2], pixel[1], pixel[0]]);
        }
    }
    Some(rgb)
}

/// Decode a BI_RLE8-compressed 8-bit DIB into top-down RGB bytes.
fn rle8_rgb(palette: &[[u8; 3]], width: u32, height: u32, data: &[u8], flip: bool) -> Option<Vec<u8>> {
    let w = width as usize;
    let h = height as usize;
    let mut rgb = vec![0u8; w * h * 3];
    let mut x = 0usize;
    let mut y = 0usize;
    let mut at = 0usize;
    while at < data.len() {
        let count = data[at];
        at += 1;
        if count > 0 {
            // Encoded run: `count` pixels of one palette index.
            let value = *data.get(at)?;
            at += 1;
            let colour = palette.get(value as usize).copied().unwrap_or([0, 0, 0]);
            for _ in 0..count {
                if x < w && y < h {
                    let row = if flip { h - 1 - y } else { y };
                    let offset = (row * w + x) * 3;
                    rgb[offset..offset + 3].copy_from_slice(&colour);
                }
                x += 1;
            }
            continue;
        }
        // Escape code.
        let code = *data.get(at)?;
        at += 1;
        match code {
            0 => {
                // End of line.
                x = 0;
                y += 1;
            }
            1 => break, // End of bitmap.
            2 => {
                // Delta.
                let dx = *data.get(at)? as usize;
                let dy = *data.get(at)? as usize;
                at += 2;
                x += dx;
                y += dy;
            }
            n => {
                // Absolute mode: `n` literal pixels, padded to a word.
                let n = n as usize;
                for k in 0..n {
                    let value = *data.get(at + k)?;
                    let colour = palette.get(value as usize).copied().unwrap_or([0, 0, 0]);
                    if x < w && y < h {
                        let row = if flip { h - 1 - y } else { y };
                        let offset = (row * w + x) * 3;
                        rgb[offset..offset + 3].copy_from_slice(&colour);
                    }
                    x += 1;
                }
                at += n;
                if n % 2 == 1 {
                    at += 1; // Word alignment.
                }
            }
        }
    }
    Some(rgb)
}

/// Wrap top-down RGB bytes in a PNG container.
///
/// A minimal writer (IHDR + IDAT + IEND) keeps the crate free of an image
/// dependency.
fn rgb_to_png(width: u32, height: u32, rgb: &[u8]) -> Option<Vec<u8>> {
    if width == 0 || height == 0 || rgb.len() != width as usize * height as usize * 3 {
        return None;
    }
    // Raw scanlines: one filter byte (0 = none) followed by the RGB triples.
    let mut raw = Vec::with_capacity((width as usize * 3 + 1) * height as usize);
    for row in rgb.chunks_exact(width as usize * 3) {
        raw.push(0);
        raw.extend_from_slice(row);
    }

    let mut out = Vec::with_capacity(raw.len() / 2);
    out.extend_from_slice(PNG_MAGIC);

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8-bit RGB, no interlace
    write_chunk(&mut out, b"IHDR", &ihdr);
    write_chunk(&mut out, b"IDAT", &zlib_store(&raw));
    write_chunk(&mut out, b"IEND", &[]);
    Some(out)
}

/// Append one PNG chunk (length, type, payload, CRC).
fn write_chunk(out: &mut Vec<u8>, kind: &[u8; 4], payload: &[u8]) {
    out.extend_from_slice(&(payload.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(payload);
    let mut hasher = crc32fast::Hasher::new();
    hasher.update(kind);
    hasher.update(payload);
    out.extend_from_slice(&hasher.finalize().to_be_bytes());
}

/// Wrap `data` in a zlib stream using stored (uncompressed) deflate blocks.
fn zlib_store(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + data.len() / 65535 * 5 + 16);
    // CMF: deflate with a 32 KiB window. FLG is chosen so the two header
    // bytes form a multiple of 31.
    out.push(0x78);
    out.push(0x01);
    if data.is_empty() {
        out.extend_from_slice(&[0x01, 0x00, 0x00, 0xff, 0xff]);
    }
    let mut at = 0usize;
    while at < data.len() {
        let chunk = (data.len() - at).min(65535);
        let last = if at + chunk == data.len() { 1u8 } else { 0u8 };
        out.push(last);
        out.extend_from_slice(&(chunk as u16).to_le_bytes());
        out.extend_from_slice(&(!(chunk as u16)).to_le_bytes());
        out.extend_from_slice(&data[at..at + chunk]);
        at += chunk;
    }
    // Adler-32 checksum.
    let (mut a, mut b) = (1u32, 0u32);
    for byte in data {
        a = (a + u32::from(*byte)) % 65521;
        b = (b + a) % 65521;
    }
    out.extend_from_slice(&((b << 16) | a).to_be_bytes());
    out
}
