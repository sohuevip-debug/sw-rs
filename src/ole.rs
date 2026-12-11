//! Minimal reader for the OLE compound document (CFB) container.
//!
//! SolidWorks used a plain compound document for `.sldprt` / `.sldasm`
//! between roughly 2016 and 2019, before it moved to its own block
//! container. The compound document format is a small, well-specified
//! structure:
//!
//! - a 512-byte header naming the sector size and the first directory sector;
//! - a FAT sector chain describing the allocation of every sector;
//! - a directory whose entries name the streams;
//! - a mini-FAT for streams shorter than the mini-stream cutoff.
//!
//! Only stream extraction is implemented here; the reader returns the raw
//! bytes of every named stream so the regular section-based decoders can
//! work on them.

use std::collections::HashMap;

/// Compound document magic.
const MAGIC: &[u8] = &[0xd0, 0xcf, 0x11, 0xe0, 0xa1, 0xb1, 0x1a, 0xe1];

/// Sector numbers are addressed through this sentinel value.
const FREE_SECTOR: u32 = 0xffff_ffff;
const END_OF_CHAIN: u32 = 0xffff_fffe;
const FAT_SECTOR: u32 = 0xffff_fffd;
const DIFAT_SECTOR: u32 = 0xffff_fffc;

/// A named stream inside the compound document.
#[derive(Clone, Debug)]
pub struct Stream {
    pub name: String,
    pub data: Vec<u8>,
}

/// True when the bytes start with the compound document magic.
pub fn is_compound_document(bytes: &[u8]) -> bool {
    bytes.starts_with(MAGIC)
}

/// Read every stream of a compound document.
///
/// Returns an error for a malformed document; a document that is not a
/// compound document at all returns `Ok(None)`.
pub fn read_streams(bytes: &[u8]) -> Result<Option<Vec<Stream>>, String> {
    if !is_compound_document(bytes) {
        return Ok(None);
    }
    if bytes.len() < 512 {
        return Err("compound document: truncated header".into());
    }

    let sector_shift = u16::from_le_bytes([bytes[30], bytes[31]]);
    let mini_shift = u16::from_le_bytes([bytes[32], bytes[33]]);
    if !(6..=16).contains(&sector_shift) || !(2..=16).contains(&mini_shift) {
        return Err("compound document: unsupported sector size".into());
    }
    let sector_size = 1usize << sector_shift;
    let mini_sector_size = 1usize << mini_shift;

    let directory_start = u32::from_le_bytes([bytes[48], bytes[49], bytes[50], bytes[51]]) as usize;
    let mini_cutoff = u32::from_le_bytes([bytes[56], bytes[57], bytes[58], bytes[59]]) as usize;
    let mini_fat_start = u32::from_le_bytes([bytes[60], bytes[61], bytes[62], bytes[63]]) as usize;
    let mini_fat_count = u32::from_le_bytes([bytes[64], bytes[65], bytes[66], bytes[67]]) as usize;
    let difat_start = u32::from_le_bytes([bytes[68], bytes[69], bytes[70], bytes[71]]) as usize;
    let difat_count = u32::from_le_bytes([bytes[72], bytes[73], bytes[74], bytes[75]]) as usize;

    // Sector 0 starts at byte 512.
    let sector_at = |index: usize| -> Option<&[u8]> {
        let start = 512 + index * sector_size;
        bytes.get(start..start + sector_size)
    };

    // The DIFAT lists the FAT sectors: 109 entries in the header, then
    // chains of additional DIFAT sectors.
    let mut fat_sectors: Vec<usize> = Vec::new();
    for index in 0..109usize {
        let at = 76 + index * 4;
        let value = u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
        if value as usize >= FREE_SECTOR as usize {
            break;
        }
        fat_sectors.push(value as usize);
    }
    let mut difat: u32 = difat_start as u32;
    let mut difat_guard = 0usize;
    while difat as usize != FREE_SECTOR as usize && difat_guard < difat_count.max(1) && difat_guard < 1 << 20 {
        let Some(sector) = sector_at(difat as usize) else { break };
        let entries = sector_size / 4;
        for index in 0..entries {
            let at = index * 4;
            let value = u32::from_le_bytes([sector[at], sector[at + 1], sector[at + 2], sector[at + 3]]);
            if value as usize >= FREE_SECTOR as usize {
                continue;
            }
            fat_sectors.push(value as usize);
        }
        let last = entries - 1;
        let at = last * 4;
        difat = u32::from_le_bytes([
            sector[at],
            sector[at + 1],
            sector[at + 2],
            sector[at + 3],
        ]);
        difat_guard += 1;
    }
    // Build the FAT.
    let mut fat: Vec<u32> = Vec::with_capacity(fat_sectors.len() * sector_size / 4);
    for sector in &fat_sectors {
        let Some(block) = sector_at(*sector) else { continue };
        for chunk in block.chunks_exact(4) {
            fat.push(u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
        }
    }
    if fat.is_empty() {
        return Err("compound document: empty allocation table".into());
    }

    // Follow a sector chain and concatenate its contents.
    let chain_bytes = |start: usize, limit: usize| -> Vec<u8> {
        let mut out = Vec::new();
        let mut sector = start as usize;
        let mut guard = 0usize;
        while sector < fat.len() && guard < limit {
            let value = fat[sector];
            if value == END_OF_CHAIN || value == FREE_SECTOR || value == FAT_SECTOR || value == DIFAT_SECTOR {
                break;
            }
            if let Some(block) = sector_at(sector) {
                out.extend_from_slice(block);
            }
            sector = value as usize;
            guard += 1;
        }
        out
    };

    // Directory entries: 128 bytes each.
    let directory = chain_bytes(directory_start, fat.len() + 8);
    let mut entries: Vec<DirectoryEntry> = Vec::new();
    for chunk in directory.chunks_exact(128) {
        entries.push(DirectoryEntry::parse(chunk));
    }
    if entries.is_empty() {
        return Err("compound document: empty directory".into());
    }

    // The root entry holds the mini-stream.
    let root = &entries[0];
    let mini_stream = chain_bytes(root.start, fat.len() + 8);
    let mini_fat_bytes = chain_bytes(mini_fat_start, fat.len() + 8);
    let mut mini_fat: Vec<u32> = Vec::with_capacity(mini_fat_bytes.len() / 4);
    for chunk in mini_fat_bytes.chunks_exact(4) {
        mini_fat.push(u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
    }

    let mini_chain_bytes = |start: usize| -> Vec<u8> {
        let mut out = Vec::new();
        let mut sector = start;
        let mut guard = 0usize;
        while sector < mini_fat.len() && guard < mini_fat.len() {
            let value = mini_fat[sector];
            if value == END_OF_CHAIN || value == FREE_SECTOR {
                break;
            }
            let at = sector * mini_sector_size;
            if let Some(block) = mini_stream.get(at..at + mini_sector_size) {
                out.extend_from_slice(block);
            }
            sector = value as usize;
            guard += 1;
        }
        out
    };

    let mut streams = Vec::new();
    for entry in &entries[1..] {
        if entry.kind != 2 || entry.name.is_empty() {
            continue;
        }
        let mut data = if entry.size < mini_cutoff as u64 && !mini_fat.is_empty() {
            mini_chain_bytes(entry.start)
        } else {
            chain_bytes(entry.start, fat.len() + 8)
        };
        if data.len() as u64 > entry.size {
            data.truncate(entry.size as usize);
        }
        streams.push(Stream { name: entry.name.clone(), data });
    }
    let _ = mini_cutoff;
    let _ = mini_fat_count;
    let _ = difat_count;
    Ok(Some(streams))
}

/// One directory entry of the compound document.
struct DirectoryEntry {
    name: String,
    kind: u8,
    start: usize,
    size: u64,
}

impl DirectoryEntry {
    fn parse(chunk: &[u8]) -> Self {
        // The name is UTF-16LE in the first 64 bytes; the length field at
        // offset 64 counts bytes including the terminating null.
        let name_bytes = u16::from_le_bytes([chunk[64], chunk[65]]) as usize;
        let name_units = name_bytes.saturating_sub(2) / 2;
        let units: Vec<u16> = chunk
            .get(..(name_units * 2).min(64))
            .unwrap_or_default()
            .chunks_exact(2)
            .map(|pair| u16::from_le_bytes([pair[0], pair[1]]))
            .collect();
        let name = String::from_utf16_lossy(&units);
        let kind = chunk.get(66).copied().unwrap_or(0);
        let start = u32::from_le_bytes([chunk[116], chunk[117], chunk[118], chunk[119]]) as usize;
        let size = u64::from_le_bytes([
            chunk[120], chunk[121], chunk[122], chunk[123], chunk[124], chunk[125], chunk[126],
            chunk[127],
        ]);
        Self { name, kind, start, size }
    }
}

/// Index the streams of a compound document by name.
pub fn streams_by_name(streams: Vec<Stream>) -> HashMap<String, Vec<u8>> {
    streams.into_iter().map(|s| (s.name, s.data)).collect()
}
