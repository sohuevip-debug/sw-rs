//! Extract Parasolid X_B streams from a SolidWorks part and map them to an
//! exact B-rep. Used for legacy parts that carry no baked display tessellation.
//!
//! Two container framings are understood, both taken verbatim from the
//! SolidWorks on-disk layout:
//!
//! * **Partition** (`Contents/Config-N-Partition`, `...-GhostPartition`):
//!   `[u32 length][16-byte MAGIC][ (u32 size, u32 compressed, zlib member)* ][padding]`.
//!   Each decompressed member is concatenated; the result starts with `PS\0\0`.
//! * **Imported cache** (`Config-N-FeatureBodies/LocalBodies`):
//!   `[u32 1][ff fe ff][u8 name_len][UTF-16 name][u32 count]
//!    [ body records: [0][0][u32 outer][0][u32 wrapper][0] [zlib member] ]*`.
//!   Each `body record` re-enters the partition framing after being re-wrapped
//!   with a `u32` length prefix.
//!
//! Parsing itself is delegated to `parasolid-core`, which is a pure-Rust,
//! kernel-free X_B reader (MIT / Apache-2.0).

use std::io::Read;

use parasolid_core::brep::{BrepModel, map_xb_brep};
use parasolid_core::{
    BuiltinProfileCoverage, BuiltinProfileRegistry, BuiltinSchemaProfile, DocumentLimits,
    InMemorySchemaProvider, InspectionLimits, SchemaKey, SchemaProvider, SchemaProviderProvenance,
    SchemaTypeLookup, TypeDefinition, inspect_xb, parse_xb,
};

use crate::container::Section;

/// A schema provider that combines compiled profile definitions with the
/// self-contained definitions embedded in the X_B file.
///
/// - Types from the classic 13006 base are returned as `Defined`, so the
///   file's embedded delta schemas decode against the right layout.
/// - Unknown types are reported `Absent`, authorising a full self-contained
///   definition from the file.
///
/// The provenance deliberately mirrors the matching built-in profile so that
/// `map_xb_brep` selects the correct 13006 role mapping (by node type) instead
/// of the caller-supplied "named" mapping.
struct HybridProvider {
    defs: InMemorySchemaProvider,
    profile_id: String,
    revision: u32,
    selected_key: String,
    coverage: BuiltinProfileCoverage,
    profile_sha256: String,
}

impl HybridProvider {
    fn new(profile: &BuiltinSchemaProfile, key: &SchemaKey) -> Self {
        let provider_schema = key.provider_schema().to_string();
        let meta = profile.metadata();
        let mut defs = InMemorySchemaProvider::new();
        defs.add_schema(provider_schema.clone());
        // Supply base definitions as delta bases. The classic 13006 layout is
        // preferred; where it has no definition (e.g. mesh/polyline types) the
        // extended V30 / SolidWorks layouts fill the gaps. Standard definitions
        // are inserted last so they win for shared node types.
        // The classic 13006 base is the correct delta base for the topology,
        // curve and surface records these SolidWorks parts use. Types outside
        // that reviewed set stay absent and are decoded from the file.
        if let Ok(registry) = BuiltinProfileRegistry::compiled() {
            if let Ok(standard_key) = SchemaKey::parse("SCH_1300000_13006") {
                if let Some(standard) = registry.profile_for_key(&standard_key) {
                    for definition in standard.definitions() {
                        defs.insert(provider_schema.clone(), definition.clone());
                    }
                }
            }
        }
        Self {
            defs,
            profile_id: meta.profile_id.clone(),
            revision: meta.revision,
            selected_key: key.raw().to_string(),
            coverage: meta.coverage,
            profile_sha256: meta.profile_sha256.clone(),
        }
    }
}

impl SchemaProvider for HybridProvider {
    fn contains_schema(&self, schema: &str) -> bool {
        self.defs.contains_schema(schema)
    }

    fn type_definition(&self, schema: &str, node_type: u16) -> Option<&TypeDefinition> {
        self.defs.type_definition(schema, node_type)
    }

    fn lookup_type(&self, schema: &str, node_type: u16) -> SchemaTypeLookup<'_> {
        self.defs.lookup_type(schema, node_type)
    }

    fn supports_schema_key(&self, schema_key: &SchemaKey) -> bool {
        schema_key.raw() == self.selected_key && self.contains_schema(schema_key.provider_schema())
    }

    fn provenance(&self) -> SchemaProviderProvenance<'_> {
        SchemaProviderProvenance::Builtin {
            profile_id: &self.profile_id,
            profile_revision: self.revision,
            schema_key: &self.selected_key,
            coverage: self.coverage,
            profile_sha256: &self.profile_sha256,
        }
    }
}

/// 16-byte section magic that precedes every compressed geometry member.
const PARTITION_MAGIC: &[u8; 16] = &[
    0x23, 0x1d, 0xd5, 0x71, 0xda, 0x81, 0x48, 0xa2, 0xa8, 0x58, 0x98, 0xb2, 0x1b, 0x89, 0xef, 0x99,
];

const MAX_SECTION: usize = 128 << 20;

fn word(bytes: &[u8], at: usize) -> Result<usize, String> {
    let raw = bytes
        .get(at..at + 4)
        .ok_or("X_B: truncated framing word")?;
    let raw: [u8; 4] = raw
        .try_into()
        .map_err(|_| "X_B: framing word width".to_string())?;
    usize::try_from(u32::from_le_bytes(raw)).map_err(|e| e.to_string())
}

/// One X_B stream plus the section it came from (for diagnostics).
struct Stream {
    bytes: Vec<u8>,
    source: String,
}

/// Decompress all `PS\0\0` streams held in a partition-framed section.
fn geometry_streams(bytes: &[u8], source: &str) -> Result<Vec<Stream>, String> {
    if bytes.starts_with(b"PS\0\0") {
        return Ok(vec![Stream { bytes: bytes.to_vec(), source: source.into() }]);
    }
    let mut streams = Vec::new();
    let mut at = 0usize;
    let mut total = 0usize;
    while at < bytes.len() {
        let length = word(bytes, at)?;
        let end = at
            .checked_add(4)
            .and_then(|p| p.checked_add(length))
            .filter(|p| *p <= bytes.len())
            .ok_or("X_B: invalid partition extent")?;
        if length < 24 || bytes.get(at + 4..at + 20) != Some(PARTITION_MAGIC) {
            break; // trailing padding or a non-partition section
        }
        let mut frame = at + 20;
        let mut payload = Vec::new();
        let mut members = 0usize;
        while frame < end {
            let tail = &bytes[frame..end];
            if tail.iter().all(|b| *b == 0) {
                break;
            }
            members += 1;
            if members > 4096 || end - frame < 8 {
                return Err("X_B: invalid partition member count".into());
            }
            let size = word(bytes, frame)?;
            let compressed = word(bytes, frame + 4)?;
            total = total
                .checked_add(size)
                .filter(|n| *n <= MAX_SECTION)
                .ok_or("X_B: partition expansion exceeds limit")?;
            if size == 0 || compressed == 0 {
                return Err("X_B: empty partition member".into());
            }
            let start = frame + 8;
            frame = start
                .checked_add(compressed)
                .filter(|p| *p <= end)
                .ok_or("X_B: truncated partition member")?;
            let member = &bytes[start..frame];
            let mut decoder = flate2::bufread::ZlibDecoder::new(member);
            let before = payload.len();
            decoder
                .by_ref()
                .take((size + 1) as u64)
                .read_to_end(&mut payload)
                .map_err(|e| format!("X_B: partition zlib: {e}"))?;
            if payload.len() - before != size || decoder.total_in() != compressed as u64 {
                return Err("X_B: partition member size mismatch".into());
            }
        }
        if members == 0 || !payload.starts_with(b"PS\0\0") {
            return Err("X_B: partition contains no Parasolid stream".into());
        }
        streams.push(Stream { bytes: payload, source: source.into() });
        at = end;
    }
    Ok(streams)
}

/// Map one `PS\0\0` X_B stream to a B-rep. Returns an error with the stream's
/// schema key when the profile is unsupported.
fn map_stream(stream: &Stream) -> Result<BrepModel, String> {
    let header = inspect_xb(
        &stream.bytes,
        InspectionLimits { max_file_size: MAX_SECTION, max_string_bytes: 1 << 20 },
    )
    .map_err(|e| format!("{}: X_B header: {e}", stream.source))?;

    let key = SchemaKey::parse(&header.schema_key)
        .map_err(|e| format!("{}: schema key: {e}", stream.source))?;

    // Pick the compiled profile whose metadata will drive role selection in
    // `map_xb_brep`. Prefer an exact-key match; otherwise use the 13006 profile
    // matching this stream's provider schema (legacy SW2011 keys such as
    // SCH_3000310_30000_13006 fall here).
    let registry = BuiltinProfileRegistry::compiled().map_err(|e| e.to_string())?;
    let legacy_key = SchemaKey::parse("SCH_3000310_30000_13006").ok();
    let modern_key = SchemaKey::parse("SCH_3501251_35102_13006").ok();
    let profile = registry
        .profile_for_key(&key)
        .or_else(|| legacy_key.as_ref().and_then(|k| registry.profile_for_key(k)))
        .or_else(|| modern_key.as_ref().and_then(|k| registry.profile_for_key(k)))
        .ok_or_else(|| format!("{}: no profile metadata for schema {}", stream.source, header.schema_key))?;

    let provider = HybridProvider::new(profile, &key);

    let document = parse_xb(
        &stream.bytes,
        &provider,
        DocumentLimits {
            max_file_size: MAX_SECTION,
            max_nodes: 250_000,
            max_variable_elements: 1_000_000,
            max_fields_per_type: 256,
            max_schema_types: 256,
            max_string_bytes: 1 << 20,
        },
    )
    .map_err(|e| format!("{}: X_B framing: {e} [kind={:?} offset={}]", stream.source, e.kind(), e.offset()))?;

    map_xb_brep(&document)
        .map_err(|e| format!("{}: X_B topology: {e}", stream.source))
}

/// Read every recoverable B-rep from a set of container sections.
///
/// The result carries one `BrepModel` per X_B stream that could be mapped.
/// Non-fatal per-stream problems are returned in `diagnostics`; a document
/// with at least one mapped body is a success.
pub fn read_brep(sections: &[Section]) -> Result<XbResult, String> {
    let (streams, mut diagnostics) = collect_streams(sections);

    if streams.is_empty() {
        return Err("no Parasolid X_B stream found in this document".into());
    }

    let mut models = Vec::new();
    for stream in &streams {
        match map_stream(stream) {
            Ok(model) => models.push(model),
            Err(e) => diagnostics.push(e),
        }
    }
    if models.is_empty() {
        return Err(format!(
            "no X_B stream could be mapped to a B-rep: {}",
            diagnostics.join("; ")
        ));
    }
    Ok(XbResult { models, diagnostics, stream_count: streams.len() })
}

/// Extract the raw Parasolid `PS\0\0` streams held by a document.
///
/// The bytes are the untouched binary transmit streams, which is what other
/// Parasolid tooling expects when it is handed an `.x_b` payload.
pub fn raw_streams(sections: &[Section]) -> Vec<(String, Vec<u8>)> {
    let (streams, _) = collect_streams(sections);
    streams.into_iter().map(|stream| (stream.source, stream.bytes)).collect()
}

/// Find every Parasolid stream in a set of container sections.
fn collect_streams(sections: &[Section]) -> (Vec<Stream>, Vec<String>) {
    let mut streams = Vec::new();
    let mut diagnostics = Vec::new();

    // Primary and ghost partitions (present in both legacy and modern parts).
    for sec in sections {
        let lower = sec.name.to_ascii_lowercase();
        if lower.contains("partition") && !lower.contains("resolved") {
            match geometry_streams(&sec.payload, &sec.name) {
                Ok(mut found) => streams.append(&mut found),
                Err(e) => {
                    // A broken partition must not abort other geometry sources.
                    if streams.is_empty() {
                        diagnostics.push(e);
                    }
                }
            }
        }
    }

    // Imported-body cache: legacy SW2011 parts store their solids here.
    // The cache adds a name/envelope prefix before the partition framing, so
    // locate each MAGIC directly rather than depending on that prefix layout.
    for sec in sections {
        let lower = sec.name.to_ascii_lowercase();
        if lower.contains("featurebodies") || lower.contains("localbodies") {
            let mut scan = 0usize;
            while let Some(rel) = sec.payload[scan..]
                .windows(PARTITION_MAGIC.len())
                .position(|w| w == PARTITION_MAGIC)
            {
                let magic_at = scan + rel;
                if magic_at >= 4 {
                    let at = magic_at - 4;
                    if let Ok(mut found) = geometry_streams(&sec.payload[at..], &sec.name) {
                        let before = streams.len();
                        streams.append(&mut found);
                        if streams.len() > before {
                            scan = magic_at + PARTITION_MAGIC.len();
                            continue;
                        }
                    }
                }
                scan = magic_at + PARTITION_MAGIC.len();
            }
        }
    }

    (streams, diagnostics)
}

/// Result of an X_B read.
pub struct XbResult {
    pub models: Vec<BrepModel>,
    pub diagnostics: Vec<String>,
    pub stream_count: usize,
}

impl XbResult {
    pub fn solids(&self) -> usize {
        self.models.iter().map(|m| m.bodies.len()).sum()
    }

    pub fn faces(&self) -> usize {
        self.models.iter().map(|m| m.faces.len()).sum()
    }
}
