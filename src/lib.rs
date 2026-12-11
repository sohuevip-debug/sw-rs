//! `sw-rs` — a pure-Rust reader for SolidWorks `.sldprt` / `.sldasm` files.
//!
//! It reads the **display tessellation** that SolidWorks bakes into the file
//! and returns it as a plain triangle mesh in millimetres. There is no
//! dependency on any CAD kernel, and no exact B-rep / feature / PMI data is
//! transferred — only what the application actually displays.
//!
//! ```no_run
//! use std::path::Path;
//! let model = sw_rs::read_file(Path::new("part.SLDPRT"))?;
//! println!("{}: {} triangles", model.name, model.mesh().triangle_count());
//! # Ok::<(), String>(())
//! ```
//!
//! # Why display lists, not part references
//!
//! A `.sldasm` normally stores a component tree whose leaves name sibling
//! `.sldprt` files. Many real assemblies break that model:
//!
//! - **virtual components** are embedded in `VirtualComp/<name>` sections and
//!   have no sibling file;
//! - **flexible sub-assemblies** have no static placement;
//! - files are routinely moved without their references.
//!
//! In every case SolidWorks has already baked the fully-placed, visible
//! display mesh into the assembly's own `Contents/DisplayLists`. Reading that
//! section gives the same picture the user sees, regardless of whether the
//! referenced parts are still reachable. `assembly::plan` is exposed for
//! callers that need the instance tree as metadata.

pub mod appearance;
pub mod assembly;
pub mod container;
pub mod display;
pub mod keywords;
pub mod ole;
pub mod preview;
pub mod tessellate;
pub mod xb;
pub mod zlb;

/// Re-export of the pure-Rust exact B-rep type produced by the X_B path.
pub use parasolid_core::brep::BrepModel;

/// Re-export of the vendored Parasolid reader so downstream crates can reach
/// the full B-rep type set without depending on `parasolid-core` themselves.
pub use parasolid_core;

use std::path::Path;

/// Length unit of every coordinate emitted by this crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    Millimeter,
}

/// A triangle mesh. Positions and normals are in millimetres; indices are
/// triplets into `positions`. `normals`, when present, is parallel to
/// `positions`.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub positions: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub indices: Vec<u32>,
}

impl Mesh {
    /// Number of triangles (`indices.len() / 3`).
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Axis-aligned bounds, or `None` for an empty mesh.
    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        if self.positions.is_empty() {
            return None;
        }
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for point in &self.positions {
            for axis in 0..3 {
                lo[axis] = lo[axis].min(point[axis]);
                hi[axis] = hi[axis].max(point[axis]);
            }
        }
        Some((lo, hi))
    }
}

/// A parsed SolidWorks document.
#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub unit: Unit,
    mesh: Mesh,
    /// Exact B-reps recovered from Parasolid X_B streams, when the file had no
    /// baked display tessellation (legacy parts). Empty for display-mesh parts.
    pub brep: Vec<BrepModel>,
    /// Component instance tree, when the input is an assembly whose XML tree
    /// could be parsed. Geometry never depends on this being present.
    pub assembly_tree: Option<assembly::AssemblyNode>,
    /// Appearance records found in the document. The first entry normally
    /// describes the geometry carried by the display list.
    pub appearances: Vec<appearance::Appearance>,
    /// Document metadata: configurations and the feature tree.
    pub keywords: Option<keywords::Keywords>,
    /// Embedded preview image, when the document carries one.
    pub preview: Option<preview::Preview>,
    /// Non-fatal notes about what was or was not transferred.
    pub diagnostics: Vec<String>,
}

impl Model {
    pub fn mesh(&self) -> &Mesh {
        &self.mesh
    }

    /// True when this document carries exact B-rep geometry (X_B path).
    pub fn has_brep(&self) -> bool {
        !self.brep.is_empty()
    }

    /// The document's dominant appearance, if any was recorded.
    pub fn dominant_appearance(&self) -> Option<&appearance::Appearance> {
        self.appearances.first()
    }
}

const MAX_INPUT_BYTES: usize = 512 << 20;

/// Read a `.sldprt` / `.sldasm` file from disk.
pub fn read_file(path: &Path) -> Result<Model, String> {
    let name = path.file_name().and_then(|v| v.to_str()).unwrap_or_default().to_string();
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    read_bytes(&bytes, &name)
}

/// Read a document from memory. `name` is used for diagnostics only.
pub fn read_bytes(bytes: &[u8], name: &str) -> Result<Model, String> {
    if bytes.len() > MAX_INPUT_BYTES {
        return Err(format!("{name}: exceeds the 512 MiB input limit"));
    }
    // SolidWorks 2016-2019 wrote a plain OLE compound document; later
    // versions use their own block container.
    if ole::is_compound_document(bytes) {
        let streams = ole::read_streams(bytes)
            .map_err(|e| format!("{name}: {e}"))?
            .ok_or_else(|| format!("{name}: not a compound document"))?;
        return read_ole_document(streams, name);
    }
    let sections = container::read_sections(bytes)?;
    read_from_sections(sections, name)
}

/// Read a legacy OLE-based document.
///
/// The compound document holds the same logical sections as the block
/// container, except that streams whose name ends in `__ZLB` carry a ZLB
/// envelope around the payload.
fn read_ole_document(streams: Vec<ole::Stream>, name: &str) -> Result<Model, String> {
    let mut sections = Vec::new();
    for stream in streams {
        let payload = if stream.name.ends_with("__ZLB") {
            match zlb::decompress(&stream.data) {
                Some(inner) => inner,
                None => stream.data,
            }
        } else {
            stream.data
        };
        sections.push(container::Section { name: stream.name, payload });
    }
    let mut model = read_from_sections(sections, name)?;
    model.diagnostics.insert(
        0,
        "read a legacy OLE compound-document container (SolidWorks 2016-2019 layout).".into(),
    );
    Ok(model)
}

/// Read a document from already-inflated sections (e.g. an embedded virtual
/// component). This is the single geometry code path for both parts and
/// assemblies.
pub fn read_from_sections(sections: Vec<container::Section>, name: &str) -> Result<Model, String> {
    let display = sections.iter()
        .find(|s| s.name.eq_ignore_ascii_case("Contents/DisplayLists"))
        .map(|s| s.payload.as_slice());

    // Appearance records and metadata are optional; collect them from every
    // section because SolidWorks spreads them across the display list, the
    // configuration store and the third-party store.
    let mut appearances = Vec::new();
    for section in &sections {
        appearances.extend(appearance::parse_visual_properties(&section.payload));
    }
    let keywords = sections
        .iter()
        .find(|s| {
            s.name.eq_ignore_ascii_case("swXmlContents/KeyWords")
                || s.name.eq_ignore_ascii_case("KeyWords")
                || s.name.eq_ignore_ascii_case("Contents/KeyWords")
        })
        .and_then(|s| keywords::parse_keywords(&s.payload));
    let preview = preview::select_preview(
        &sections
            .iter()
            .filter(|s| {
                let name = s.name.to_ascii_lowercase();
                name == "preview" || name == "previewpng"
                    || name == "contents/preview" || name == "contents/previewpng"
            })
            .map(|s| s.payload.as_slice())
            .collect::<Vec<_>>(),
    );

    let Some(display) = display else {
        // No baked tessellation: recover the exact B-rep from Parasolid X_B.
        // This is the normal case for legacy (e.g. SW2011) parts.
        let result = xb::read_brep(&sections).map_err(|e| format!("{name}: {e}"))?;
        let solids = result.solids();
        let faces = result.faces();
        let mut diagnostics = vec![format!(
            "recovered {solids} B-rep bodies / {faces} faces from {} Parasolid X_B stream(s) (exact geometry, no display mesh).",
            result.stream_count
        )];
        diagnostics.extend(result.diagnostics);
        return Ok(Model {
            name: name.to_string(),
            unit: Unit::Millimeter,
            mesh: Mesh::default(),
            brep: result.models,
            assembly_tree: None,
            appearances,
            keywords,
            preview,
            diagnostics,
        });
    };

    let mesh = display::parse_display_lists(display)?
        .ok_or_else(|| format!("{name}: display list has no readable face tables"))?;
    let triangles = mesh.triangle_count();

    // The instance tree is metadata only. A broken/unreachable reference must
    // never fail the geometry read.
    let assembly_tree = sections.iter()
        .find(|s| s.name.eq_ignore_ascii_case("swXmlContents/COMPINSTANCETREE"))
        .and_then(|s| assembly::plan(&s.payload, None).ok());

    let mut diagnostics = vec![format!(
        "read {triangles} display triangles from the baked display list (units: mm)."
    )];
    if assembly_tree.is_none()
        && sections.iter().any(|s| s.name.eq_ignore_ascii_case("swXmlContents/COMPINSTANCETREE"))
    {
        diagnostics.push("assembly instance tree could not be parsed; geometry is unaffected.".into());
    }
    if !appearances.is_empty() {
        let first = &appearances[0];
        diagnostics.push(format!(
            "read {} appearance record(s); primary colour #{:02X}{:02X}{:02X} ({}).",
            appearances.len(),
            first.rgb[0],
            first.rgb[1],
            first.rgb[2],
            if first.name.is_empty() { "unnamed material" } else { &first.name }
        ));
    }
    if let Some(keywords) = &keywords {
        diagnostics.push(format!(
            "read {} configuration(s) and {} feature(s) from the document metadata.",
            keywords.configurations.len(),
            keywords.features.len()
        ));
    }

    Ok(Model {
        name: name.to_string(),
        unit: Unit::Millimeter,
        mesh,
        brep: Vec::new(),
        assembly_tree,
        appearances,
        keywords,
        preview,
        diagnostics,
    })
}

/// Count nodes in an assembly tree (including the root).
pub fn tree_node_count(node: Option<&assembly::AssemblyNode>) -> usize {
    node.map_or(0, |n| 1 + n.children.iter().map(|c| tree_node_count(Some(c))).sum::<usize>())
}
