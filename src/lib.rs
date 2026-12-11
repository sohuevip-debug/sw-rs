//! `sw-rs` — a pure-Rust reader for SolidWorks `.sldprt` / `.sldasm` files.
//!
//! It reads the **display tessellation** that SolidWorks bakes into the file
//! and returns it as a plain triangle mesh in millimetres. There is no
//! dependency on any CAD kernel, and no exact B-rep / feature / PMI data is
//! transferred — only what the application actually displays.
//!
//! ```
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

pub mod assembly;
pub mod container;
pub mod display;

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
    /// Component instance tree, when the input is an assembly whose XML tree
    /// could be parsed. Geometry never depends on this being present.
    pub assembly_tree: Option<assembly::AssemblyNode>,
    /// Non-fatal notes about what was or was not transferred.
    pub diagnostics: Vec<String>,
}

impl Model {
    pub fn mesh(&self) -> &Mesh {
        &self.mesh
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
    let sections = container::read_sections(bytes)?;
    read_from_sections(sections, name)
}

/// Read a document from already-inflated sections (e.g. an embedded virtual
/// component). This is the single geometry code path for both parts and
/// assemblies.
pub fn read_from_sections(sections: Vec<container::Section>, name: &str) -> Result<Model, String> {
    let display = sections.iter()
        .find(|s| s.name.eq_ignore_ascii_case("Contents/DisplayLists"))
        .map(|s| s.payload.as_slice());

    let Some(display) = display else {
        let has_x_b = sections.iter().any(|s| {
            s.name.contains("FeatureBodies") || s.name.contains("LocalBodies")
        });
        return Err(format!(
            "{name}: no display mesh. This file stores geometry only as a Parasolid X_B body{}; \
             open its STEP/XT export or save it with a display list in SolidWorks.",
            if has_x_b { " (legacy or kernel-only part)" } else { "" }
        ));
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

    Ok(Model {
        name: name.to_string(),
        unit: Unit::Millimeter,
        mesh,
        assembly_tree,
        diagnostics,
    })
}

/// Count nodes in an assembly tree (including the root).
pub fn tree_node_count(node: Option<&assembly::AssemblyNode>) -> usize {
    node.map_or(0, |n| 1 + n.children.iter().map(|c| tree_node_count(Some(c))).sum::<usize>())
}
