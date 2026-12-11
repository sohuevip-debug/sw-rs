//! Bounded reader for the SolidWorks assembly component-instance tree.
//!
//! Mirrors the `.sldasm` `swXmlContents/COMPINSTANCETREE` parser: a sibling
//! reference tree with rigid column-major placements in metres (converted to
//! millimetres here). File paths from the source are reduced to a bare sibling
//! name so no external file is opened from XML content.

use std::collections::{BTreeMap, BTreeSet};

use quick_xml::events::Event;
use quick_xml::Reader;

const MAX_NODES: usize = 10_000;
const IDENTITY: [[f64; 4]; 4] = [
    [1., 0., 0., 0.],
    [0., 1., 0., 0.],
    [0., 0., 1., 0.],
    [0., 0., 0., 1.],
];

/// One node of the assembly instance tree.
#[derive(Clone, Debug)]
pub struct AssemblyNode {
    pub name: String,
    /// Bare sibling file name (path stripped).
    pub file: String,
    pub configuration: String,
    /// Column-major rigid transform, millimetres, relative to the parent.
    pub transform: [[f64; 4]; 4],
    pub hidden: bool,
    /// Whether the reference is a flexible (motion) sub-assembly. Its stored
    /// `swTransform` is the last saved solved placement; consumers may choose
    /// to render it as-is instead of refusing the whole assembly.
    pub flexible: bool,
    pub children: Vec<AssemblyNode>,
}

#[derive(Default)]
struct Model {
    file: String,
    configuration: String,
    references: Vec<BTreeMap<String, String>>,
}

fn sibling(path: &str) -> Result<String, String> {
    let name = path.rsplit(['/', '\\']).next().unwrap_or_default();
    // Virtual components are referenced through a scratch directory and carry
    // the instance name in front of a `^` separator, e.g. `1^jack.SLDPRT`.
    // The real sibling file is the part after the separator.
    let name = match name.rsplit_once('^') {
        Some((_, file)) if !file.is_empty() => file,
        _ => name,
    };
    if name.is_empty()
        || name.len() > 512
        || name.contains([':', '\0'])
        || name == "."
        || name == ".."
    {
        return Err("SLDASM: invalid reference file name".into());
    }
    if !["sldprt", "sldasm", "step", "stp"].iter().any(|ext| {
        name.rsplit_once('.').is_some_and(|(_, e)| e.eq_ignore_ascii_case(ext))
    }) {
        return Err(format!("SLDASM: unsupported reference {name}"));
    }
    Ok(name.to_string())
}

fn matrix(text: Option<&String>) -> Result<[[f64; 4]; 4], String> {
    let Some(text) = text else { return Ok(IDENTITY) };
    let values = text.split_whitespace().map(str::parse::<f64>).collect::<Result<Vec<_>, _>>()
        .map_err(|_| "SLDASM: invalid transform")?;
    if values.len() != 16 || values.iter().any(|v| !v.is_finite() || v.abs() > 1e9) {
        return Err("SLDASM: invalid transform".into());
    }
    let mut m = IDENTITY;
    for (col, chunk) in m.iter_mut().zip(values.chunks_exact(4)) {
        col.copy_from_slice(chunk);
    }
    let dot = |a: usize, b: usize| (0..3).map(|i| m[a][i] * m[b][i]).sum::<f64>();
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[1][0] * (m[0][1] * m[2][2] - m[0][2] * m[2][1])
        + m[2][0] * (m[0][1] * m[1][2] - m[0][2] * m[1][1]);
    if (0..3).any(|i| (0..3).any(|j| (dot(i, j) - f64::from(i == j)).abs() > 1e-6))
        || (det - 1.).abs() > 1e-6
        || (0..3).any(|i| m[i][3].abs() > 1e-12)
        || (m[3][3] - 1.).abs() > 1e-12
    {
        return Err("SLDASM: placement must be a rigid rotation and translation".into());
    }
    // Translation column is in metres; convert to millimetres.
    for value in m[3].iter_mut().take(3) {
        *value *= 1000.0;
    }
    Ok(m)
}

/// Parse the selected configuration's component tree from the XML payload.
pub fn plan(xml: &[u8], configuration: Option<&str>) -> Result<AssemblyNode, String> {
    let mut reader = Reader::from_reader(xml);
    reader.config_mut().trim_text(true);
    let mut files = BTreeMap::new();
    let mut models: BTreeMap<String, Model> = BTreeMap::new();
    let mut configs: Vec<BTreeMap<String, String>> = Vec::new();
    let mut current: Option<String> = None;
    let mut count = 0usize;
    let mut depth = 0usize;

    loop {
        let event = reader.read_event().map_err(|e| format!("SLDASM: component XML: {e}"))?;
        let is_empty = matches!(&event, Event::Empty(_));
        match event {
            Event::Start(e) | Event::Empty(e) => {
                count += 1;
                if count > MAX_NODES {
                    return Err("SLDASM: XML element limit exceeded".into());
                }
                if !is_empty {
                    depth += 1;
                    if depth > 64 {
                        return Err("SLDASM: XML depth limit exceeded".into());
                    }
                }
                let tag = e.local_name();
                let mut attrs = BTreeMap::new();
                for attribute in e.attributes() {
                    let attribute = attribute.map_err(|e| e.to_string())?;
                    let key = std::str::from_utf8(attribute.key.as_ref()).map_err(|e| e.to_string())?.to_string();
                    let value = String::from_utf8_lossy(&attribute.value).into_owned();
                    if key.len() > 128 || value.len() > 8192 || attrs.len() > 64 {
                        return Err("SLDASM: XML attribute limit exceeded".into());
                    }
                    if attrs.insert(key, value).is_some() {
                        return Err("SLDASM: duplicate XML attribute".into());
                    }
                }
                let get = |key: &str| attrs.get(key).cloned().ok_or_else(|| format!("SLDASM: missing {key}"));
                match tag.as_ref() {
                    b"swFile" => {
                        let id = get("id")?;
                        let name = sibling(&get("swPath")?)?;
                        if files.insert(id, name).is_some() {
                            return Err("SLDASM: duplicate file id".into());
                        }
                    }
                    b"swModel" => {
                        let id = get("id")?;
                        let model = Model {
                            file: get("swFileRef")?,
                            configuration: get("swConfigurationName")?,
                            references: Vec::new(),
                        };
                        if models.insert(id.clone(), model).is_some() {
                            return Err("SLDASM: duplicate model id".into());
                        }
                        if !is_empty {
                            current = Some(id);
                        }
                    }
                    b"swReference" => {
                        let model = current.as_ref().and_then(|id| models.get_mut(id))
                            .ok_or("SLDASM: occurrence outside a model")?;
                        model.references.push(attrs);
                    }
                    b"swConfiguration" => configs.push(attrs),
                    _ => {}
                }
            }
            Event::End(e) => {
                depth = depth.checked_sub(1).ok_or("SLDASM: malformed XML nesting")?;
                if e.local_name().as_ref() == b"swModel" {
                    current = None;
                }
            }
            Event::DocType(_) | Event::GeneralRef(_) => {
                return Err("SLDASM: XML entity declarations are not supported".into())
            }
            Event::Eof => break,
            _ => {}
        }
    }
    if depth != 0 {
        return Err("SLDASM: unclosed XML element".into());
    }
    let selected: Vec<_> = configs.iter().filter(|c| match configuration {
        Some(name) => c.get("swName").is_some_and(|n| n == name),
        None => c.get("swMostRecentConfiguration").is_some_and(|v| v == "YES"),
    }).collect();
    let [selected] = selected.as_slice() else {
        return Err("SLDASM: selected configuration is missing or ambiguous".into());
    };
    let root = selected.get("swModelRef").ok_or("SLDASM: selected root is missing")?;
    let mut stack = BTreeSet::new();
    let mut budget = MAX_NODES;
    expand(root, &files, &models, &mut stack, &mut budget, 0)
}

fn expand(
    id: &str,
    files: &BTreeMap<String, String>,
    models: &BTreeMap<String, Model>,
    stack: &mut BTreeSet<String>,
    budget: &mut usize,
    depth: usize,
) -> Result<AssemblyNode, String> {
    if depth > 32 || *budget == 0 {
        return Err("SLDASM: occurrence traversal limit exceeded".into());
    }
    *budget -= 1;
    if !stack.insert(id.to_string()) {
        return Err("SLDASM: cyclic component reference".into());
    }
    let model = models.get(id).ok_or("SLDASM: missing referenced model")?;
    let file = files.get(&model.file).ok_or("SLDASM: missing referenced file")?.clone();
    let mut children = Vec::new();
    for reference in &model.references {
        if reference.get("swSuppressed").is_some_and(|v| v == "YES") {
            continue;
        }
        let mut child = expand(
            reference.get("swModelRef").ok_or("SLDASM: occurrence model is missing")?,
            files, models, stack, budget, depth + 1,
        )?;
        // swTransform carries the last saved placement even for flexible
        // (motion) instances. Use it instead of rejecting the assembly: the
        // geometry is already baked into the top-level DisplayLists anyway.
        child.transform = matrix(reference.get("swTransform"))?;
        child.flexible = reference.get("swFlexible").is_some_and(|v| v == "YES");
        child.hidden = reference.get("swHidden").is_some_and(|v| v == "YES");
        child.name = format!(
            "{}-{}",
            reference.get("swName").map_or("Component", String::as_str),
            reference.get("swReferenceNumber").map_or(id, String::as_str),
        );
        children.push(child);
    }
    stack.remove(id);
    Ok(AssemblyNode {
        name: file.rsplit_once('.').map_or(file.clone(), |(s, _)| s.to_string()),
        file,
        configuration: model.configuration.clone(),
        transform: IDENTITY,
        hidden: false,
        flexible: false,
        children,
    })
}
