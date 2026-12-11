//! Diagnostic: read real .sldprt/.sldasm files and report mesh counts/bounds,
//! appearance, metadata and preview information.
//! Usage: cargo run --release --example probe -- <file> [file...]

use std::path::Path;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("usage: probe <file.sldprt|file.sldasm> [...]");
        std::process::exit(2);
    }
    let mut ok = 0usize;
    let mut failed = 0usize;
    for arg in &args {
        let path = Path::new(arg);
        let name = path.file_name().and_then(|v| v.to_str()).unwrap_or(arg);
        match sw_rs::read_file(path) {
            Ok(model) => {
                let nodes = sw_rs::tree_node_count(model.assembly_tree.as_ref());
                let appearance = match model.dominant_appearance() {
                    Some(a) => format!(
                        "rgb=#{:02X}{:02X}{:02X}{}",
                        a.rgb[0],
                        a.rgb[1],
                        a.rgb[2],
                        if a.name.is_empty() {
                            String::new()
                        } else {
                            format!(" '{}'", a.name)
                        }
                    ),
                    None => "none".to_string(),
                };
                let meta = match &model.keywords {
                    Some(k) => format!("cfg={}/feat={}", k.configurations.len(), k.features.len()),
                    None => "none".to_string(),
                };
                let preview = match &model.preview {
                    Some(p) => format!("{}x{}", p.width, p.height),
                    None => "none".to_string(),
                };
                if model.has_brep() {
                    let bodies: usize = model.brep.iter().map(|m| m.bodies.len()).sum();
                    let faces: usize = model.brep.iter().map(|m| m.faces.len()).sum();
                    let edges: usize = model.brep.iter().map(|m| m.edges.len()).sum();
                    println!(
                        "OK   {name}: B-REP {bodies}b/{faces}f/{edges}e nodes={nodes} app={appearance} meta={meta} prev={preview}"
                    );
                } else {
                    let tris = model.mesh().triangle_count();
                    let verts = model.mesh().positions.len();
                    let bounds = model.mesh().bounds();
                    let bbox = match bounds {
                        Some((lo, hi)) => format!(
                            "bbox [{:.0},{:.0},{:.0}]..[{:.0},{:.0},{:.0}]",
                            lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]
                        ),
                        None => "bbox n/a".to_string(),
                    };
                    println!(
                        "OK   {name}: {verts}v/{tris}t nodes={nodes} {bbox} app={appearance} meta={meta} prev={preview}"
                    );
                }
                ok += 1;
            }
            Err(e) => {
                println!("FAIL {name}: {e}");
                failed += 1;
            }
        }
    }
    eprintln!("\n==== ok={ok} fail={failed} ====");
}
