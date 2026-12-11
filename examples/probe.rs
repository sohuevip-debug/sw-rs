//! Diagnostic: read real .sldprt/.sldasm files and report mesh counts/bounds.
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
                if model.has_brep() {
                    let bodies: usize = model.brep.iter().map(|m| m.bodies.len()).sum();
                    let faces: usize = model.brep.iter().map(|m| m.faces.len()).sum();
                    let edges: usize = model.brep.iter().map(|m| m.edges.len()).sum();
                    println!(
                        "OK   {name}: B-REP {bodies} bodies / {faces} faces / {edges} edges, nodes={nodes}"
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
                        "OK   {name}: {verts} verts / {tris} tris, nodes={nodes}, {bbox}"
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
