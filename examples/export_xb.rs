//! Dump the raw Parasolid X_B streams of a SolidWorks part.
//!
//!   cargo run --release --example dump_xb -- <file> <outdir>

use std::path::Path;

fn main() {
    let Some(arg) = std::env::args().nth(1) else {
        println!("usage: dump_xb <file> <outdir>");
        return;
    };
    let out = std::env::args().nth(2).unwrap_or_else(|| ".".into());
    let bytes = std::fs::read(&arg).expect("read");
    let sections = sw_rs::container::read_sections(&bytes).expect("sections");
    let streams = sw_rs::xb::raw_streams(&sections);
    println!("{}: {} streams", arg, streams.len());
    for (index, (source, payload)) in streams.iter().enumerate() {
        let path = Path::new(&out).join(format!("stream{index}.x_b"));
        std::fs::write(&path, payload).expect("write");
        println!("  [{index}] {source} -> {} ({} bytes)", path.display(), payload.len());
    }
}
