//! Verify the OLE compound-document reader against a real CFB file and
//! check the preview decoder.
//! Usage: cargo run --release --example probe_ole -- <ole-file> [<sldprt>...]

use std::path::Path;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("usage: probe_ole <ole-file> [...]");
        std::process::exit(2);
    }
    for arg in &args {
        let path = Path::new(arg);
        let name = path.file_name().and_then(|v| v.to_str()).unwrap_or(arg);
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) => {
                println!("FAIL {name}: read: {e}");
                continue;
            }
        };
        println!("=== {name} ({} bytes) ole={} ===", bytes.len(), sw_rs::ole::is_compound_document(&bytes));
        match sw_rs::ole::read_streams(&bytes) {
            Ok(None) => println!("  not a compound document"),
            Ok(Some(streams)) => {
                println!("  {} stream(s)", streams.len());
                for stream in streams.iter().take(12) {
                    let printable = stream.data.iter().filter(|b| (32u8..127).contains(b)).count();
                    let ratio = printable as f64 / (stream.data.len().max(1) as f64);
                    println!(
                        "    {:<40} {:>10} bytes  text={:.0}%",
                        stream.name,
                        stream.data.len(),
                        ratio * 100.0
                    );
                }
            }
            Err(e) => println!("  ERROR: {e}"),
        }
    }
}
