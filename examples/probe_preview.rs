//! Verify preview image extraction: read a SolidWorks document through the
//! public API and write the recovered preview as a PNG file. Also decodes the
//! raw `Preview` (DIB) section so the RLE8 path is exercised.
//! Usage: cargo run --release --example probe_preview -- <sldprt> <out.png>

use std::path::Path;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 2 {
        eprintln!("usage: probe_preview <sldprt> <out.png>");
        std::process::exit(2);
    }
    let path = Path::new(&args[0]);
    let bytes = std::fs::read(path).expect("read file");

    // 1. The public API path.
    match sw_rs::read_bytes(&bytes, &path.display().to_string()) {
        Ok(model) => match &model.preview {
            Some(preview) => {
                println!(
                    "model preview: PNG {}x{}, {} bytes",
                    preview.width,
                    preview.height,
                    preview.png.len()
                );
                std::fs::write(&args[1], &preview.png).expect("write png");
                println!("wrote {}", args[1]);
            }
            None => println!("model preview: NONE"),
        },
        Err(e) => println!("model read failed: {e}"),
    }

    // 2. The raw DIB section, so the RLE8 decoder is covered too.
    let sections = sw_rs::container::read_sections(&bytes).expect("sections");
    for section in &sections {
        if !section.name.eq_ignore_ascii_case("Preview") {
            continue;
        }
        match sw_rs::preview::parse_preview(&section.payload) {
            Some(preview) => {
                println!(
                    "raw '{}' section: PNG {}x{}, {} bytes",
                    section.name,
                    preview.width,
                    preview.height,
                    preview.png.len()
                );
                let dib_out = format!("{}.dib.png", args[1]);
                std::fs::write(&dib_out, &preview.png).expect("write dib png");
                println!("wrote {dib_out}");
            }
            None => println!(
                "raw '{}' section: not recognised ({} bytes)",
                section.name,
                section.payload.len()
            ),
        }
    }
}
