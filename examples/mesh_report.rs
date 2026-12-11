//! Tessellate a SolidWorks part's Parasolid B-rep and check the mesh.
//!
//!   cargo run --release --example mesh_report -- <file> [out.obj]

use std::collections::BTreeMap;
use std::path::Path;

fn main() {
    let Some(arg) = std::env::args().nth(1) else {
        println!("usage: mesh_report <file> [out.obj]");
        return;
    };
    let model = match sw_rs::read_file(Path::new(&arg)) {
        Ok(model) => model,
        Err(error) => {
            println!("{}: {error}", Path::new(&arg).file_name().unwrap().to_string_lossy());
            std::process::exit(1);
        }
    };
    if model.brep.is_empty() {
        println!("no Parasolid B-rep in this document");
        return;
    }
    let options = sw_rs::tessellate::TessellationOptions {
        deflection: 0.2,
        ..Default::default()
    };
    let mut total_triangles = 0usize;
    let mut positions: Vec<[f64; 3]> = Vec::new();
    let mut normals: Vec<[f64; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut bodies_tessellated = 0usize;
    for brep in &model.brep {
        let mesh = sw_rs::tessellate::tessellate(brep, &options);
        let base = positions.len() as u32;
        positions.extend_from_slice(&mesh.positions);
        normals.extend_from_slice(&mesh.normals);
        indices.extend(mesh.indices.iter().map(|index| index + base));
        total_triangles += mesh.indices.len() / 3;
        if !mesh.indices.is_empty() {
            bodies_tessellated += 1;
        }
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for point in &positions {
        for axis in 0..3 {
            lo[axis] = lo[axis].min(point[axis]);
            hi[axis] = hi[axis].max(point[axis]);
        }
    }
    println!(
        "{}: {} triangles, {} vertices, {}/{} bodies",
        std::path::Path::new(&arg).file_name().unwrap().to_string_lossy(),
        total_triangles,
        positions.len(),
        bodies_tessellated,
        model.brep.len()
    );
    println!(
        "  bbox {:?} .. {:?}",
        lo.map(|value| (value * 1000.0).round() / 1000.0),
        hi.map(|value| (value * 1000.0).round() / 1000.0)
    );

    // Watertightness: every edge of a closed solid is shared by two
    // triangles, and the two must wind in opposite directions.
    let mut usage: BTreeMap<(u32, u32), i32> = BTreeMap::new();
    for triangle in indices.chunks(3) {
        for (a, b) in [(triangle[0], triangle[1]), (triangle[1], triangle[2]), (triangle[2], triangle[0])]
        {
            let key = if a < b { (a, b) } else { (b, a) };
            *usage.entry(key).or_default() += 1;
        }
    }
    let mut histogram: BTreeMap<i32, usize> = BTreeMap::new();
    for count in usage.values() {
        *histogram.entry(*count).or_default() += 1;
    }
    let open = histogram.get(&1).copied().unwrap_or(0);
    let over = histogram.iter().filter(|(k, _)| **k > 2).map(|(_, v)| v).sum::<usize>();
    println!(
        "  edge usage {histogram:?} (open={open}, non-manifold={over})"
    );

    // Degenerate triangles.
    let mut degenerate = 0usize;
    for triangle in indices.chunks(3) {
        let a = positions[triangle[0] as usize];
        let b = positions[triangle[1] as usize];
        let c = positions[triangle[2] as usize];
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cross = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        let area = 0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if area < 1.0e-9 {
            degenerate += 1;
        }
    }
    println!("  degenerate triangles: {degenerate}");

    // Crack size: for every vertex that sits on an open edge, how far is the
    // nearest other vertex? That bounds the visible gap between faces.
    let mut open_vertices: Vec<u32> = Vec::new();
    for (edge, count) in &usage {
        if *count == 1 {
            open_vertices.push(edge.0);
            open_vertices.push(edge.1);
        }
    }
    open_vertices.sort_unstable();
    open_vertices.dedup();
    let mut worst_crack = 0.0_f64;
    let mut total_crack = 0.0_f64;
    let mut worst_list: Vec<(f64, [f64; 3])> = Vec::new();
    for vertex in &open_vertices {
        let p = positions[*vertex as usize];
        let mut best = f64::INFINITY;
        for (index, other) in positions.iter().enumerate() {
            if index as u32 == *vertex {
                continue;
            }
            let d = (p[0] - other[0]).powi(2)
                + (p[1] - other[1]).powi(2)
                + (p[2] - other[2]).powi(2);
            if d < best {
                best = d;
            }
        }
        let best = best.sqrt();
        worst_crack = worst_crack.max(best);
        total_crack += best;
        worst_list.push((best, p));
    }
    worst_list.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    for (gap, point) in worst_list.iter().take(8) {
        println!(
            "    gap {:.4} mm at ({:.3}, {:.3}, {:.3})",
            gap, point[0], point[1], point[2]
        );
    }
    if !open_vertices.is_empty() {
        println!(
            "  crack: worst {:.4} mm, mean {:.4} mm over {} open vertices",
            worst_crack,
            total_crack / open_vertices.len() as f64,
            open_vertices.len()
        );
    }

    if let Some(out) = std::env::args().nth(2) {
        let mut text = String::new();
        for point in &positions {
            text.push_str(&format!("v {} {} {}\n", point[0], point[1], point[2]));
        }
        for triangle in indices.chunks(3) {
            text.push_str(&format!(
                "f {} {} {}\n",
                triangle[0] + 1,
                triangle[1] + 1,
                triangle[2] + 1
            ));
        }
        std::fs::write(&out, text).expect("write obj");
        println!("  wrote {out}");
    }
}
