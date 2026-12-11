//! Diagnostic: report the exact B-rep recovered from a SolidWorks document,
//! including the unit scale of its coordinates.
//! Usage: cargo run --release --example dump_brep -- <sldprt>

use std::path::Path;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("usage: dump_brep <sldprt>");
        std::process::exit(2);
    }
    let path = Path::new(&args[0]);
    let bytes = std::fs::read(path).expect("read file");
    let model = match sw_rs::read_bytes(&bytes, &path.display().to_string()) {
        Ok(model) => model,
        Err(e) => {
            eprintln!("read failed: {e}");
            std::process::exit(1);
        }
    };
    for (index, brep) in model.brep.iter().enumerate() {
        println!("--- brep {index}: schema {} complete={}", brep.schema_key, brep.complete);
        println!(
            "    bodies={} regions={} shells={} faces={} loops={} half_edges={} edges={} vertices={} points={} curves={} surfaces={}",
            brep.bodies.len(),
            brep.regions.len(),
            brep.shells.len(),
            brep.faces.len(),
            brep.loops.len(),
            brep.half_edges.len(),
            brep.edges.len(),
            brep.vertices.len(),
            brep.points.len(),
            brep.curves.len(),
            brep.surfaces.len()
        );
        if let Some(bbox) = brep.metrics.bounding_box {
            println!(
                "    bbox (source units): {:?} .. {:?}",
                bbox.minimum.to_array(),
                bbox.maximum.to_array()
            );
        }
        if let Some(area) = brep.metrics.surface_area {
            println!("    surface area (source units^2): {area}");
        }
        if let Some(volume) = brep.metrics.volume {
            println!("    volume (source units^3): {volume}");
        }
        println!("    topology valid={} euler={}", brep.topology.valid, brep.topology.euler_characteristic);
        for (kind, count) in surface_kinds(brep) {
            println!("    surface {kind}: {count}");
        }
        for (kind, count) in curve_kinds(brep) {
            println!("    curve {kind}: {count}");
        }
        for point in brep.points.iter().take(4) {
            println!("    point {:?}", point.position.to_array());
        }
        // How much p-curve information is actually available?
        let half_edges = &brep.half_edges;
        let with_edge = half_edges.iter().filter(|he| he.edge.is_some()).count();
        let dummy = half_edges.iter().filter(|he| he.dummy).count();
        let with_curve = half_edges.iter().filter(|he| he.curve.is_some()).count();
        println!(
            "    half_edges: total={} with_edge={} dummy={} with_own_curve={}",
            half_edges.len(),
            with_edge,
            dummy,
            with_curve
        );
        let mut param = 0usize;
        for curve in &brep.curves {
            if let sw_rs::parasolid_core::brep::CurveKind::SurfaceParametric {
                parameter_curve, ..
            } = &curve.kind
            {
                param += 1;
                if param <= 3 {
                    let inner = brep.curves.iter().find(|c| c.id == *parameter_curve);
                    println!(
                        "    surface_parametric curve {} -> parameter_curve {} kind={}",
                        curve.id,
                        parameter_curve,
                        inner.map(|c| c.kind.as_str()).unwrap_or("missing")
                    );
                }
            }
        }
        println!("    surface_parametric curves: {param}");
        // Control-vertex layout: the dimension tells whether the weight is
        // interleaved with the coordinates.
        for curve in brep.curves.iter().filter(|c| matches!(c.kind, sw_rs::parasolid_core::brep::CurveKind::Nurbs(_))).take(3) {
            if let sw_rs::parasolid_core::brep::CurveKind::Nurbs(n) = &curve.kind {
                println!(
                    "    nurbs curve {}: degree={} dim={} rational={} poles={} first={:?}",
                    curve.id, n.degree, n.vertex_dimension, n.rational, n.control_vertex_count, n.control_vertices.first()
                );
            }
        }
        for surface in brep.surfaces.iter().filter(|s| matches!(s.kind, sw_rs::parasolid_core::brep::SurfaceKind::Nurbs(_))).take(3) {
            if let sw_rs::parasolid_core::brep::SurfaceKind::Nurbs(n) = &surface.kind {
                println!(
                    "    nurbs surface {}: udeg={} vdeg={} dim={} rational={} uc={} vc={} first={:?}",
                    surface.id, n.u_degree, n.v_degree, n.vertex_dimension, n.rational,
                    n.u_control_vertex_count, n.v_control_vertex_count, n.control_vertices.first()
                );
            }
        }
        // How many half edges carry a p-curve, per face?
        for (index, face) in brep.faces.iter().enumerate().take(4) {
            let mut with_pcurve = 0usize;
            let mut total = 0usize;
            for loop_id in &face.loops {
                if let Some(l) = brep.loops.get(usize::try_from(*loop_id).unwrap_or(usize::MAX)) {
                    for he_id in &l.half_edges {
                        if let Some(he) = brep.half_edges.get(usize::try_from(*he_id).unwrap_or(usize::MAX)) {
                            total += 1;
                            if he.curve.is_some() { with_pcurve += 1; }
                        }
                    }
                }
            }
            println!("    face {index}: loops={} half_edges={total} with_pcurve={with_pcurve}", face.loops.len());
        }
        for diagnostic in &brep.diagnostics {
            println!("    [{}] {}", diagnostic.code, diagnostic.message);
        }
    }
    if model.brep.is_empty() {
        println!("no B-rep recovered (document carries a display mesh instead)");
    }
}

fn surface_kinds(brep: &sw_rs::BrepModel) -> Vec<(&'static str, usize)> {
    let mut counts = Vec::new();
    for surface in &brep.surfaces {
        let name = match &surface.kind {
            sw_rs::parasolid_core::brep::SurfaceKind::Plane { .. } => "plane",
            sw_rs::parasolid_core::brep::SurfaceKind::Cylinder { .. } => "cylinder",
            sw_rs::parasolid_core::brep::SurfaceKind::Cone { .. } => "cone",
            sw_rs::parasolid_core::brep::SurfaceKind::Sphere { .. } => "sphere",
            sw_rs::parasolid_core::brep::SurfaceKind::Torus { .. } => "torus",
            sw_rs::parasolid_core::brep::SurfaceKind::BlendedEdge { .. } => "blended_edge",
            sw_rs::parasolid_core::brep::SurfaceKind::BlendBoundary { .. } => "blend_boundary",
            sw_rs::parasolid_core::brep::SurfaceKind::Offset { .. } => "offset",
            sw_rs::parasolid_core::brep::SurfaceKind::Nurbs(_) => "nurbs",
            sw_rs::parasolid_core::brep::SurfaceKind::Unsupported { .. } => "unsupported",
        };
        bump(&mut counts, name);
    }
    counts
}

fn curve_kinds(brep: &sw_rs::BrepModel) -> Vec<(&'static str, usize)> {
    let mut counts = Vec::new();
    for curve in &brep.curves {
        let name = match &curve.kind {
            sw_rs::parasolid_core::brep::CurveKind::Line { .. } => "line",
            sw_rs::parasolid_core::brep::CurveKind::Circle { .. } => "circle",
            sw_rs::parasolid_core::brep::CurveKind::Ellipse { .. } => "ellipse",
            sw_rs::parasolid_core::brep::CurveKind::Parabola { .. } => "parabola",
            sw_rs::parasolid_core::brep::CurveKind::Hyperbola { .. } => "hyperbola",
            sw_rs::parasolid_core::brep::CurveKind::Trimmed { .. } => "trimmed",
            sw_rs::parasolid_core::brep::CurveKind::Nurbs(_) => "nurbs",
            sw_rs::parasolid_core::brep::CurveKind::SurfaceParametric { .. } => "surface_parametric",
            sw_rs::parasolid_core::brep::CurveKind::Intersection { .. } => "intersection",
            sw_rs::parasolid_core::brep::CurveKind::Unsupported { .. } => "unsupported",
        };
        bump(&mut counts, name);
    }
    counts
}

fn bump(counts: &mut Vec<(&'static str, usize)>, name: &'static str) {
    for entry in counts.iter_mut() {
        if entry.0 == name {
            entry.1 += 1;
            return;
        }
    }
    counts.push((name, 1));
}
