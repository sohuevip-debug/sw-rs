# sw-rs

A pure-Rust reader for SolidWorks `.sldprt` and `.sldasm` geometry.

No CAD kernel, no COM automation, no commercial SDK. Three geometry paths,
chosen automatically:

1. **Display tessellation** — modern parts and assemblies carry a baked
   triangle mesh in `Contents/DisplayLists`; returned in millimetres.
2. **Exact B-rep from Parasolid X_B** — legacy parts (e.g. SW2011) that have no
   display list store a full B-rep in `Config-*/FeatureBodies/LocalBodies`. The
   X_B stream is decompressed and mapped to an exact B-rep (bodies, shells,
   faces, loops, edges, vertices, analytic + B-spline surfaces).
3. **Tessellation of that B-rep** — `sw_rs::tessellate` turns the recovered
   B-rep into a triangle mesh without a CAD kernel, for parts that hold
   geometry but no usable display list.

```rust
use std::path::Path;

let model = sw_rs::read_file(Path::new("part.SLDPRT"))?;
if model.has_brep() {
    let options = sw_rs::tessellate::TessellationOptions { deflection: 0.2, ..Default::default() };
    for body in &model.brep {
        println!("B-rep: {} faces, {} edges", body.faces.len(), body.edges.len());
        let mesh = sw_rs::tessellate::tessellate(body, &options);
        println!("  {} triangles", mesh.triangle_count());
    }
} else {
    let mesh = model.mesh();
    println!("{} triangles, bounds {:?}", mesh.triangle_count(), mesh.bounds());
}
# Ok::<(), String>(())
```

## What it reads

| section | purpose |
| --- | --- |
| `Contents/DisplayLists` | face tables → positions (m→mm), normals, triangle strips |
| `Contents/Config-*-Partition`, `*GhostPartition` | X_B schema preamble / references |
| `Config-*-FeatureBodies/LocalBodies` | imported-body cache → extracted X_B streams |

The container is the SolidWorks native block format: an 8-byte header followed
by CRC-32 checked, raw-DEFLATE sections whose names are nibble-rotated. Only
sections that pass the CRC check are used.

### X_B decoding

The geometry streams use a `[u32 length][16-byte MAGIC][(u32 size, u32
compressed, zlib member)*]` framing. Each `PS\0\0` stream is parsed by
`parasolid-core` (vendored, MIT AND Apache-2.0, zero runtime deps). SolidWorks
stores its type layouts as *embedded deltas* against the classic 13006 schema;
sw-rs supplies that classic base and lets the file's own deltas define the
final layouts. This is what makes the 2011-era parts readable without any
compiled profile for their exact schema key.

## Why the assembly's own display list

A `.sldasm` usually points at sibling `.sldprt` files. Real-world assemblies
frequently break that assumption — virtual components are embedded, flexible
sub-assemblies have no static placement, and files get moved without their
references. In all those cases SolidWorks has already stored the fully placed
visible mesh inside the assembly's own `Contents/DisplayLists`. Reading that
section returns exactly the picture the user sees and does not depend on any
external file being present.

`assembly::plan` parses the component instance tree (`swXmlContents/
COMPINSTANCETREE`) as optional metadata. It exposes flexible instances and
their last saved placement instead of rejecting them.

## Limits

- **Display path** has no exact B-rep, feature history, mates or PMI — it is
  faceted display data.
- **X_B path** recovers exact B-rep topology and surfaces but does not replay
  feature history, mates or PMI.
- **Tessellation** is a kernel-free approximation of the B-rep, not a
  watertight solid: see the section below for what it does and does not cover.
- Inputs are capped at 512 MiB; X_B streams at 128 MiB each.

## Tessellation without a kernel

`sw_rs::tessellate::tessellate` triangulates a recovered B-rep in pure Rust.
No OpenCASCADE, no licensing, no external process.

How it works:

- **Exact surface semantics.** Planes, cylinders, cones, spheres, tori and
  NURBS surfaces are evaluated from the parameters Parasolid stores, so the
  mesh sits on the surface rather than near it. The cone convention — the
  stored point is the centre of the reference circle, the apex lies one
  `radius / tan(half angle)` back along the axis — is implemented directly.
- **Surface/surface intersections.** Parasolid stores an intersection edge as
  a pair of limit points only. The curve itself is recovered by intersecting
  the two surfaces numerically: the rotational surface supplies the angular
  parameter, and the second surface is solved for the remaining parameter by
  Newton's method on its signed distance. End points are reproduced to
  1e-15 m.
- **Bands.** A full cylinder, a full cone or a chamfer band has a boundary
  that is a closed ring with no vertices; its parameter-space image collapses
  to a straight line. Those faces are emitted as a strip between their rings
  instead of a parameter-space polygon.
- **Planar faces.** The parameter-space polygon is triangulated by ear
  clipping. Samples that sit on a straight run of the boundary are removed
  before the clip and stitched back into the resulting triangles afterwards,
  so a face whose parameter image has a straight side keeps every boundary
  sample.
- **Welding.** Vertices are merged on a 0.1 µm grid, which removes the
  duplicated seam columns of a closed shell.

Coordinates are returned in millimetres; Parasolid stores metres internally.

```rust
let options = sw_rs::tessellate::TessellationOptions {
    deflection: 0.2,          // maximum chord error, in millimetres
    ..Default::default()
};
let mesh = sw_rs::tessellate::tessellate(&brep, &options);
println!("{} triangles, {:?} vertices", mesh.triangle_count(), mesh.positions.len());
```

What the tessellator does not yet cover:

- **Curves embedded in a surface parameter space** (`CurveKind::SurfaceParametric`)
  are not evaluated. A part whose faces are bounded only by such curves —
  typically a pure NURBS body — is skipped and comes out empty.
- **Branch selection for intersection curves** picks the shortest branch that
  still reaches both limit points. That is right for the overwhelming
  majority of edges, but a branch that legitimately runs the long way round
  is not recovered.
- The mesh is **not watertight**. Boundaries of adjacent faces can disagree
  by a fraction of a millimetre where the two faces sample a shared edge
  differently; the triangle counts and the bounding box are exact, the
  connectivity across faces is not.

## License

AGPL-3.0-only. Vendored `parasolid-core` retains its MIT and Apache-2.0 licenses.
