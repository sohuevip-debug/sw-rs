# sw-rs

A pure-Rust reader for SolidWorks `.sldprt` and `.sldasm` geometry.

No CAD kernel, no COM automation, no commercial SDK. Two geometry paths, chosen
automatically:

1. **Display tessellation** — modern parts and assemblies carry a baked
   triangle mesh in `Contents/DisplayLists`; returned in millimetres.
2. **Exact B-rep from Parasolid X_B** — legacy parts (e.g. SW2011) that have no
   display list store a full B-rep in `Config-*/FeatureBodies/LocalBodies`. The
   X_B stream is decompressed and mapped to an exact B-rep (bodies, shells,
   faces, loops, edges, vertices, analytic + B-spline surfaces).

```rust
use std::path::Path;

let model = sw_rs::read_file(Path::new("part.SLDPRT"))?;
if model.has_brep() {
    for body in &model.brep {
        println!("B-rep: {} faces, {} edges", body.faces.len(), body.edges.len());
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
  feature history, mates or PMI. No tessellation is generated from the B-rep;
  callers that need a mesh can tessellate the returned surfaces.
- Inputs are capped at 512 MiB; X_B streams at 128 MiB each.

## License

AGPL-3.0-only. Vendored `parasolid-core` retains its MIT and Apache-2.0 licenses.
