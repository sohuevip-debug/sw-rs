# sw-rs

A pure-Rust reader for SolidWorks `.sldprt` and `.sldasm` display geometry.

No CAD kernel, no COM automation, no commercial SDK. It reads the display
tessellation that SolidWorks bakes into the file and returns a plain triangle
mesh, in millimetres.

```rust
use std::path::Path;

let model = sw_rs::read_file(Path::new("part.SLDPRT"))?;
let mesh = model.mesh();
println!("{} triangles, bounds {:?}", mesh.triangle_count(), mesh.bounds());
# Ok::<(), String>(())
```

## What it reads

| section | purpose |
| --- | --- |
| `Contents/DisplayLists` | face tables → positions (m→mm), normals, triangle strips |

The container is the SolidWorks native block format: an 8-byte header followed
by CRC-32 checked, raw-DEFLATE sections whose names are nibble-rotated. Only
sections that pass the CRC check are used.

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

- **Display mesh only.** No exact B-rep, feature history, mates, PMI or
  parametric geometry. Coordinates come from faceted display data.
- **Legacy / kernel-only parts.** Some older SolidWorks files (and parts saved
  without a display list) store geometry solely as a Parasolid `X_B` body in
  `Config-*/FeatureBodies/LocalBodies`. Those files have no display mesh to
  read; `read_file` returns a clear error. Open their STEP/XT export instead.
- Inputs are capped at 512 MiB.

## License

AGPL-3.0-only.
