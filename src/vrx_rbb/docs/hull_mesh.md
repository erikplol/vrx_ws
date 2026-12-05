# Hull mesh

The boat's look comes from the designer's CAD export, `kemhan glb.glb`
(next to the workspace, in `kemhan/`). `tools/merge_glb.py` turns it into
the three meshes Gazebo and RViz load:

| Mesh | Contents | Attached to |
|---|---|---|
| `models/rbb_6m5/meshes/rbb.visual.glb` | Everything except the lidar and the moving PTZ parts (~73.5k triangles) | `base_link` |
| `models/rbb_6m5/meshes/ptz_pan.glb` | The PTZ yoke (CAD part `Boss-Extrude3`) | `ptz_pan_link` |
| `models/rbb_6m5/meshes/ptz_tilt.glb` | The two camera pods (CAD part `Cut-Extrude11`) | `ptz_tilt_link` |

The outboard isn't in the design file, so the engine and propeller are
still simple shapes in `model.sdf`.

## What the tool does

Applied to the raw export, the steps were:

| Step | Effect |
|---|---|
| Merge into one primitive per material | 2547 → 15 draw calls |
| Drop hidden parts | The 59k-triangle antenna elements inside the GPS dome |
| Simplify dense parts (6 mm vertex grid, per-face limit) | 180k → 49k triangles; hull, tubes and deck unchanged |
| Add back sides to faces over 0.15 m | +27k triangles; see below |
| Fix materials | See below |
| Drop the 10 line-strip primitives | — |

**Simplifying.** Vertices are snapped to a 6 mm grid, or a third of a
part's thinnest dimension if that is smaller, so thin parts keep their
shape. Vertices in the same cell share one position, so no cracks open.
Large surfaces are untouched; dense small parts, such as connectors and the
life ring, shrink a lot.

**Back sides.** The export has many open, single-sided sheets: the cockpit
side walls, the inner transom, the deck. Gazebo doesn't draw a triangle
seen from behind, so these vanished from some angles. It also ignores
glTF's `doubleSided` flag. The tool therefore adds a reversed copy of every
CAD face larger than 0.15 m (`--two-sided`). Renders match a fully
double-sided mesh to within 0.3% of pixels.

**Materials.**

- **Missing `metallicFactor`** (7 of 15 materials) means fully metallic in
  glTF, which Gazebo draws near-black. This was the black deck and transom;
  it's now set to 0.
- **Roughness 0** made the paint mirror-like (the cyan sheen on the tubes).
  It's now at least 0.4.
- **Pure black (0, 0, 0)** drew as flat silhouettes. It's now 0.04, the
  albedo of real black paint.

The hull visual also has `<cast_shadows>false</cast_shadows>`. The CAD
surfaces shadowed themselves with diagonal stripes, and the shadow pass
doubled the cost of drawing the mesh.

## Regenerating

After a design change, from `src/vrx_rbb`:

```bash
S="../../../kemhan glb.glb"; M=models/rbb_6m5/meshes
# hull: everything except the lidar and the moving PTZ parts
python3 tools/merge_glb.py "$S" $M/rbb.visual.glb --drop velodyne --drop =Boss-Extrude3 --drop Cut-Extrude11
# PTZ yoke (pans) and the two pods (pan + tilt)
python3 tools/merge_glb.py "$S" $M/ptz_pan.glb  --only =Boss-Extrude3
python3 tools/merge_glb.py "$S" $M/ptz_tilt.glb --only Cut-Extrude11
```

Then rebuild. The tool prints every part it keeps, drops, or removes as
hidden. The part names are the CAD export's: if the designer renames or
re-exports the PTZ, check the `kept:`/`dropped:` lines and update the
patterns.

```
merge_glb.py in.glb out.glb [--cell METRES] [--keep-hidden] [--two-sided METRES]
                            [--drop PATTERN ...] [--only PATTERN ...]
```

| Option | Default | Meaning |
|---|---|---|
| `--cell` | 0.006 | Simplification grid [m]; 0 turns simplifying off |
| `--keep-hidden` | off | Keep parts hidden inside other parts |
| `--two-sided` | 0.15 | Add back sides to faces with a bounding-box diagonal over this [m]; 0 = all faces |
| `--drop PATTERN` | — | Remove matching parts (repeatable) |
| `--only PATTERN` | — | Keep only matching parts (repeatable) |

A pattern matches a top-level part's name as a case-insensitive substring.
Start it with `=` to match the whole name exactly: `=Boss-Extrude3` matches
that part but not `Boss-Extrude3[1]`.

## Placement

The export is glTF Y-up, in metres, with the keel at y = 0, the transom at
x = 0 and the bow at +x. In the SDF, the hull visual's
`<pose>-2.2 0 -0.4 1.5708 0 0</pose>` rolls it to Z-up and puts the transom
at x = −2.2 and the keel at z = −0.4. The PTZ meshes keep the same
coordinates as the hull, so each one's pose is that same offset minus its
link's position.

The URDF uses the same positions **without the 90° roll**, because RViz's
loader already converts Y-up to Z-up.

Keep the designer's origin and axes in future exports, and nothing else
needs to change.

## Parts not to delete

`Buttock plane`, `Waterplane` and `Section plane` are the hull's bottom,
deck and transom surfaces. They're named after the planes they were built
from, but they aren't construction sheets.
