# The 3D printer at the tool station (robodiy-printer 0.1)

`printer.py` turns a solver's **design directory** into a printed tool: it checks manufacturability and the
mount interface, then writes a USD (visual mesh + CoACD convex-decomposition collision + material friction +
mass/inertia from volume × density; collision = CoACD threshold 0.01, ≤ 64 convex pieces, which follows cavities
such as bores and sockets to within a few hundredths of a millimetre), `report.json` (all checks, properties, sha256 of inputs/outputs) and
`render.png`. It never repairs or alters a design: a design that fails a check is rejected with its reasons.

Check your designs offline with `./print_check.sh designs/<name>` (same checks as the station printer). The
collision decomposition of a design with many curved surfaces can take several minutes, here and at the station
(the station prints a design the first time the robot requests it; requesting it again mounts the same print).

Minimal example (a short finger with a flat pad; not tailored to any task):
```json
{"name": "flat_pad", "mount": "finger_pair", "material": "PA12", "source": "design.py", "tcp_mm": [0, 0, 40]}
```
```python
import manifold3d as m3d

def build():                      # millimetres, left finger, finger frame
    clamp = m3d.Manifold.cube([20.0, 18.0, 8.0]).translate([-10.0, 0.0, 0.0])
    body = m3d.Manifold.cube([16.0, 10.0, 40.0]).translate([-8.0, 0.0, 6.0])
    return clamp + body
```

## Design directory
| file | content |
|---|---|
| `design.json` | `name`, `mount` (`finger_pair` / `flange_tool`), `material` (`PA12` / `TPU95A`), `source` (`design.py`, `part.stl` or `part.obj`), `tcp_mm` [x,y,z] (tool working point, mount frame), optional `vacuum_cup` {`center_mm`, `lip_diameter_mm`} (flange_tool only), optional `notes` |
| `design.py` | `def build():` returns a `trimesh.Trimesh` or a `manifold3d.Manifold` in **millimetres** in the mount frame. Allowed imports: math, numpy, trimesh, manifold3d. No file I/O, exec/eval, getattr, dunders. Run in a separate process with a 3-minute limit |
| `part.stl` / `part.obj` | alternative: a mesh in millimetres, mount frame |

## Mount frames
- **finger_pair** — design the LEFT finger. Origin = centre of the finger-carriage clamp face (Franka finger joint
  origin, 58.4 mm below the wrist flange); +z from the hand toward the fingertip; +y outward (away from the other
  finger); x along the finger width. The stock gripping plane is y = 0; all geometry must have **y ≥ 0 and z ≥ 0**.
  The printer mirrors it (y → −y) for the right finger. The carriages move the two y = 0 planes 0…80 mm apart
  (`set_jaws(opening)` = distance between these planes). Grip force per jaw = 70 N × min(1, 60 mm / tcp_z)
  (long fingers are derated by their lever). Mount pad (must be solid): x −9…9, y 0…16, z 0…3 mm.
- **flange_tool** — rigid tool. Origin = centre of the hand's lower face (66 mm below the wrist flange); +z away from
  the hand; y = the former jaw axis. All geometry must have **z ≥ 0**. The stock fingers are parked while it is
  mounted. Mount pad (must be solid): x −15…15, y −20…20, z 0…4 mm.
- **vacuum_cup** (flange_tool, TPU95A only): a lip circle (normal +z) of diameter 10…80 mm centred at `center_mm`,
  lying on the part surface at its lowest z. The tool flange supplies vacuum (modeled): holding force
  = min(60 N, 60 kPa × lip area). The sims attach a part only after a measured seal check on that lip circle
  (all rim probes on one flat sealable surface within 1.5 mm, normal within 10°, measured contact) and release it
  on vacuum off; an overload breaks the seal.

## Checks (all must pass)
watertight & consistently wound · single body · fits the build volume 220 × 220 × 250 mm (any orientation) ·
min wall ≥ 1.2 mm (ray thickness at 3000 surface samples, ≤ 1 % below) · mass ≤ 0.25 kg per finger / 0.8 kg per
flange tool · mount pad solid · half-space rule · tcp inside the part's bbox (±5 mm) · vacuum_cup rules if declared.
The "no overlap with the workpiece at mount time" rule is enforced by the simulator: tools are mounted inside the
empty station box.

## Materials
| material | density | μ static / dynamic | note |
|---|---|---|---|
| PA12 | 1010 kg/m³ | 0.40 / 0.35 | SLS nylon, rigid |
| TPU95A | 1210 kg/m³ | 1.00 / 0.90 | simulated as rigid with high friction (no compliance) — declared simplification |

## Output (`<out_dir>`)
`tool.usda` (Z-up, metres): `/Tool/Looks/{Visual,Physics}`; finger_pair → `/Tool/Left`, `/Tool/Right`; flange_tool →
`/Tool/Tool`; each with `Visual` (mesh) and `Collision/HullNN` (convex meshes, `MeshCollisionAPI` convexHull, purpose
guide, physics material bound). Mount the `Left`/`Right` prims with identity transform under the finger links
(Franka finger-link frames: origin at the finger joint, +z toward the tip), the flange tool 66 mm below the wrist
flange under the hand link. `report.json` has checks, properties (mass, COM, inertia, μ, grip-force limit, holding
force), collision stats and hashes; `part_*_mm.stl`; `render.png`.

