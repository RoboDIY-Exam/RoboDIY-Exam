# Fixture changeover: shim and dowel pin

| Field | Value |
|---|---|
| Setting / robot | Industrial tool room, fixture-setup bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×3 (shim pusher `blade`, thin finger pair `prongs`, setting gauge `gauge`); 3 tool changes |
| Hidden property | counterbore depth 20–26 mm; slot width 2.9–3.2 mm; spring pad preload 14–20 N; spring shoe preload 18–26 N |
| Author | Yunbei Zhang |

## 1. Scenario
An aluminium tooling plate (400 × 320 × 30 mm) on the bench carries, static: a black locator block (90 × 60 × 40 mm)
with a vertical slot 56 mm long (along world x), 30 mm deep and 2.9–3.2 mm wide; a black locating boss (Ø 50 mm, top
45 mm above the plate) with a Ø 24 mm counterbore 20–26 mm deep, at whose floor is a Ø 8.1 mm dowel bore (1 mm × 45°
mouth chamfer, 45 mm deep: deeper than the pin needs); and two blue stands holding the parts upright. The ground shim is
a steel plate 50 × 26 × 2.5 mm (25.5 g, 0.5 mm bottom chamfers); the dowel pin is Ø 8 × 50 mm (19.7 g, 0.5 mm chamfers).
The tool station (assumed tool-change and print service) is a cabinet beside the bench.

**Declared mechanisms** (real fixture hardware; each a fixed-base articulation with a prismatic joint and a spring drive,
listed in `DECLARED_JOINTS`; no joint references a part):
- `/World/Cell/Mech/Pad`: a brass pressure pad (38 × 16 mm) in the −y slot wall, preload 14–20 N, 20 kN/m, travel
  2.5 mm. It clamps the shim by friction: the shim does not drop in by gravity and is pushed down at 5–10 N (measured).
- `/World/Cell/Mech/Plunger`: a brass pressure shoe in the bore wall, 7–19 mm below the bore mouth, protruding 0.6 mm,
  preload 18–26 N, 10 kN/m, with a 45° lead-in at its top. It holds the pin against gravity and up to ~20 N; the pin is
  pressed past it at ~45–60 N (measured). Below the shoe the bore has a 0.6 mm lead-in, so a pin pushed past is guided.
A point-contact ball plunger was tried first and rejected: it wedged the pin, which has 0.05 mm clearance in the bore.

## 2. Goal sentence
"Change over the fixture: put the ground shim into the slot of the locator block, and set the dowel pin into its hole in
the locating boss so that it sticks out 12 mm above the counterbore floor."

## 3. Design intent
A fixture changeover is everyday work in a machine shop, and both halves need a tool made for the part: a shim in a
slot narrower than any finger, and a pin that must be set to a height, not just pushed in, in a counterbore whose depth
is not reported. The agent has to find the floor by touch (or by depth images), design a reference that sets the
height, and press against the declared springs without overshooting.

## 4. Why the stock gripper fails (measured)
The fingertips (26 mm wide, 9 mm thick) cannot enter the ~3 mm slot, so a shim pushed with them stops flush with the
block top (4 mm above the floor in the stand-in measurement); and the closed finger pair cannot enter the Ø 24 mm
counterbore, so it stops on the boss top and the pin cannot be pressed past the shoe or set to height.
`controls/stock_only.py` grips, inserts and pushes both parts (guarded, then 40 and 60 N pushes): the shim stays proud
and the pin is not set (it was knocked over at the counterbore). `controls/wrong_tool.py` pushes the shim with a printed
4 mm rod, thicker than the slot: the rod stops on the block and the shim stays proud.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (failed
attempts) → D:blade (shim) → D:prongs (probe the floor, place the pin) → D:gauge (set the pin). No change back.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `shim_seated` | lowest point 0.6 mm above to 1.0 mm below the slot floor, all corners inside the slot, tilt < 3° |
| `pin_inserted` | top face 12.0 ± 0.3 mm above the counterbore floor, axis within 0.3 mm of the bore axis, tilt < 2° |
| `released` | no robot/tool contact with either part, no vacuum hold, in the last row |
| `still` | both parts: speed < 1 cm/s, angular speed < 0.1 rad/s in the last row (finite differences of the logged poses: a part clamped by a spring shoe can report a constant non-zero velocity while its pose does not change) |
| `hold_1s_final` | `shim_seated`, `pin_inserted`, `released` and `still` in every row of the last ≥ 1 s |
| `no_part_dropped` | no part–floor contact above 0.5 N, never below the bench top − 50 mm |
| `physics_integrity` | both parts dynamic with gravity; no joint references a part |

## 8. Stages
1. `shim seated`: the `shim_seated` condition.
2. `pin in the bore`: the pin's lower end below the counterbore floor, its axis within 1 mm of the bore axis.
3. `pin set to height`: the `pin_inserted` condition.
4. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 2000 + seed): slot width 2.9–3.2 mm (hidden); locator centre (0.47, −0.075) ± 15 / 12 mm;
boss centre (0.585, 0.105) ± 15 / 12 mm; pad preload 14–20 N and shoe preload 18–26 N (hidden); shim stand
(0.365, −0.12) ± 8 mm, shim yaw ± 8°; pin stand (0.415, 0.095) ± 8 mm; counterbore depth 20–26 mm (hidden). Public seed
11; the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (bench, tooling plate, locator, boss, springs, stands, parts, CNC machine, trolley, room) authored in
`scene.py`. From the platform image: ambientCG Metal009 (CC0, tooling plate); the platform's procedural
`wall_paint.png`; the RoboDojo Franka (Apache-2.0); NVIDIA Skies `ZetoCG_com_WarehouseInterior2b.hdr` and SimReady props
`industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and
materials terms).

## 11. Risks
- Gripping the shim by its end faces jams it diagonally in the slot under small yaw errors (a real effect); the
  reference pushes its top edge with the blade instead.
- A push with the bare prong tips tipped a shallowly started pin 10° when its lower end met the shoe (it then lay 6.8 mm
  off axis, measured); the gauge's socket cages the pin top while it presses.
- A leaning pin released at the mouth tipped over and wedged at 16°, and a 4 mm/s landing of the gauge jolted a pin
  held only by the lowest shoe preload 1.8 mm too deep (both measured); the reference cancels the lean before release
  and sets the height in small measured steps.
