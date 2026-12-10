# Take the red-capped tube from the full rack

| Field | Value |
|---|---|
| Setting / robot | Lab: a full rack of 15 mL tubes and an empty rack on the bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU suction cup `capcup`); 1 tool change |
| Hidden property | how snugly the red-capped tube sits in its well (1.5–4 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A molecular-biology lab (visual: vinyl floor, pale blue walls, wall cabinets, a reagent shelf, a centrifuge, a pipette
stand). The robot stands on a 12 mm riser plate on an epoxy bench (top z = 0.80). A blue rack holds 24 tubes of 15 mL
(Ø 16 × 108 mm bodies, screw caps Ø 17.5 × 12 mm with flat tops) in 4 rows of 6 at a 21 mm pitch, centred at
(0.46, 0.12) ± 15 / 30 mm: 3.5 mm between neighbouring caps. One tube at an inner place (rows 1–2, columns 1–4) has a
red cap; the other 23 are static. Each stands on the rack's 6 mm base and passes through its top plate (60–68 mm). An
empty rack (2 × 3 wells, Ø 18 mm, 25 mm pitch, same plates) stands at (0.40, −0.12) ± 15 / 20 mm. Tool station at
(−0.02, −0.60), beyond the bench's −y end (opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the snug fit is a breakable D6 joint world → tube
(`/World/Cell/Mech/TubeStick`) that locks the tube's height and keeps it upright (transZ, rotX, rotY 0…0; the other axes
free), the tube hanging 2 mm above the base, so nothing else holds it while it sticks; PhysX breaks it when its
constraint force exceeds the hidden force (the event `tube_freed`). Its well (Ø 18 mm, 12 sectors) guides it after.

## 2. Goal sentence
"Take the red-capped tube out of the full rack and stand it in a well of the empty rack."

## 3. Design intent
A part boxed in by identical neighbours: only its top is reachable, through gaps far narrower than the fingers. The tool
must take the tube by its cap's flat top alone, hold it firmly enough to pull it past a hidden snug fit, keep it upright
and centred enough to thread it into an 18 mm well with 1 mm to spare.

## 4. Why the stock gripper fails
The fingertips are 9 mm thick and 26 mm wide; between neighbouring caps there are 3.5 mm along the rows and columns,
and along a diagonal the fingers' width meets the next caps. Opened over the red cap, the fingertips land on its
neighbours (`controls/stock_only.py`: open along the row, lower until they touch, close, lift: the tube stays). A suction
cup wider than the cap (`controls/wrong_tool.py`, `capcup_wide`: lip 24 mm) hangs over the gaps and never seals.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `capcup` (TPU95A
flange tool: the mount pad, a Ø 10 mm stem, a cup whose lip is 14 mm across; vacuum: 60 kPa × lip area ≈ 9.2 N; TCP
(0, 0, 40) mm = the lip's centre). One tool change, one print. Wrong designs: a lip wider than ~17 mm (no seal), one
narrower than ~9 mm (too weak for 4 N plus the weight), fingers thicker than ~3 mm.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `tube_in_empty_rack` | the tube's axis within 3 mm of an empty-rack well's centre, its bottom within 5 mm of the base, tilt < 10°, at the end |
| `released` | no robot/tool contact with the tube (> 5 mN), no vacuum hold, in the last row |
| `still` | the tube: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above (and in the well) for the last ≥ 1 s |
| `nothing_dropped` | no tube–floor contact |
| `physics_integrity` | the tube dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Tube loose (2 mm up) → tube out of the rack (its bottom above the top plate) → tube in the empty rack → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(38000 + seed)`): the full rack's place (± 15 / 30 mm), the red-capped tube's place
(row 1–2, column 1–4), the empty rack's place (± 15 / 20 mm). Hidden: the snug fit's force U(1.5, 4) N.

## 10. Assets and licences
The room, the bench, the racks and the tubes are authored by the scene (this repository, CC-BY-4.0); the station is the
platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The snug fit is a breakable joint (the well's friction is not modelled); the 23 other tubes are static; the wells are
12-sector rings with 1 mm of radial play.
