# Take the blue-rimmed plate from the packed rack

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a packed dish rack and an empty one on the counter; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU tongs `tongs`); 1 tool change |
| Hidden property | how snugly the blue-rimmed plate sits in its slot (2–5 N beyond its weight) |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (visual: tiled floor, a splashback, sage wall cabinets, a window, a fridge, a kettle, a fruit bowl). The
robot stands on a 12 mm riser plate on the counter (top z = 0.80). A white dish rack (200 mm along x, 6 slots 12 mm
apart along y, the slots' floor 10 mm up, ribs 20 mm tall and two tines 90 mm tall at x = ± 60 mm between the slots,
static) stands at (0.50, 0.12) ± 15 / 25 mm, packed with six ceramic side plates (Ø 180 × 4 mm, 0.3 kg, μ 0.5) on edge,
their faces toward ± y: 8 mm between neighbours. The plate in one inner slot (1–4) has a blue rim; the other five are
static. An empty rack of the same kind (4 slots, 20 mm apart) stands at (0.42, −0.17) ± 15 / 20 mm. Tool station at (−0.02, −0.60), beyond the
counter's −y end (opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the snug fit is a breakable D6 joint world → plate
(`/World/Cell/Mech/PlateStick`) that locks the plate's height and rotation (transZ 0…0; rotX, rotY, rotZ locked; transX,
transY free), the plate hanging 2 mm above its slot's floor, so nothing else holds it while it sticks; PhysX breaks it
when its constraint force exceeds the plate's weight plus the hidden force (the event `plate_freed`). The ribs and tines guide it after.

## 2. Goal sentence
"Take the blue-rimmed plate out of the packed dish rack and stand it in a slot of the empty rack."

## 3. Design intent
A thin part packed between identical neighbours, reachable only at its top edge through gaps narrower than the
fingers: the tool must be thin enough for 8 mm gaps and grip a 4 mm rim firmly enough to pull the plate past a hidden
snug fit; the plate must leave in its own plane (it is as wide as the rack) and go down into a slot with 2.5 mm to
spare.

## 4. Why the stock gripper fails
The fingertips are 9 mm thick; between neighbouring plates there are 8 mm, and the rims all stand at the same height.
Opened across the blue rim, the fingertips land on the neighbours' rims (`controls/stock_only.py`: opens over the rim,
lowers until it touches, closes, lifts: the plate stays). Sturdy tongs with 9 mm fingers (`controls/wrong_tool.py`,
`tongs_thick`) do the same.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `tongs` (TPU95A
finger pair: each finger 25 mm wide (x) and 3 mm thick, its face on the carriage plane, down to z 93.5 mm; TCP (0, 0,
85) mm = the fingers' centre, 8.5 mm above their tips; opened to 9 mm each finger stands in the middle of a gap; closed
on the 4 mm rim it pushes from both sides). One tool change, one print. Wrong designs:
fingers thicker than ~6 mm, faces that cannot close on 4 mm, fingers too short to keep the hand above the rims.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `plate_in_empty_rack` | its centre within 8 mm of an empty-rack slot across (leaning on its tines is fine), 40 mm of the rack's middle along, its bottom within 6 mm of the floor, tilt < 12°, at the end |
| `released` | no robot/tool contact with the plate (> 5 mN), no vacuum hold, in the last row |
| `still` | the plate: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above (and in the slot) for the last ≥ 1 s |
| `nothing_dropped` | no plate–floor contact |
| `physics_integrity` | the plate dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Plate loose (2 mm up) → plate out of its slot (its bottom above the tines) → plate in the empty rack → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(40000 + seed)`): the packed rack's place (± 15 / 25 mm), the blue plate's slot (1–4),
the empty rack's place (± 15 / 20 mm). Hidden: the snug fit's force U(2, 5) N.

## 10. Assets and licences
The room, the counter, the racks and the plates are authored by the scene (this repository, CC-BY-4.0); the station is
the platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The snug fit is a breakable joint (the slot's friction is not modelled); the other five plates are static; a plate is a
32-sided convex disc and the racks' ribs and tines are boxes with 2.5 mm of play.
