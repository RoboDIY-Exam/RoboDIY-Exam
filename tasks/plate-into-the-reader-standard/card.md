# Plate into the reader

| Field | Value |
|---|---|
| Setting / robot | Lab: molecular-biology lab, epoxy bench; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `plate_jaws`); 1 tool change |
| Hidden property | how hard the reader's drawer slides (2–5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab and bench of the dewar task (bench top z = 0.80; robot at the origin on a riser; tool station at
(−0.02, −0.60)). A microplate reader (300 × 260 × 105 mm, static, its case a collider round the drawer's tunnel 120 mm
wide and 40 mm high, 45 mm above the bench) at (0.73, 0.10) ± 10/15 mm. Its drawer (a rigid body, 0.4 kg) is out: a
carrier 150 × 110 mm, its floor 4 mm thick, a recess 129.2 × 87.0 mm at the floor whose 6 mm walls flare 1.3 mm outward
to the top, finger notches 40 mm wide through the long walls at their middle, a front lip 4 × 110 × 25 mm, a red A1
mark. A 96-well plate (a rigid body, 127.76 × 85.48 × 14.35 mm, 60 g, μ 0.4, a red A1 tag) lies on the bench at
(0.40, −0.20) ± 10 mm, turned U(−12°, 12°).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the drawer's slide, a D6 joint world → drawer along x
from 0 (out) to 150 mm (in, the lip flush with the reader's front), every other axis locked, with a capped linear drive
along x (velocity target 0, damping 1e4, force cap = the hidden slide friction, U(2, 5) N).

## 2. Goal sentence
"Put the 96-well plate into the plate reader's drawer, A1 corner first as marked, and close the drawer."

## 3. Design intent
A daily lab step around a standard part whose size is fixed by the SBS standard: 85.5 mm across, wider than the stock
fingers open, and flat on the bench with nothing under it to hook. Jaws that open wider are the tool; the carrier's
finger notches tell where they can go, and its 0.7 mm fit asks for an accurate, square placement with A1 where it is
marked. Then the drawer is pushed home against an unknown friction.

## 4. Why the stock gripper fails
The plate is 85.5 × 127.8 mm and the stock fingers open 80 mm: across either side, or a corner, the fingertips land on
its edges; it lies flat with no gap under it. `controls/stock_only.py` (the open jaws down over the plate across its
short side, its long side and a corner, closing each time; then the drawer pushed in): the plate stays on the bench.
Jaws whose faces stand only 2 mm outside the stock ones (`controls/wrong_tool.py`, `narrow_jaws`, 84 mm fully open)
land on its edges too.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `plate_jaws` (PA12
finger pair: under each carriage a block 16 × 10 mm down to z 24, then a blade 16 mm wide and 4 mm thick whose gripping
face stands 6 mm outside the stock plane, down to z 60; faces 92 mm apart fully open; TCP (0, 0, 52) = between the
faces, 8 mm above the tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `plate_in_recess` | middle within 2 mm of the recess's middle in x and y, underside within 1 mm of its floor, yaw < 3° from A1 as marked, tilt < 3°, in the last row |
| `drawer_closed` | pushed in ≥ 147 of 150 mm, in the last row |
| `released_and_still_1s` | both for the last ≥ 1 s, no robot/tool contact with the plate or the drawer, the plate still |
| `nothing_dropped` | no plate–floor contact > 0.5 N |
| `physics_integrity` | the plate and the drawer dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Plate lifted (20 mm) → plate in the recess → drawer closed → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(76000 + seed)`): the reader's place (± 10 mm in x, ± 15 mm in y), the plate's place
(± 10 mm) and turn (± 12°); hidden: the drawer's slide friction, U(2, 5) N.

## 10. Assets and licences
The reader, its drawer and the plate are authored by the scene (this repository, CC-BY-4.0); the lab and the bench are
those of the dewar task (SimReady stool and bin from the image; Poly Haven surgery HDRI, CC0). The Franka Panda is the
robot of the platform.

## 11. Risks
The drawer is guided by its joint only; the plate is a single box collider (the wells are visual); the hand passes
8 mm above the reader's top at the end of the push.
