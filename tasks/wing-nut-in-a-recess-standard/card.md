# Wing nut in a recess

| Field | Value |
|---|---|
| Setting / robot | Industrial: a maintenance bay, a fixture block on a fitter's bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `wing_key`); 1 tool change |
| Hidden property | which way the wing nut undoes (its thread hand) and its friction torque (0.8–1.2 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor, a block wall, steel shelving, a rack of spare gearboxes). The
robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80). A steel fixture block (120 × 120 × 50 mm,
static) stands at (0.46, 0.00) ± 15 / 30 mm; in the middle of its top a round recess Ø 36 × 40 mm (a 24-sector ring of
colliders inside the block's walls). At its floor a washer and an M8 stud (visual), and on them a zinc wing nut: a hub
Ø 12 × 9 mm and one wing plate 32 mm tip to tip, 2.5 mm thick, 1–13 mm above the nut's underside (oily zinc, μ 0.15
combine "min"); its rest angle U(0°, 180°). Tool station at (−0.02, −0.60) (opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the nut is the link of a fixed-base articulation
`/World/Cell/Mech/NutArt`, on a revolute joint about the stud's axis with a Coulomb friction torque (a saturated
velocity-0 drive, its maximum torque = the hidden 0.8–1.2 N m) and limits that let it turn only the undoing way, up to
1080° (which way is hidden: half the seeds each). The nut does not rise on the thread (not modelled). (The wing-nut
variant of `loosen-nut-in-counterbore`.)

## 2. Goal sentence
"Undo the wing nut at the bottom of the recess by two full turns."

## 3. Design intent
Reach and torque in a confined space, through the part's own lever: the wings are there to be turned, but the recess
leaves no room for fingers round them, so the tool must go down either side of the thin wings, take the torque on them,
find the undoing way by a guarded test turn and turn the nut two full turns in strokes, lifting off and lining up with
the wings again (they repeat every 180°).

## 4. Why the stock gripper fails
Opened round the hub, the fingers (9 mm thick, 26 mm wide) do not fit the 36 mm recess; a single fingertip beside a wing
does not reach down while the other finger stands on the block's top. Closed, they fit but stand on the wings' top
edges, and on the oily zinc (μ 0.15) even a 200 N press turns nothing like 0.8 N m (`controls/stock_only.py`: closed
fingertips on the wings, pressed 2 mm further, the wrist turned 60° each way). A key whose prongs are 1.8 mm apart
across the 2.5 mm wing (`controls/wrong_tool.py`, `wing_key_narrow`) stands on the wings' top.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `wing_key` (PA12
flange tool: a stem, a disc Ø 31 mm and under it four prongs 25 mm long, 7 × 4 mm, two either side of each wing: 7–14 mm
out along the wing, 2–6 mm either side of it (4 mm apart across the wing, 14 mm across the hub); TCP (0, 0, 100) = the
middle of the prongs' lower ends). Boxes: the printer's collision decomposition keeps them exact. One tool change, one
print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `undone` | the nut turned ≥ 720° the undoing way at some time |
| `released` | no robot/tool contact with the nut (> 5 mN) in the last row |
| `hold_1s_final` | no robot/tool contact with the nut and its angular speed < 0.1 rad/s for the last ≥ 1 s |
| `physics_integrity` | the nut dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Nut turning (30° the undoing way) → one turn (360°) → undone (720°) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(58000 + seed)`): the block's place (± 15 / 30 mm), the nut's rest angle U(0°, 180°).
Hidden: which way the nut undoes (either, half the seeds each) and its friction torque U(0.8, 1.2) N m.

## 10. Assets and licences
The bay, the bench, the block, the stud, the washer and the nut are authored by the scene (this repository, CC-BY-4.0);
the shelving, totes and drums are NVIDIA SimReady assets; the station is the platform's; Poly Haven HDRI (CC0). The
Franka Panda is the robot of the platform.

## 11. Risks
The thread is a friction drive with one-way limits (the nut's rise and the thread's lock-up are not modelled). The
wings are one convex plate; their rounded tips are visual.
