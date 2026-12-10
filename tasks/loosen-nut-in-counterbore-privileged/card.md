# Loosen the nut in the counterbore

| Field | Value |
|---|---|
| Setting / robot | Industrial: a maintenance bay, a fixture block on a fitter's bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 socket `socket`); 1 tool change |
| Hidden property | which way the nut loosens (its thread hand) and its friction torque (0.15–0.35 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor, a block wall, steel shelving, a rack of spare gearboxes). The
robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80). A steel fixture block (120 × 120 × 50 mm,
static) stands at (0.46, 0.00) ± 15 / 30 mm; in the middle of its top a counterbore Ø 24 × 40 mm (a 24-sector ring of
colliders inside the block's walls). At its floor a washer and an M8 stud (visual), and on them a zinc hex nut (13 mm
across flats, 6.5 mm tall), its rest angle U(0°, 60°). Tool station at (−0.02, −0.60), beyond the bench's −y end
(opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the nut is the link of a fixed-base articulation
`/World/Cell/Mech/NutArt`, on a revolute joint about the stud's axis with a Coulomb friction torque (a saturated
velocity-0 drive, its maximum torque = the hidden 0.15–0.35 N m) and limits that let it turn only the loosening way, up
to 1080° (which way is hidden: half the seeds each). The nut does not rise on the thread (not modelled).

## 2. Goal sentence
"Loosen the hex nut at the bottom of the counterbore by two full turns."

## 3. Design intent
Reach and torque in a confined space: the tool must fit a 24 mm bore 40 mm deep, take the nut's hex with enough play
to go over it but not so much that it rounds it, find the loosening way by a guarded test turn, and turn it two full
turns with a wrist that turns only so far at a time: in strokes, lifting off and lining up again.

## 4. Why the stock gripper fails
The fingertips are 26 mm wide: they do not go into the 24 mm counterbore, open or closed; they stop on its mouth and
turn nothing (`controls/stock_only.py`: lowers the closed fingertips onto the mouth and turns the wrist back and forth;
the nut does not move). A socket for a 12 mm nut (`controls/wrong_tool.py`, `socket_small`: hex 12.4 mm across flats)
stops on the nut's top.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `socket` (PA12
flange tool: the mount pad and a tube Ø 20 mm down to z 70 mm, with a hex socket 14.6 mm across flats and 9 mm deep at
its tip (0.8 mm of play on each flat, ~16° of play in turn) and a Ø 10 mm bore 16 mm deep for the stud above it; its
corners point along the tool's x; TCP (0, 0, 70) mm = the tip's centre). One tool change, one print. Wrong designs: a
tube wider than ~22 mm, a hex smaller than the nut's corners (13 mm across flats plus play) or so large it slips round
the corners (> ~15 mm), no room for the stud, too short for 40 mm.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `loosened` | the nut turned ≥ 720° the loosening way at some time |
| `released` | no robot/tool contact with the nut (> 5 mN) in the last row |
| `hold_1s_final` | no robot/tool contact with the nut and its angular speed < 0.1 rad/s for the last ≥ 1 s |
| `physics_integrity` | the nut dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Nut turning (30° the loosening way) → one turn (360°) → loose (720°) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(39000 + seed)`): the block's place (± 15 / 30 mm), the nut's rest angle U(0°, 60°).
Hidden: which way the nut loosens (either, half the seeds each) and its friction torque U(0.15, 0.35) N m.

## 10. Assets and licences
The bay, the bench, the block, the stud, the washer and the nut are authored by the scene (this repository, CC-BY-4.0);
the shelving, totes and drums are NVIDIA SimReady assets; the station is the platform's; Poly Haven HDRI (CC0). The
Franka Panda is the robot of the platform.

## 11. Risks
The thread is a friction drive with one-way limits (the nut's rise and the thread's lock-up are not modelled); a hex
in a hex socket with 0.8 mm of play is a corner-on-flat contact between convex hulls.
