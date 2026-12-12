# Sheet onto the press pins

| Field | Value |
|---|---|
| Setting / robot | Industrial: a steel fitter's bench in a maintenance bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `sheet_cup`); 1 tool change |
| Hidden property | how hard the oil film sticks the top sheet (4–6 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and fitter's bench of the gear task (bench top z = 0.80). A stacking fixture (static) at (0.44,
−0.24) ± 12 mm, turned ± 4°: a steel pallet plate 280 × 210 × 20 mm, a stack of blank aluminium sheets 12 mm high,
four yellow angle guides (30 mm tall) at the stack's corners, 2 mm clear of its edges. On the stack the top sheet (a
rigid body: 220 × 150 × 1.5 mm, 134 g, μ 0.30, two holes 8.5 mm across at ± 85 mm on its long centre line), its place
± 1.6 mm in the guides. A press's die (static, 250 × 170 × 30 mm) at (0.48, 0.24) ± 12 mm, turned ± 6°, with two
locating pins 6 mm across and 12 mm tall (coned tips, 4 mm) at ± 85 mm; the press (a C-frame: its column behind the
die, its arm and ram high above it) is visual. Real PhysX colliders: bench, pallet, stack, guides, die, pins; the
sheet as seven boxes round two square holes 8.5 mm across (round in its look).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the oil film (`/Mech/OilFilm`), a fixed joint
world → top sheet at its pose, PhysX breakForce = the hidden stick U(4, 6) N, breakTorque = the stick × 50 mm.

## 2. Goal sentence
"Take the top sheet off the stack and lay it on the press's die, its two holes over the die's two locating pins."

## 3. Design intent
Loading a press from a stack is a suction job: the sheet is thin, flat and oiled, the fixture's guides keep it from
being slid to an edge, and the oil film holds it down harder than a small cup can pull with the sheet's weight. Then it must go down over two
pins with 1.25 mm to spare, turned to the pins' line.

## 4. Why the stock gripper fails
The fingertips cannot get under a 1.5 mm sheet lying on the stack, and the guides leave 2 mm round it: lowered at its
edge, the fingers stop on the sheet and the guides; closed, they slide over its top (`controls/stock_only.py`). A
suction cup 10 mm across (`controls/wrong_tool.py`, `small_cup`) seals on the sheet but holds only 4.7 N, less than the
oil film and the sheet's weight together: pulled, it lets go.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `sheet_cup`
(TPU95A flange tool: a stem 12 mm across down to a suction cup 40 mm across, its lip 120 mm below the hand; it holds
60 N; TCP = the lip's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `sheet_on_the_pins` | at the end the sheet's underside within 0.5 mm of the die's top, tilt ≤ 1°, each hole's middle within 1.25 mm of a pin's axis |
| `never_on_the_bench` | the sheet never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with the sheet, nothing attached, the sheet moves ≤ 1 mm |
| `physics_integrity` | the sheet dynamic with gravity at the end; every joint on it declared; no suction joint left on |

## 8. Stages
Sheet off the stack (its underside 2 mm above the stack) → on the pins → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(99000 + seed)`): the fixture's place (± 12 mm) and turn (± 4°), the die's place
(± 12 mm) and turn (± 6°), the top sheet's place in its guides (± 1.6 mm). Hidden: the oil film's stick U(4, 6) N.

## 10. Assets and licences
The stacking fixture, the sheets, the die, its pins and the press are authored by the scene (this repository,
CC-BY-4.0); the bench and the bay are those of the gear task (SimReady props, Poly Haven textures and HDRI, CC0). The
Franka Panda is the robot of the platform.

## 11. Risks
The sheet is rigid: a real 1.5 mm sheet sags and peels from a single cup at its middle, which a real cell would meet
with two cups. The oil film is weak (4–6 N) because the platform's suction joint and a declared fixed joint pulling
against each other let the part drift in the cup beyond the platform's 4 mm limit before a stronger joint breaks. The oil film is a declared joint, not a simulated fluid: once it lets go the sheet does not stick again.
