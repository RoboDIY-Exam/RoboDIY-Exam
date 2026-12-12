# Knobless lid onto the pot

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a kitchen counter; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `lid_cup`); 1 tool change |
| Hidden property | how hard the water film holds the lid to the draining board (2.5–4.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the carafe task (counter top z = 0.80). A steel saucepan (static: 200 mm across, 110 mm tall, its rim
at z = 0.910, its long handle level toward +y) at (0.50, 0.14) ± 12 mm. A wet draining board (static, 300 × 260 ×
12 mm, turned ± 5°) at (0.40, −0.22) ± 10 mm, and on it, ± 25 mm, the saucepan's lid (a rigid body: aluminium, 208 mm
across, 220 g, μ 0.35): its rim's underside flat, a low dome rising at 15° to a flat patch 44 mm across, 24.5 mm up,
where the knob snapped off flush. Real PhysX colliders: the counter, the board, the saucepan (its bottom, 32 wall
sectors, its handle), the lid (one convex piece). A water film holds the lid to the board (declared joint).

## 2. Goal sentence
"Put the saucepan's lid, whose knob broke off, from the wet draining board onto the saucepan."

## 3. Design intent
Picking up a lid that has lost its knob: it lies flat on its rim, wider than the hand opens, and the only flat place
on it is the small patch the knob left. A suction cup has to fit that patch (a wider one sits on the dome's slope and
does not seal), break the water film straight up and set the lid on the rim, centred, with a few millimetres to spare.

## 4. Why the stock gripper fails
The lid is 208 mm across and the fingers open 80 mm; it lies flat on its rim with a low dome and nothing standing up
to pinch: opened across its rim or its middle and lowered, the fingertips stop on it and close on nothing
(`controls/stock_only.py`). A suction cup 60 mm across (`controls/wrong_tool.py`, `wide_cup`) is wider than the flat
patch: its lip rests on the 15° slope round it and the cup does not seal.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `lid_cup`
(TPU95A flange tool: a stem 12 mm across down to a suction cup 36 mm across, its lip 100 mm below the hand; it holds
60 N on the patch; TCP = the lip's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `lid_on_the_pot` | at the end its underside within 1 mm of the rim, tilt ≤ 1.5°, its middle within 3 mm of the pan's axis |
| `never_dropped` | it never touches the counter (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the lid dynamic with gravity at the end; only the declared water film on it; no suction joint left on |

## 8. Stages
Lid off the board (its underside 3 mm up) → on the pot → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(106000 + seed)`): the saucepan's place (± 12 mm), the board's place (± 10 mm) and turn
(± 5°), the lid's place on the board (± 25 mm, ± 20 mm). Hidden: the water film's stick U(2.5, 4.5) N.

## 10. Assets and licences
The saucepan, the draining board and the lid are authored by the scene (this repository, CC-BY-4.0); the kitchen is
that of the carafe task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The water film is a fixed joint with a break force, so it lets go all at once rather than peeling. The lid's collider
is its convex outline (the dome is solid in its collider): nothing reaches under the dome in this task.
