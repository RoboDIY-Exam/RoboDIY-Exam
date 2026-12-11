# Nut into the hex pocket

| Field | Value |
|---|---|
| Setting / robot | Industrial: a steel fitter's bench in a maintenance bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `nut_spinner`); 1 tool change |
| Hidden property | how the hex pocket is turned (0–60°) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and fitter's bench of the gear task (bench top z = 0.80). A round steel fixture boss (static, 60 mm
across, 50 mm tall) at (0.50, 0.02) ± 15 mm, with a bore 22 mm across down to its floor 38 mm below its top, and in the
floor a hex pocket for an M8 nut (14 mm across its flats, 7 mm deep) turned U(0, 60)° (hidden). An M8 nut (a rigid
body: 13 mm across its flats, 6.5 mm thick, a hole 8 mm across, 5 g, μ 0.40) lies flat on the bore's floor over the
pocket, centred ± 0.3 mm, turned 15–45° off the pocket: it rests on its six corners at the pocket's edges (0.26–0.5 mm of
each corner on the floor). Real PhysX colliders: the boss's base, twelve pieces round the pocket and 24 sectors round
the bore; the nut as twelve pieces round its hole. No declared joints.

## 2. Goal sentence
"Seat the hex nut in the hex pocket at the bottom of the fixture's bore."

## 3. Design intent
A captive-nut fixture: a nut dropped down a bore lands on the rim of its pocket and has to be turned in from above,
blind. Nothing reports how the pocket is turned; the nut drops in when, pressed lightly and turned, it meets it. The
tool must reach down a bore narrower than the fingers, keep the nut on the bore's axis and turn it by friction.

## 4. Why the stock gripper fails
The fingertips (26 mm wide) are wider than the 22 mm bore: closed or open, lowered over the bore, they stop on the
boss's top and turn nothing (`controls/stock_only.py`). The reference spinner made as wide as the fingertips, 26 mm
(`controls/wrong_tool.py`, `wide_pad`), stops on the boss's top as well.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `nut_spinner`
(TPU95A flange tool: a stem 16 mm across down to a flat face 130 mm below the hand, and under it a tapered spigot,
7.4 to 5 mm across and 4 mm long, which centres the nut by its hole; TCP = the face's centre). One tool change, one
print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `nut_seated` | at the end the nut's underside within 0.5 mm of the pocket's floor, tilt ≤ 3° |
| `released_1s` | for the last ≥ 1 s no contact of the robot or its tool with the nut, nothing attached |
| `physics_integrity` | the nut dynamic with gravity at the end; no joint on it |

## 8. Stages
Nut turned to the pocket (within 6°) → seated → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(101000 + seed)`): the boss's place (± 15 mm), the nut's turn off the pocket (15–45°)
and its place (± 0.3 mm). Hidden: the pocket's turn U(0, 60)°.

## 10. Assets and licences
The boss and the nut are authored by the scene (this repository, CC-BY-4.0); the bench and the bay are those of the
gear task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The nut is turned by the friction of the printed face (TPU) against its top, against the friction of the floor under
its corners; PhysX's patch friction carries the turn. A real nut would sit on a thread or a chamfer; here the pocket
has square edges and 0.5 mm of play each way.
