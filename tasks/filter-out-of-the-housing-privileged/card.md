# Filter out of the housing

| Field | Value |
|---|---|
| Setting / robot | Industrial: a steel fitter's bench in a maintenance bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `filter_hook`); 1 tool change |
| Hidden property | how hard the cartridge's O-ring holds it in its seat (2–4 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and fitter's bench of the gear task (bench top z = 0.80). An open filter housing (static: a steel
canister 100 mm across, its bore 80 mm across and 200 mm deep, its rim at z = 1.015) at (0.52, 0.08) ± 12/15 mm. In
the bore, within 3 mm of its axis, the used cartridge (a rigid body: 68 mm across, 100 mm tall, 500 g, μ 0.40) with
an upright wire bail on its end cap (a loop 24 mm across, 20 mm inside, of 4 mm wire, facing U(0, 180)°; its top 71
mm below the rim). A drip tray (static, 200 × 160 × 20 mm) at (0.42, −0.22) ± 12 mm. Real PhysX colliders: the
bench; the housing's floor and 32 wall sectors; the cartridge's body, stud and twelve wire pieces of its bail; the
tray's floor and walls. The O-ring holds the cartridge in its seat (declared joint).

## 2. Goal sentence
"Lift the used filter cartridge out of its housing by its bail and stand it in the drip tray."

## 3. Design intent
Pulling a part out of a deep bore by a feature the fingers cannot reach: the hand does not go into the bore and the
fingertips reach short of the bail, so a long hook has to go down the bore, thread the bail along its axis, pull the
cartridge out of its O-ring seat, bring it up level out of the housing and stand it in the tray, then come back out
of the bail the way it went in.

## 4. Why the stock gripper fails
The hand (63 × 200 mm) does not go into the 80 mm bore and the fingertips reach 47 mm below it: lowered over the bore
they stop at the rim, about 24 mm above the bail, and close on nothing (`controls/stock_only.py`). A hook whose bar is
only 70 mm below the hand (`controls/wrong_tool.py`, `short_hook`) is stopped by the rim before it gets down to the
bail.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `filter_hook`
(PA12 flange tool: a rod 6 × 6 mm reaching 135 mm below the hand, at its foot a bar 5 × 5 mm out along +x to x 18, its
last 4 mm turned up 7 mm, a notch 6 mm wide between two ridges on its top that holds the bail's wire, so the
cartridge hangs centred; TCP = the middle of the notch's floor, (9, 0, 130)). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cartridge_in_the_tray` | at the end its middle inside the tray's walls, its bottom on the tray's floor, tilt ≤ 15° |
| `never_dropped` | it never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the cartridge dynamic with gravity at the end; only the declared O-ring's joint on it |

## 8. Stages
Cartridge out of the housing (its lowest point above the rim) → in the drip tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(113000 + seed)`): the housing's place (± 12 mm, ± 15 mm), the cartridge's place in the
bore (± 3 mm) and the way its bail faces (0–180°), the tray's place (± 12 mm). Hidden: the O-ring's hold U(2, 4) N.

## 10. Assets and licences
The housing, the cartridge and the drip tray are authored by the scene (this repository, CC-BY-4.0); the bench and the
bay are those of the gear task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the robot of
the platform.

## 11. Risks
The bail is twelve straight pieces of wire, so its inside is a 12-sided polygon. The O-ring's hold is a fixed joint
with a break force: the cartridge comes free all at once. The cartridge hangs from the bar by its bail and can swing:
it is brought to the bore's axis before it comes up the bore (6 mm to spare).
