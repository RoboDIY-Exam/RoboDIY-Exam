# Spoon out of the carafe

| Field | Value |
|---|---|
| Setting / robot | Kitchen counter; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `long_tweezers`); 1 tool change |
| Hidden property | which way the spoon leans inside the carafe |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (visual: tiled floor, a splashback, sage wall cabinets, a window, a fridge, a kettle, a fruit bowl). The robot
stands on a 12 mm riser plate on the counter (top z = 0.80). A glass water carafe stands at (0.48, 0.06) ± 15 / 30 mm:
a body Ø 110 mm (104 inside) up to 150 mm, a shoulder narrowing to a neck Ø 40 mm (34 inside) from 200 mm, its mouth
250 mm up; glass and water 2 kg, one free rigid body (the water is visual). A steel teaspoon (140 mm, 25 g, μ 0.3; a
bowl 42 × 28 × 7 mm, a handle 2.5 mm thick, 7–11 mm wide) lies inside: its bowl on the bottom against the wall, its
handle leaning across to the wall opposite (end about 95 mm up), toward a hidden azimuth U(0°, 360°). A saucer (Ø 190,
static) stands at (0.40, −0.20) ± 15 / 20 mm. Tool station at (−0.02, −0.60).

**Declared mechanisms**: none.

## 2. Goal sentence
"A teaspoon fell into the water carafe. Get it out onto the saucer without tipping the carafe."

## 3. Design intent
Reach through a narrow opening into a deep closed vessel: the tool must be long and thin enough to go down a 34 mm neck
with the hand outside, still close on the handle and hold a 25 g spoon with the long lever's derated grip; which way the
spoon leans is found by looking.

## 4. Why the stock gripper fails
The hand (63 × 200 mm) does not enter the 34 mm neck, and the stock fingers reach only 47 mm below its face: the
fingertips stop about 200 mm above the counter, 100 mm or more above the spoon. Tipping the carafe to pour the spoon out
spills it (more than 10°). `controls/stock_only.py` puts the closed fingers down the neck until the hand meets the mouth
and sweeps them round there: nothing is reached. Tweezers too short (`controls/wrong_tool.py`, `short_tweezers`: 80 mm
blades) stop with the hand on the mouth, far above the handle.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `long_tweezers`
(PA12 finger pair: a stem, a short neck tapering to a blade 5 × 3.5 mm down to z 200, 184 mm of blade, and a bump
2.4 × 2.4 mm standing 1.2 mm off each blade's inner face at z 196; open 15 mm the pair is 24 × 5 mm across; 21 N per jaw
at TCP z 196; TCP (0, 0, 196) = between the bumps). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `spoon_on_saucer` | at the end out of the carafe, its centre of mass over the saucer's floor: ≤ 80 mm from the saucer's centre (floor radius 85 mm) and ≤ 25 mm above it |
| `carafe_upright` | the carafe never tipped beyond 10° and ends ≤ 30 mm from where it stood |
| `released_and_still_1s` | for the last ≥ 1 s: on the saucer, no robot/tool contact with the spoon (> 5 mN), moved < 2 mm |
| `physics_integrity` | the spoon and the carafe dynamic with gravity at the end; no joint on them |

## 8. Stages
Spoon lifted (its centre 100 mm above the carafe's floor) → spoon out of the carafe → spoon on the saucer → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(61000 + seed)`): the carafe's place (± 15 / 30 mm), the saucer's place (± 15 / 20 mm).
Hidden: the spoon's lean azimuth U(0°, 360°).

## 10. Assets and licences
The counter, the carafe, the spoon and the saucer are authored by the scene (this repository, CC-BY-4.0); the kitchen
backdrop is that of the bottle task; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The water is visual only: its weight is in the carafe's mass and a spill is a tilt over 10°. The spoon settles from its
start pose (leaning at 45°) in the first second. The carafe is free on the counter: a hard push from a tool moves it.
