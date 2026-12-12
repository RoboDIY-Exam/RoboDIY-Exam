# Stir bar from the flask

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy lab bench; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `bar_tweezers`); 1 tool change |
| Hidden property | how hard the stirrer's magnet holds the bar (0.5–1.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab of the crucible task (bench top z = 0.80). A magnetic stirrer (static: a plate 160 × 160 mm, its top at z =
0.860) at (0.52, 0.08) ± 15 mm, and on it an empty 250 mL Erlenmeyer flask (static: 85 mm across at its foot, a cone up
to its shoulder at 105 mm, a neck 34 mm across inside up to its mouth at 145 mm). On its floor, within 2 mm of its
middle, a PTFE stir bar (a rigid body: 25 mm long, 8 mm across, 8 g, μ 0.2), turned U(0°, 180°), held down by the
stirrer's magnet (a declared fixed joint, breakForce U(0.5, 1.5) N hidden). A paper towel (static, 200 × 200 mm) at
(0.42, −0.22) ± 12 mm. Real PhysX colliders: the bench, the stirrer's body, the flask (its floor and 32 × 3 wall
sectors up its cone and neck), the towel, the bar (one convex piece).

## 2. Goal sentence
"Get the stir bar out of the flask and lay it on the paper towel."

## 3. Design intent
Picking something small out of the bottom of a narrow-necked vessel: the hand does not go into the neck and the stock
fingertips reach 47 mm below it, while the bar lies 138 mm below the mouth. The tool has to be long and thin enough to
pass the neck either side of the bar and to pinch a slippery cylinder hard enough to pull it off the magnet.

## 4. Why the stock gripper fails
Over the neck, the hand stops on the flask's mouth with the fingertips far above the bar (`controls/stock_only.py`).
Tweezers 68 mm shorter (`controls/wrong_tool.py`, `short_tweezers`, blades reaching 110 mm) stop the same way.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `bar_tweezers`
(PA12 finger pair: two blades 5 × 2 mm reaching 178 mm below the finger joints; TCP = between the blades, 3 mm above
their tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bar_on_the_towel` | at the end its middle within 70 mm of the towel's centre, its lowest point within 2 mm of the towel |
| `never_dropped` | it never touches the bench or the stirrer (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the bar dynamic with gravity at the end; only the declared magnet joint on it |

## 8. Stages
Bar out of the flask (its lowest point above the mouth) → on the towel → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(117000 + seed)`): the stirrer and flask's place (± 12 / 15 mm), the bar's place on the
floor (± 2 mm) and its turn (0–180°), the towel's place (± 12 mm). Hidden: the magnet's hold U(0.5, 1.5) N.

## 10. Assets and licences
The stirrer, the flask, the bar and the towel are authored by the scene (this repository, CC-BY-4.0); the lab is that
of the crucible task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The magnet is a fixed joint that breaks once pulled harder than its hold; it does not pull the bar back afterwards.
The flask's glass is drawn see-through; its colliders are the convex sectors of its wall.
