# Melon into the fruit bowl

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a kitchen counter; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A finger pair `melon_jaws`); 1 tool change |
| Hidden property | how heavy the melon is (1.2–2.0 kg) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the carafe task (counter top z = 0.80). A round honeydew melon (a rigid body: a sphere 140 mm across,
1.2–2.0 kg hidden, μ 0.6) sits on a cork ring (static: 76/112 mm across, 14 mm tall) at (0.44, −0.20) ± 15 mm. A
wide ceramic fruit bowl (static: a flat floor 160 mm across at z = 0.810, a wall up to its rim, 300 mm across inside,
75 mm above the floor) at (0.52, 0.16) ± 15 mm. Real PhysX colliders: the counter, the ring (24 sectors), the bowl
(its floor and 4 × 32 wall pieces), the melon (one convex piece). No declared mechanism.

## 2. Goal sentence
"Put the melon from its cork ring into the fruit bowl."

## 3. Design intent
Picking up something far wider than the hand opens: the stock fingers open 80 mm and the melon is 140 mm across, so
the fingers have to be printed standing out from the carriages, opening wider than the melon; they must grip hard
enough for a weight that is not reported.

## 4. Why the stock gripper fails
Opened fully (80 mm) over the melon, the fingertips stop on its top and close on nothing
(`controls/stock_only.py`). Jaws whose prongs stand only 15 mm outward (`controls/wrong_tool.py`, `narrow_jaws`) open
to 110 mm, still narrower than the melon.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `melon_jaws`
(TPU95A finger pair: each finger a bridge out to 47 mm and a prong 24 × 12 mm down to 110 mm below the finger joint,
its gripping face 35 mm outward, so the jaws open from 70 to 150 mm; TCP = between the prongs, 15 mm above their
tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `melon_in_the_bowl` | at the end its middle within 60 mm of the bowl's centre, below the rim |
| `never_dropped` | it never touches the counter (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the melon dynamic with gravity at the end; no joint on it |

## 8. Stages
Melon lifted (10 mm off its ring) → in the bowl → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(111000 + seed)`): the melon's place (± 15 mm) and the bowl's place (± 15 mm). Hidden:
the melon's mass U(1.2, 2.0) kg.

## 10. Assets and licences
The melon, the cork ring and the bowl are authored by the scene (this repository, CC-BY-4.0); the kitchen is that of
the carafe task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The melon is a rigid sphere (a convex hull of 146 points): it does not give under the jaws, so the grip is two small
contacts at its middle, held by friction.
