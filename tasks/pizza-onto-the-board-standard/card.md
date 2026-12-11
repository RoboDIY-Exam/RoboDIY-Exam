# Pizza onto the board

| Field | Value |
|---|---|
| Setting / robot | Home kitchen (BEHAVIOR-1K `Beechwood_0_int`, the kitchen only); Franka Panda, one arm, fixed base on a cart, facing −x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house and the pizza are BEHAVIOR-1K assets, the rest is the task's own |
| DIY | ×1 (pizza `tongs`, TPU95A finger pair); 1 tool change |
| Hidden property | the baking sheet's friction on the pizza (0.15 / 0.30 / 0.55 / 0.80) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of `pizza-service-clear-plate-cover` (BEHAVIOR-1K `Beechwood_0_int`, only `kitchen_0`; island top z =
0.87 m; the arm on a cart at (0.40, −7.42, 0.78) facing −x), without the warming dome and the side table: a rimmed
baking sheet (380 × 420 mm, 16 mm rim) holding the BEHAVIOR-1K pepperoni pizza `pizza/vyfhkm` (264–302 mm, 0.75 kg),
and a round wooden pizza board (Ø 380 × 25 mm, 1.6 kg) north of it. The tool station is a cabinet north of the cart with
a 400 × 220 mm opening. No declared mechanism. (The short version of K01: old card T1-B.)

## 2. Goal sentence
"Move the pizza from the baking sheet onto the pizza board."

## 3. Design intent
A wide, flat part inside a rimmed container: it can be taken only from the sides of its rim, so the tool must span the
pizza (264–302 mm, far beyond the 80 mm stroke), reach down inside the 16 mm rim and grip at several points; how well
the sheet holds the pizza back is found only by the test lift.

## 4. Why the stock gripper fails (measured)
As in `serve-pizza-under-warming-dome`: the 80 mm stock fingers cannot grasp a 264–302 mm pizza lying inside the sheet's
16 mm rim (`controls/stock_only.py`: four rim pinches with a test lift each; the pizza never rises). Tongs that open to
only 264 mm (`controls/wrong_tool.py`, `tongs` under controls/: 115 mm outriggers) come down on the crust instead of
either side of it, and no grip passes the test lift.

## 5. Tool structure
Open set. T00 → `tongs` (TPU95A finger pair: two outriggers with two contact bumps each, 240–320 mm apart; TCP = the
midpoint between the jaws at the bumps' mid-height). One tool change, one print. Recovery: a failed rim grip is set
down, slid to the middle of the sheet and retried at another jaw angle.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Pizza on the board (touching the board only; centre within 40 mm of the board's centre; underside −3…+12 mm from the
board's top; tilt < 10°). Released and still for the last ≥ 1 s. Clean (the pizza touches nothing but the sheet, the
board, the robot and its tools). Sheet stays (< 5 mm, < 5°). Board stays (< 30 mm, < 5°). Physics integrity.

## 8. Stages
Pizza off the sheet (touching only the robot or its tools, its underside ≥ 10 mm above the sheet's floor) → pizza on
the board → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(3400 + seed)`): the sheet's centre (±20 mm in x, ±15 mm in y), the pizza's scale
(0.56–0.64), place in the sheet and rotation; the board (±10 mm, ±6 mm). Hidden: the sheet's friction (one of 0.15 /
0.30 / 0.55 / 0.80).

## 10. Assets and licences
The house `Beechwood_0_int` and the pizza `pizza/vyfhkm` are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence:
downloaded by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The sheet, the
board, the cart and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the
robot of the platform.

## 11. Risks
The BEHAVIOR pizza's collider is a faceted disc: the rim grip meets a corner or a facet, so the reference tries
several jaw angles. OmniGibson keeps the poses of moving bodies in Fabric, not USD: the platform reads them from the
physics tensors (`og_backend.world_matrix`). An episode builds the house in about 2 minutes and steps at about half
real time on Ada-2 under load.
