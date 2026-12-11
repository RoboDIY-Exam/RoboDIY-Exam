# Flush dowel pin out

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `pin_punch`); 1 tool change |
| Hidden property | how far down the hole the pin sits (4–7 mm); how hard the press fit holds it (push-out force 30–50 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). The robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80;
a bench vice at the far corner, visual). A steel jig plate (140 × 90 × 25 mm, static, bolted down) stands on two blued
steel parallels (140 × 18 × 40 mm, under its long edges) at (0.48, 0.06) ± 20 / 30 mm, turned ± 15°. ± 25 mm along its
length from its centre runs a reamed through hole 6 mm across. A hardened dowel pin (6 mm; its collider a 16-sided
prism 5.94 mm across; 14–17 mm long; 15 g, heavier than a real 3–4 g pin for solver stability; μ 0.3) is pressed into
it, its top 4–7 mm down the hole and its bottom 4 mm up from the plate's underside. Between the parallels, right under
the hole, stands an orange catch tray (70 × 44 × 12 mm, static). Tool station at (−0.02, −0.60), beyond the bench's −y
end.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the press fit is a breakable D6 joint (world →
pin at its pressed-in pose; transZ limit [0, +0.5] mm, the other axes free): it resists only being pushed down (the
hole, a ring of convex sectors 0.03 mm clear of the pin, holds it sideways); PhysX breaks it when the push exceeds the
hidden force, and the free pin drops through the hole.

## 2. Goal sentence
"Drive the dowel pin out of the jig plate into the catch tray under it."

## 3. Design intent
A part with nothing to grip and no room to reach it: the pin sits down a hole far narrower than any finger, at a depth
found only by touch, and comes out only when pushed hard; a pin punch (a thin rod, long enough for the deepest pin)
drives it through, as a fitter would.

## 4. Why the stock gripper fails
The pin's top is 4–7 mm down a 6 mm hole and its bottom 4 mm up from the plate's underside: a 9 × 26 mm fingertip,
square on or tilted, reaches at most 3 mm into a 6 mm hole and stands on the plate (`controls/stock_only.py`: the
closed tips pushed down on the hole, then a pinch round it). A punch whose rod is 7 mm across (`controls/wrong_tool.py`,
`pin_punch_fat`) stands on the plate round the hole.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `pin_punch` (PA12
flange tool: a stem 10 × 10 mm and under it a round rod 4.5 mm across and 25 mm long; TCP (0, 0, 105) = the rod's tip).
One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `out_of_plate` | both of the pin's ends at least 1 mm below the plate's underside at some time |
| `in_tray` | at the end its centre inside the tray's walls and below their tops |
| `released` | no robot/tool contact with it (> 5 mN) in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no pin–floor contact > 0.5 N |
| `physics_integrity` | the pin dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Pin out of the plate → pin in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(55000 + seed)`): the plate's place (± 20 / 30 mm) and yaw (± 15°), the hole's place
along the plate (± 25 mm). Hidden: how far down the pin's top sits U(4, 7) mm, the push-out force U(30, 50) N.

## 10. Assets and licences
The bench, the jig plate, the parallels, the pin and the tray are authored by the scene (this repository,
CC-BY-4.0); the bay backdrop is that of the bushing task (SimReady shelving, totes and drums from the image); Poly Haven
warehouse HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The press fit is a breakable joint (PhysX measures its constraint force each step); the pin's mass and inertia are
raised. Once free, the pin drops through the hole by gravity: a real press-fitted pin would have to be driven all the
way through.
