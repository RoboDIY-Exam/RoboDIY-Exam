# Bearing press, hidden stub

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `bearing_driver`); 1 tool change |
| Hidden property | how far the stub stands above the seated bearing (2–14 mm); how hard the bearing goes in (40–60 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). The robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80).
A steel bearing housing (120 × 100 × 50 mm, bolted down) stands at (0.48, 0.05) ± 20 / 25 mm, turned ± 15°. In its top
face is a bore 30.2 mm across and 12 mm deep; a ball bearing (30 mm outside, 14 mm bore, 9 mm wide) has been started
into it (its underside 0.5 mm in). From the middle of the bore's floor a shaft stub 13 mm across stands up through the
bearing's hole, its top 2–14 mm above where the seated bearing's top will be. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the housing and the bearing are a fixed-base
articulation (`/Mech/Press`: the housing its root link, anchored to the world; collisions between them off: the joint
guides the bearing). The bearing slides down the bore on a prismatic joint along z (`/Mech/Press/Fit`, 0 to 11.5 mm
in) with a friction drive (a saturated velocity-0 drive, damping 10⁵ N s/m, capped at the hidden press force).

## 2. Goal sentence
"Press the ball bearing down into its bore until it sits on the bore's floor."

## 3. Design intent
Press on the right surface, around an obstacle of unknown height: a bearing is driven home by pressing on its rings, and
the stub in its middle means the driver must be hollow, deeper than the stub stands; the press force is found only by
pressing.

## 4. Why the stock gripper fails
The bearing starts 8.5 mm proud of the housing's face; the stock fingers can push it down to flush, but the 9 mm
fingertips do not fit the 8.6 mm between the stub and the bore's wall, so they stop on the face 3 mm short of home
(`controls/stock_only.py`: closed, then open 12 mm either side of the stub, twice). A flat driver (`controls/wrong_tool.py`,
`bearing_driver_solid`: a solid 20 × 20 mm block) presses the bearing down until its face meets the stub's top, 2–14 mm
short of home.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `bearing_driver`
(PA12 flange tool: a stem, a disc 29 mm across and under it four blades 6 mm wide and 40 mm long, 8.5–14 mm out from
the axis at 90° steps; TCP (0, 0, 100) = the middle of the blades' lower ends). Boxes, not a round tube: the printer's
collision decomposition keeps them exact, where a tube's bore can come out narrower. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bearing_home` | at the end the bearing has gone ≥ 11.0 mm of its 11.5 mm down the bore |
| `released` | no robot/tool contact with it (> 5 mN) in the last row |
| `hold_1s_final` | for the last ≥ 1 s: home, untouched, speed < 1 cm/s |
| `physics_integrity` | the bearing dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Bearing below the face (8.5 mm in) → bearing home → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(57000 + seed)`): the housing's place (± 20 / 25 mm) and yaw (± 15°). Hidden: the stub's
height above the seated bearing U(2, 14) mm, the press force U(40, 60) N.

## 10. Assets and licences
The bench, the housing, the stub and the bearing are authored by the scene (this repository, CC-BY-4.0); the bay
backdrop is that of the bushing task (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI
(CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The press fit is a friction drive on a prismatic joint, not contact friction; the bearing does not collide with the
housing (the joint guides it), only with the tools. The bearing's balls and seals are visual.
