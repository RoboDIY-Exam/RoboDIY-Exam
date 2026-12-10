# Pull the bushing out of the bore

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 inside-grip finger pair `expander`); 1 tool change |
| Hidden property | how hard the press fit holds the bushing (pull-out force 20–35 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). The robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80;
x −0.34…0.80, y −0.50…0.72; a bench vice at the far corner, visual). A cast-iron gearbox housing (180 × 140 × 90 mm,
static, bolted down) stands at (0.48, 0.08) ± 20 / 30 mm, turned ± 15°. In its machined top face, ± 20 mm along its
length from its centre, is a blind bore 22.6 mm across; a bronze bushing (22 mm outside, 12 mm inside, 16–22 mm long,
8.8 g/cm³; inertia raised to 1e-5 kg m² for solver stability; μ 0.5) sits on the bore's floor, its top flush with the
face. A blue parts tray (140 × 100 × 25 mm, static) stands at (0.40, −0.24) ± 20 / 30 mm, turned ± 10°. Tool station at
(−0.02, −0.60), beyond the bench's −y end.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the press fit is a breakable D6 joint (world →
bushing at its pressed-in pose; transZ limit [−0.001, 0], the other axes free): it resists only pulling out (the bore,
a ring of convex sectors 0.3 mm clear of the bushing, holds it sideways); PhysX breaks it when the pull exceeds the
hidden force.

## 2. Goal sentence
"Pull the bronze bushing out of its bore in the gearbox housing and stand it upright in the parts tray."

## 3. Design intent
A part with no outside to grip: the only way to hold the flush bushing is from inside its 12 mm hole, so the tool must
be thin enough to enter it closed and must grip outward when the jaws open (the jaw drive pushes either way), firmly
enough for an unknown pull-out force.

## 4. Why the stock gripper fails
The bushing's top is flush with the housing's face: closed fingers lowered either side meet the face and close on
nothing (`controls/stock_only.py`). Closed, the stock fingertips are 18 mm thick (2 × 9 mm) and 26 mm wide: they do not
enter the 12 mm hole. Prongs 7 mm thick (`controls/wrong_tool.py`, `expander_thick`) make a 14 mm bar when closed and
stop on the bushing's rim.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `expander` (PA12
finger pair: on each finger a 16 × 8 mm stem, a neck and a 6 × 4 mm prong 37 mm long, its tip chamfered; closed, the
prongs make an 8 × 6 mm bar; TCP 52 mm below the carriage, 7 mm above the tips). Opened inside the bushing they press
its inner wall with 70 N per jaw; PA12 on bronze (μ 0.4 static, 0.35 sliding) carries about 50 N of pull. One tool
change, one print. Wrong designs: anything that cannot enter a 12 mm hole closed, anything that grips only from outside.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `out_of_bore` | the bushing's underside at least 1 mm above the housing's top face at some time |
| `in_tray` | its axis within 15° of vertical, its centre inside the tray's walls, its underside within 3 mm of the tray's floor |
| `released` | no robot/tool contact with it (> 5 mN) in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no bushing–floor contact > 0.5 N |
| `physics_integrity` | the bushing dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Bushing out of the bore → bushing in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(27000 + seed)`): the housing's place (± 20 / 30 mm) and yaw (± 15°), the bore's place
along the housing (± 20 mm), the bushing's length U(16, 22) mm, the tray's place (± 20 / 30 mm) and yaw (± 10°).
Hidden: the pull-out force U(20, 35) N.

## 10. Assets and licences
The bench, the housing, the bushing and the tray are authored by the scene (this repository, CC-BY-4.0); the bay
backdrop is that of the electronics tasks (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI
(CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The press fit is a breakable joint (PhysX measures its constraint force each step); the bushing's inertia is raised.
The inside grip relies on the jaw drive pushing outward at its force limit.
