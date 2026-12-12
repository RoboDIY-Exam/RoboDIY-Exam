# Flask out of the bath

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy bench in a molecular-biology lab; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `flask_tongs`); 1 tool change |
| Hidden property | how hard the clamp holds the flask (6–10 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab and the epoxy bench of the balance task (bench top z = 0.80). A shaking water bath (static) at (0.53, 0.06)
± 10 mm: a steel tank 300 × 270 mm inside, 250 mm deep (floor z = 0.820, rim z = 1.070), hot water to z = 1.020
(visual). Three 250 mL Erlenmeyer flasks stand in spring clamps on its floor in a row along y, 85 mm apart; the two
outer ones are static, the middle one (an orange band on its neck) is a rigid body: a cone 80 → 32 mm across over 100
mm, a neck 32 mm across up to 141 mm, a lip 38 mm across; 0.35 kg, μ 0.30. A cork mat (static, 120 mm across, 8 mm
thick) at (0.40, −0.22) ± 12 mm. Real PhysX colliders: the bench, the tank's base and walls, the flasks (cone, neck,
lip), the mat; the water is visual.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the clamp's grip (`/Mech/ClampGrip`), a fixed joint
world → flask at its pose, PhysX breakForce = the hidden hold U(6, 10) N, breakTorque = the hold × 50 mm.

## 2. Goal sentence
"Take the middle flask out of the hot water bath's clamp and stand it on the cork mat."

## 3. Design intent
Long tongs into hot water: the flask's neck is 80 mm under the surface and the hand may not go in, so the tool must
reach down from above the rim and close on the neck between its neighbours; the clamp then has to be overcome by a
straight, slow pull, and the flask carried out level.

## 4. Why the stock gripper fails
The fingertips are 47 mm below the hand: closed on the flask's neck, they put the hand's lower face about 35 mm below
the hot water's surface (`controls/stock_only.py`). Tongs with prongs only 100 mm long (`controls/wrong_tool.py`,
`short_tongs`) bring the flask out but also take the hand under the water.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `flask_tongs`
(PA12 finger pair: two prongs 175 mm long, 16 × 8 mm, set back 5 mm, ending in gripping pads 30 mm tall; opened to 76
mm they pass either side of the lip, the jaws closing along x, clear of the neighbours; closed on the neck the pads
hold it along 30 mm and the prongs above stay clear of the lip; TCP = between the pads, 6 mm above their tips). One
tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `flask_on_the_mat` | at the end its base within 1 mm of the mat's top and within 25 mm of its middle, tilt ≤ 3° |
| `never_spilled` | its tilt never exceeds 20° |
| `robot_kept_out_of_the_water` | no contact of the robot's own links with the bath or the other flasks, and the hand's lower face never below the water over the tank (from the record's hand pose and scene_spec.json) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with the flask, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the flask dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Flask out of its clamp (it rose 3 mm) → out of the bath (its base above the rim) → on the mat → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(105000 + seed)`): the bath's place (± 10 mm), the mat's place (± 12 mm). Hidden: the
clamp's hold U(6, 10) N.

## 10. Assets and licences
The bath, the flasks and the mat are authored by the scene (this repository, CC-BY-4.0); the lab and the bench are
those of the balance task (Poly Haven HDRI, CC0; SimReady props). The Franka Panda is the robot of the platform.

## 11. Risks
The water is not simulated (no buoyancy, no drag): it is a surface the hand may not go below. The heat is a rule, not a
temperature. The clamp is a declared joint, not a modelled spring clip.
