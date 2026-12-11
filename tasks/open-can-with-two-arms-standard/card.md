# Open the can with two arms

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a counter with sage cabinets; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `tab_hook`, right arm); 1 tool change |
| Hidden property | how hard the lid's score holds (0.25–0.38 N m about the rivet) |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (the backdrop of the cake-ring task; counter top z = 0.80). Two arms on riser plates at y = −0.32 (right) and
+0.32 (left), both facing +x, each with its own tool station beyond its end of the counter. A full drink can (66 mm
across, its lid 115 mm up inside a 3 × 3.5 mm rim, 0.36 kg, a free body) stands at (0.50, 0.0) ± 15 / 20 mm. Its ring
pull (30 g, μ 0.08) lies on the lid pointing +x ± 15°, riveted 4 mm behind the lid's centre: a plate (−10…10 mm from
the rivet), two side bars round a hole 9 mm wide (10…22 mm) rising to an end bar (22…26 mm, 2.5 mm thick) whose
underside is 3 mm above the lid; plate and side bars 1.5 mm thick. The rim's inner wall is 7.5 mm beyond the ring's end.
All of it is real PhysX colliders (the can's body and a 24-sector rim; the pull's plate, side bars and end bar).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the can and the pull are the two links of a
floating-base articulation (`/Mech/CanArt`, the can its root, standing loose on the counter); the pull turns on a
revolute joint at the rivet about its y axis (`/Mech/CanArt/PullHinge`, 0–110°, ring end up) with a Coulomb friction
torque (a saturated velocity-0 drive): the score's hidden hold, 0.25–0.38 N m, plus 0.02 N m, lowered to 0.02 N m by the
runtime hook once the pull has turned 35° (the "pop"; a dark opening appears on the lid). Friction drives on
maximal-coordinate joints between the two free bodies proved far too weak; the articulation's drive holds.

## 2. Goal sentence
"Open the drink can by its ring pull without spilling it, and leave it standing on the counter."

## 3. Design intent
A thin lever and a steadying hand: the ring's end is bent up only 3 mm, so whatever lifts it must be thinner than that;
and the score holds with 12–18 N at the ring's end, against a can that weighs 3.5 N, so the can must be held down while
the ring goes up; and the ring turns about its rivet, so the lift has to follow the arc (and lean over at the top).

## 4. Why the stock gripper fails
The fingertips (9 mm thick) do not go under the ring's end: opened across the ring and lowered, they stop on the lid
and the rim, and squeezing the ring's side bars (μ 0.08: at most about 11 N of hold) slips long before the score gives
way (`controls/stock_only.py`). A hook whose toe is 4 mm thick (`controls/wrong_tool.py`, `tab_hook_thick`) does not go under
the end bar. The reference hook on one arm alone (`controls/one_arm.py`) lifts the can with the ring: the can tips and
rises, and the pull never turns on it.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode for both arms (60 s each).
Reference: right arm T00 → `tab_hook` (PA12 flange tool: a stem 8 × 10 mm, a thin blade 1.6 × 6 mm for the last 25 mm,
and at its foot a flat toe 1.5 mm thick, 6 mm wide and 4 mm long pointing back along the tool's −x: toe and blade fit
the 7.5 mm gap between the ring's end and the rim; TCP = the toe's root on its top face; 110 mm long, which keeps the
right hand well above the left arm). The left arm keeps its stock fingers. One tool change, one print. A first version
went down through the ring's hole with its toe pointing outward: under ~15 N of lift the compliant arm drifts several
mm toward its base and the toe slid off the bar; from outside, the same drift presses the blade against the bar.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `opened` | the score gave way (the pull turned past 35°) |
| `ring_up` | at the end the pull stands at least 80° up |
| `not_spilled` | from the moment it opened, the can's tilt never exceeds 20° |
| `standing` | at the end the can is upright (≤ 3°) with its bottom within 2 mm of the counter |
| `released_and_still_1s` | for the last ≥ 1 s no contact of either arm or its tool with the can or the pull (> 5 mN), nothing attached, the can moves ≤ 2 mm |
| `physics_integrity` | the can and the pull dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Can open → ring up (80°) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(49000 + seed)`): the can's place (± 15 / 20 mm), the pull's direction (± 15° about +x).
Hidden: the score's friction torque U(0.25, 0.38) N m.

## 10. Assets and licences
The can, the pull and the kitchen are authored by the scene (this repository, CC-BY-4.0; the kitchen is that of the
cake-ring task); Poly Haven indoor HDRI (CC0). The Franka Panda arms are the robots of the platform
(robodiy_sim.bimanual for the second arm).

## 11. Risks
The score is declared (the hinge's friction drive, lowered at 35°); the opening is not modelled
beyond a dark disc on the lid, and the can's contents are not simulated: "not spilled" is the can's tilt after it
opened. A one-arm solution exists in principle: a lever tool that presses the lid down while it lifts the ring's end
(the press must exceed the lift by about 10 N for the can not to tip); the reference holds the can with the left arm
instead.
