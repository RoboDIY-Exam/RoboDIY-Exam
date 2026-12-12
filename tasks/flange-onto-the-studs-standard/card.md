# Flange onto the studs

| Field | Value |
|---|---|
| Setting / robot | Industrial: a steel fitter's bench in a maintenance bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `flange_cup`); 1 tool change |
| Hidden property | how heavy the flange is (0.55–0.70 kg) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and fitter's bench of the gear task (bench top z = 0.80). A pump housing (static: a drum 200 mm
across, its face at z = 0.860) at (0.52, 0.10) ± 10 mm, with four studs (10 mm across, 30 mm proud, tips chamfered 2
mm) on a 140 mm circle, turned U(0, 90)°. A blind cover flange (a rigid body: a cast-aluminium disc 170 mm across and
16 mm thick, four 13 mm holes on the same circle, turned U(0, 90)°; 0.55–0.70 kg hidden, μ 0.40) lies flat on a rubber
mat at (0.40, −0.20) ± 18 mm. Real PhysX colliders: the bench, the mat, the housing, its studs (shank and chamfered
tip); the flange as a middle disc 112 mm across (one piece, where the cup seals) and 28 convex pieces round it (24
sectors of 15°, the four on the holes split round a radial slot 13 mm wide). No declared joints.

## 2. Goal sentence
"Put the cast-aluminium cover flange on the pump housing over its four studs, flat on the housing's face."

## 3. Design intent
Fitting a cover: it is too wide to grip and lies flat, so it is lifted by suction at its middle, with a cup sized
for a weight that is not reported (a lift by touch tells it); then its holes are turned round to the studs and it is
lowered over them, level, with a millimetre or two to spare.

## 4. Why the stock gripper fails
The flange is 170 mm across, the fingers open 80 mm, and it lies flat on its mat, 16 mm thick: opened across its edge
or its middle and lowered, the fingertips stop on its top and close on nothing (`controls/stock_only.py`). A suction
cup 10 mm across (`controls/wrong_tool.py`, `small_cup`) seals on it but holds only 4.7 N, less than the flange weighs.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `flange_cup`
(TPU95A flange tool: a stem 12 mm across down to a suction cup 50 mm across, its lip 100 mm below the hand; it holds
60 N; TCP = the lip's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `flange_on_the_studs` | at the end its underside within 1 mm of the face, tilt ≤ 1°, each hole's middle within 2 mm of a stud's axis |
| `never_dropped` | it never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the flange dynamic with gravity at the end; no joint on it; no suction joint left on |

## 8. Stages
Flange lifted (its underside 10 mm off the mat) → on the studs → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(104000 + seed)`): the housing's place (± 10 mm) and the studs' turn (0–90°), the mat's
place (± 10 mm), the flange's place on it (± 8 mm) and its turn (0–90°). Hidden: the flange's mass U(0.55, 0.70) kg.

## 10. Assets and licences
The housing, its studs, the mat and the flange are authored by the scene (this repository, CC-BY-4.0); the bench and
the bay are those of the gear task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the robot of
the platform.

## 11. Risks
The flange's holes are radial slots 13 mm wide in its colliders (round in its look), so the studs have 1.5 mm to spare
radially and 4 mm across. A real cover would be guided by a spigot and drawn down by nuts; here it simply rests on the
face.
