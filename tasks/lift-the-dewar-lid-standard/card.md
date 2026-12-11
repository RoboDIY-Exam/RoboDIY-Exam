# Lift the dewar lid

| Field | Value |
|---|---|
| Setting / robot | Lab: a molecular-biology bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 T-key `t_key`, a flange tool); 1 tool change |
| Hidden property | how heavy the lid is (0.6–1.0 kg) and how hard its seal holds it down (6–14 N more) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab of the snap-cap task (bench top z = 0.80; the robot on a 12 mm riser). A liquid-nitrogen dewar (static; Ø200 ×
220 mm body and a collar Ø150 × 30 mm, its top 250 mm above the bench) at (0.50, 0.08) ± 15 / 20 mm: a recess Ø122 ×
15 mm in the collar's top over a bore Ø102 (colliders: two rings of 24 convex segments and the body). The lid (a rigid
body, mass U(0.6, 1.0) kg hidden, friction 0.4): a cap Ø120 × 15 mm flush with the collar's top on a plug Ø100 × 40
mm; in the cap's top a T-slot 12 × 30 mm through a 4 mm plate over a chamber Ø34 × 9 mm (colliders: four plate pieces,
a ring of 20 segments round the chamber, the cap's floor, the plug), turned ±25° about its axis. A rubber mat 200 ×
200 × 5 mm at (0.42, −0.22) ± 10 mm. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the seal, a D6 joint world → lid that keeps it square
(rotations locked; x and y free: the collar guides it) with a capped linear drive along z (velocity target 0, damping
1e4, force cap = the hidden seal U(6, 14) N): the lid rises only while pulled with more than its weight plus the seal.
20 mm up, the runtime hook lowers the joint's break force and torque (listed in the audit as declared joint changes):
the lid is free.

## 2. Goal sentence
"Lift the lid off the liquid-nitrogen dewar and set it down upright on the rubber mat."

## 3. Design intent
A flush, heavy part whose only handle is an undercut: a key that goes in one way and locks a quarter turn later (the
yaw is the second degree of freedom of the tool), a hidden weight and seal felt as the pull builds up, and the key
must be turned back to let go.

## 4. Why the stock gripper fails
The cap is flush with the collar (no edge) and 120 mm across (the jaws open 80 mm); the two fingertips together (18
mm) do not go down the 12 mm slot, and one fingertip in it has nothing to hook under (a 4 mm plate edge, friction
only). `controls/stock_only.py` (jaws closed over the slot, down; then one fingertip in the slot, the jaws opened
against its side and lifted): the lid stays in its collar. A T-key with a 9 mm head (`controls/wrong_tool.py`,
`short_key`) turned under the plate catches nothing and comes back up alone.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `t_key` (rigid
PA12 flange tool: a 7 × 7 mm shaft down to z 100 and a head 24 × 7 × 5 mm; TCP (0, 0, 100) = the middle of the head's
top face). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `lid_on_mat` | its middle ≤ 60 mm from the mat's middle, its plug's underside within 3 mm of the mat, tilt < 10° |
| `released_and_still_1s` | so for the last ≥ 1 s, no robot/tool contact, still (< 1 cm/s, < 0.1 rad/s) |
| `nothing_dropped` | no lid–bench or lid–floor contact > 0.5 N (the mat and the dewar are fine) |
| `physics_integrity` | the lid dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Seal broken (the lid 2 mm up) → lid off the neck (60 mm up) → lid on the mat → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(71000 + seed)`): the dewar's place (± 15 / 20 mm), the slot's turn (± 25°), the mat's
place (± 10 mm); hidden: the lid's mass U(0.6, 1.0) kg and its seal U(6, 14) N.

## 10. Assets and licences
The dewar, the lid and the mat are authored by the scene (this repository, CC-BY-4.0); the lab, the bench and the
station are those of the snap-cap task (NVIDIA HDRI and SimReady props from the image). The Franka Panda is the robot
of the platform.

## 11. Risks
The seal is a capped slide drive, not frost or a gasket; the lid's pieces and the collar's rings are polygonal (20-32
sides); the head's 2.5 mm of play in the slot relies on the TCP correction (the arm drifts about 1 mm).
