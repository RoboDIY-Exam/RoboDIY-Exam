# Take the lid off the petri dish

| Field | Value |
|---|---|
| Setting / robot | Lab: a bench in a microbiology lab; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A suction-cup flange tool `lidcup`); 1 tool change |
| Hidden property | how hard the lid sticks to the dish: pulled (8–14 N beyond its weight) and turned (35–55 mN m) |
| Author | Yunbei Zhang |

## 1. Scenario
A microbiology lab (the lab of the tube and cuvette tasks; bench top z = 0.80; the robot on a riser plate). A glass
petri dish with agar (90 mm across, 14 mm tall, 0.15 kg: a base disc and a ring of 24 wall sectors) stands loose on a
silicone mat (160 × 160 × 3 mm, static, mu 1.2) at (0.46, 0.02) ± 15 / 30 mm, its lid on (95 mm across, 25 g: a top
disc 1.5 mm thick and a ring of 24 skirt sectors reaching 8.5 mm below it, 1.5 mm outside the dish's wall). A stack of
spare dishes and a marker lie on the bench (visual). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the stuck lid hangs 1.5 mm above the dish's rim in two
D6 joints dish → lid. The seal (`LidSeal`) locks every axis but the turn about the dish's axis and breaks when its force
exceeds the lid's weight plus the hidden pull (8–14 N; the dish weighs 1.5 N, so a straight pull lifts the dish); the
twist (`LidTwist`) locks only the turn and breaks when its torque exceeds the hidden twist (35–55 mN m; the dish's grip
on the mat resists about 80 mN m, so a turn breaks it with the dish standing still). Once the lid has turned 2° on the
dish (or left its seat by 0.5 mm), the runtime hook switches the seal off (one joint state change; the event
`lid_freed`). A single joint with a small break torque (6–14 mN m) was tried first: the suction cup's attach jerk broke
it before any turn.

## 2. Goal sentence
"Take the lid off the petri dish and put it down on the bench beside it; the dish stays on the bench."

## 3. Design intent
A lid that cannot be gripped (wider than the jaws, flat and smooth on top) and that comes off only the right way: pulled
straight up it takes the dish along, turned first it lets go. The tool is a suction cup; the hidden stickiness makes the
order of motions matter, and a careful pull shows it (the dish begins to rise) before it is too late.

## 4. Why the stock gripper fails
The lid is 95 mm across: the jaws open 80 mm. Its top is flat and smooth, and the 1.5 mm between its skirt and the
dish's wall is too narrow for a fingertip (`controls/stock_only.py`). A 100 mm cup (`controls/wrong_tool.py`,
`lidcup_huge`) hangs over the lid's edge and does not seal. The reference cup pulled straight up
(`controls/straight_pull.py`) lifts the dish with the lid.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `lidcup` (TPU95A
flange tool: a 12 mm stem and a suction cup whose lip is 20 mm across: about 18.8 N against pulling and 0.19 N m against
turning; TCP = the lip's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `dish_stays_down` | the dish's lowest point never more than 2 mm above the mat |
| `lid_beside_the_dish` | at the end the lid's centre ≥ 60 mm from the dish's, its lowest point ≤ 3 mm above the bench; the dish moved ≤ 15 mm, tilted < 5° |
| `released` | no robot/tool contact with the lid or the dish (> 5 mN) in the last row, nothing attached |
| `still` | both slower than 1 cm/s and 0.1 rad/s in the last row |
| `hold_1s_final` | all of the above for the last ≥ 1 s |
| `nothing_dropped` | neither touches the floor (> 50 mN) |
| `physics_integrity` | both dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Lid freed → lid off the dish → lid on the bench → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(43000 + seed)`): the dish's place (± 15 / 30 mm). Hidden: the pull U(8, 14) N beyond
the lid's weight and the twist U(35, 55) mN m.

## 10. Assets and licences
The dish, the lid and the spare dishes are authored by the scene (this repository, CC-BY-4.0); the lab is that of the
tube task (SimReady stool and bin from the image); NVIDIA sky HDRI. The Franka Panda is the robot of the platform.

## 11. Risks
The stuck lid is declared (two breakable joints and one state change, pull and twist hidden); the vacuum is the platform's modelled seal
(declared attach after a measured seal check).
