# Lift the ring off the mousse cake

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a mousse cake in its stainless ring on the counter; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU ring jaws `ringjaw`); 1 tool change |
| Hidden property | how hard the ring sticks to the cake (break-away force 6–14 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (visual: tiled floor, a splashback, sage wall cabinets, a window, a fridge, a kettle, a fruit bowl). The
robot stands on a 12 mm riser plate on the counter (top z = 0.80). A gold cake board (Ø 280 × 4 mm, static) lies on the
counter at (0.48, 0.05) ± 15 / 30 mm; on it a mousse cake (Ø 150 × 64.5 mm, static: sponge, cream, berry mousse, a
glaze, berries on top) in a stainless cake ring (Ø 156 mm inside, 159 mm outside, 60 mm tall, 0.25 kg, μ 0.4) that
hangs 0.5 mm above the board, its rim level with the cake's top, 3 mm clear of the cake all round. Tool station at
(−0.02, −0.60), beyond the counter's −y end (opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the sticking is a breakable D6 joint world → ring
(`/World/Cell/Mech/RingStick`) that locks the ring's height and keeps it level (transZ, rotX, rotY 0…0; the other axes
free), so nothing else holds the ring while it sticks; PhysX breaks it when its constraint force exceeds the hidden
break-away force (the event `ring_freed` in the trace).

## 2. Goal sentence
"Lift the cake ring off the mousse cake without touching the cake, and set it down on the counter beside it."

## 3. Design intent
A part too wide for the gripper, with no room inside it: the tool must open round 159 mm and hold a thin wall from
outside, firmly enough to pull it past a hidden sticking force and level enough that the wall, 3 mm from the cake,
never scrapes it.

## 4. Why the stock gripper fails
The stock fingers open to 80 mm, about half the ring. A pinch of the wall needs one fingertip inside the ring, where the
cake fills it to the rim with 3 mm to spare, less than the 9 mm fingertip; under the ring there is 0.5 mm. The fingers
can touch the ring but not hold it. `controls/stock_only.py` straddles the wall with the open fingers, lowers them until
a fingertip touches (the rim or the cake), closes and lifts: nothing comes up, and it touches the cake. Jaws made for a
smaller ring (`controls/wrong_tool.py`, `ringjaw_narrow`: faces 30 mm outward, open 60–140 mm) cannot straddle it: they
land on its rim.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `ringjaw` (TPU95A
finger pair; each finger: the mount pad, a bridge 51 mm outward at z 3–17 mm, and a jaw 20 × 6 × 59 mm whose gripping
face is 45 mm outward of the carriage plane, so the faces open 90–170 mm apart; TCP (0, 0, 60) mm = the jaw centre, 16
mm above the tips; 70 N per jaw, TPU on steel μ 0.4: about 56 N of hold). One tool change, one print. Wrong designs:
faces that open less than ~165 mm, jaws that reach inside the ring, a single hook on the rim (the ring tilts and scrapes
the cake), a grip too weak for 14 N plus the ring's weight.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `ring_off` | the ring upright (tilt < 10°), its bottom within 10 mm of the counter top, its centre ≥ 200 mm from the cake's, at the end |
| `cake_untouched` | no contact of the ring, the robot or its tool with the cake above 0.05 N, ever |
| `released` | no robot/tool contact with the ring (> 5 mN), no vacuum hold, in the last row |
| `still` | the ring: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above (and off) for the last ≥ 1 s |
| `nothing_dropped` | no ring–floor contact |
| `physics_integrity` | the ring dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Ring freed (2 mm up) → ring clear of the cake (its bottom above the cake's top) → ring set down (on the counter, 200 mm
from the cake) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(37000 + seed)`): the board's and cake's place (± 15 / 30 mm), the ring's turn
(cosmetic). Hidden: the break-away force U(6, 14) N.

## 10. Assets and licences
The room, the counter, the board, the cake and the ring are authored by the scene (this repository, CC-BY-4.0); the
station is the platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The sticking is a breakable joint (the cream is not modelled); the cake is static and rigid (a touch is judged by
contact force, not by any dent); the ring is 40 convex sectors, the cake a 48-sided prism.
