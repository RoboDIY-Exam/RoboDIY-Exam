# Key under the herb pot

| Field | Value |
|---|---|
| Setting / robot | Home: kitchen counter by the window; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 wide jaws `pot_jaws`); 3 tool changes |
| Hidden property | which of the three herb pots the key is under |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the seedling task (counter top z = 0.80, the robot on a riser plate at the origin, its tool station at
(−0.02, −0.60)). A static window box (a gravel tray: inside 150 × 530 mm, walls 8 mm thick and 25 mm above its 8 mm
floor) at (0.47, 0.00) ± 12 mm, its length along y; gravel visual. In it three terracotta herb pots (free rigid bodies,
1.2–1.6 kg, μ 0.6) in a row along y, 190 mm apart (± 3 mm): a foot ring (radius 44–50 mm, 13 mm tall, 16 convex
segments), a tapered body (radius 50 → 60 mm, 93 mm tall) and a rim band (radius 66 mm, 20 mm tall) as convex hulls;
soil and basil visual. Under one pot (hidden which), inside its foot ring, the key on its tag (a free rigid body, 18 g, μ 0.5:
a wooden tag 40 × 24 × 10 mm and a blade 31 × 8 × 2.5 mm), turned at random. A static key bowl (100 mm across inside, rim
20 mm) at (0.30, 0.37) ± 10 mm. No declared mechanisms. In the privileged twin the key's pose is reported only once the
pot over it has been lifted 30 mm or moved 70 mm (or the key has moved).

## 2. Goal sentence
"The spare key is under one of the three herb pots in the window box: put it in the key bowl and leave the pots as
they were."

## 3. Design intent
Looking for a hidden thing is ordinary housework: the robot has to search, lifting each pot until the key shows, and
tidy up after itself. The pots' rims are wider than the stock fingers open, and the pots stand close between their
neighbours and the box's walls, so they cannot be slid or tipped far enough to show the key: the robot needs wide
jaws to lift them, then its own fingers for the small flat key, then the jaws again to put the pot back.

## 4. Why the stock gripper fails
The rims are 132 mm across: the stock fingers open to 80 mm. Pushed along the box a pot stops against its neighbour
after 58 mm, across it against the box's wall after 9 mm, its foot ring dragging the key along; tipped it leans on
them; either way the key stays inside its foot ring. `controls/stock_only.py` (fingers open 80 mm over the middle pot: they stop on its rim; then the closed
tips push it 30 mm along and 30 mm across the box): the key stays under its pot. Jaws that open only to 128 mm
(`controls/wrong_tool.py`, `narrow_jaws`) stop on the first pot's rim.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `pot_jaws` (PA12
finger pair: L-shaped fingers whose 4 mm blades, 40 mm wide, stand 34 mm outside the stock gripping planes, so the
faces open to 148 mm; TCP (0, 0, 50) = between the faces, 10 mm above the tips) → T00 (the key) → `pot_jaws` again.
Three tool changes, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `key_in_bowl` | the key's middle within 35 mm of the bowl's middle, its underside less than 10 mm above the bowl's floor, in the last row |
| `pots_back` | each pot's middle within 15 mm of its place, its foot within 3 mm of the box's floor, tilt < 5°, in the last row |
| `nothing_tipped_over` | no pot ever tilted more than 30° |
| `released_and_still_1s` | all this for the last ≥ 1 s, no robot/tool contact with a pot or the key, all still |
| `nothing_dropped` | no pot–floor or key–floor contact > 0.5 N |
| `physics_integrity` | the pots and the key dynamic with gravity at the end |

## 8. Stages
A pot lifted (20 mm) → the key in sight → the key in the bowl → the pots back → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(87000 + seed)`): the window box's place (± 12 mm), each pot's place in it (± 3 mm) and
mass (1.2–1.6 kg), the key's place under its pot (± 3 mm) and turn (any), the bowl's place (± 10 mm); hidden: which pot
the key is under.

## 10. Assets and licences
The window box, the pots, the herbs, the key and the bowl are authored by the scene (this repository, CC-BY-4.0); the
kitchen and the station are those of the seedling task (Poly Haven HDRI, CC0). The Franka Panda arm is the robot of the
platform.

## 11. Risks
With the found pot parked, the stock hand goes down into the window box between its neighbours with about 6 mm to
spare at the worst turn of the key. The parked pot stands on the counter 180 mm toward the robot, clear of the box.
