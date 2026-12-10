# Pull the pulley off the shaft

| Field | Value |
|---|---|
| Setting / robot | Industrial: a maintenance bay, a pulley on a shaft on a fitter's bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `puller`); 1 tool change |
| Hidden property | how hard the pulley is pressed on (50–75 N on top of its weight) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor, a block wall, steel shelving, a rack of spare gearboxes; the
bay of the counterbore-nut task). The robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80). A
steel base block (100 × 100 × 20 mm, static) stands at (0.46, 0.04) ± 15 / 30 mm; from the middle of its top a shaft
Ø 20 × 45 mm stands up, with a collar Ø 32 × 7 mm round its foot (convex 32-gon colliders; the shaft oiled, μ 0.05).
A flat steel pulley (Ø 64 × 24 mm, bore Ø 20.4 mm, 0.45 kg; its collider a ring of 24 convex sectors; μ 0.15, an oily
rim) sits on the collar round the shaft: under its rim, outside the collar, a 7 mm gap down to the block. A blue parts
tray (inside 130 × 100 mm, walls 25 mm tall, static) stands at (0.40, −0.20) ± 15 mm. Tool station at (−0.02, −0.60),
beyond the bench's −y end (opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the press fit `/World/Cell/Mech/PressFit` is a
breakable D6 joint world → pulley: its rotations locked (it stays square on the shaft), transZ limited to [−10, 0] mm
(only a pull up loads it; the collar carries the weight), x and y free (the shaft holds it sideways). PhysX breaks it
when its force exceeds the hidden 50–75 N; then the pulley slides up the shaft freely.

## 2. Goal sentence
"Pull the flat pulley off its shaft and put it in the parts tray."

## 3. Design intent
Friction is not enough: the tools' friction combines to the lower of the two materials, so on an oily rim (μ 0.15)
no pad, however grippy, holds the pull. The tool has to take the pulley from below, like a gear puller: something thin
enough for the 7 mm gap that reaches in under the rim, closed by the jaws and pulled by the arm.

## 4. Why the stock gripper fails
Squeezed at the jaws' 70 N limit, the stock pads hold about 2 × 0.15 × 70 = 21 N on the oily rim, against 54–79 N
needed: they slide up it (`controls/stock_only.py`: closes on the rim and pulls up 40 mm in 1 mm steps; the pulley stays
down). Their 9 mm tips do not fit the 7 mm gap, and the hand keeps them from going in under the rim sideways. A puller
with 8 mm lips (`controls/wrong_tool.py`, `puller_thick`) cannot get its lips under the rim: down on the block, their
tops are still above the rim's underside, and they stop against its side.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `puller` (PA12
finger pair: the mount pad, a neck 30 mm wide, a straight body 30 × 6 mm (y 6–12) down to z 64, and at its tip a lip
6 mm deep (y 0–6) and 4 mm thick (z 60–64) that points at the other finger; TCP (0, 0, 62) = the lips' centre; grip
derated to about 68 N per jaw by its length). Closed on the 64 mm rim the bodies touch it at an opening of 52 mm and the
lips reach 6 mm in under it. One tool change, one print. Wrong designs: lips thicker than about 6 mm (they do not fit
the gap), no lips (friction only), fingers so short that the hand meets the shaft's top before the lips reach the gap
(the shaft stands 38 mm above the pulley's underside).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `freed` | the press fit let go (the pulley rose ≥ 1 mm from the collar) at some time |
| `off_the_shaft` | its bore's lowest point above the shaft's top (or its axis ≥ 45 mm from the shaft's) at some time |
| `in_tray` | at the end, its centre within 33 / 18 mm of the tray's middle, its lowest point ≤ 6 mm above the tray's floor, tilt ≤ 15° |
| `released` | no robot/tool contact with the pulley (> 5 mN) in the last row, nothing attached |
| `still` | its speed < 1 cm/s and angular speed < 0.1 rad/s in the last row |
| `hold_1s_final` | in the tray, released and still for the last ≥ 1 s |
| `physics_integrity` | the pulley dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Press fit freed → off the shaft → in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(44000 + seed)`): the block's place (± 15 / 30 mm), the tray's place (± 15 mm). Hidden:
the press-fit force U(50, 75) N.

## 10. Assets and licences
The bay, the bench, the block, the shaft, the collar, the pulley and the tray are authored by the scene (this
repository, CC-BY-4.0); the shelving, totes and drums are NVIDIA SimReady assets; the station is the platform's; Poly
Haven HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The press fit is a declared breakable joint (a one-sided limit along the shaft, the rotations locked), not a modelled
interference fit; the pulley's bore and the shaft are convex polygons with 0.2 mm of clearance.
