# Screw from behind the card

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD service bench in a warehouse bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `screw_tweezers`); 1 tool change |
| Hidden property | how hard the thermal paste holds the screw (0.2–0.6 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and warehouse bay of the CPU task (worktop z = 0.78). An open PC lies on its side (static): its board's
top at z = 0.800, the graphics card's cooler (40 × 240 × 110 mm) and the drive cage (60 × 200 × 110 mm) standing on
it with an 18 mm gap between them, its middle at (0.52, 0.06) ± 12/15 mm, their tops at z = 0.910. At the bottom of
the gap, on the board, an M5 screw (a rigid body: head 8.5 × 3.5 mm, shank 5 × 12 mm, 3 g, μ 0.35) on its side, its
shank along y ± 10°, ± 1 mm off the gap's middle line, ± 40 mm along it. A parts tray (static, 80 × 60 × 18 mm) at
(0.44, −0.22) ± 10/12 mm. Real PhysX colliders: the bench; the PC's tray, the cooler, the cage and two end walls; the
screw's head and shank; the parts tray's floor and walls. Thermal paste holds the screw (declared joint).

## 2. Goal sentence
"A screw fell into the gap between the graphics card and the drive cage. Get it out into the parts tray."

## 3. Design intent
Retrieving a small dropped part from a narrow, deep gap inside a machine: the hand does not go in, two fingertips do
not fit round the screw in the gap and they reach far short, so long thin tweezers have to go down the gap, turned to
the screw's axis, pinch its shank, pull it free of the paste and drop it in the tray.

## 4. Why the stock gripper fails
The gap is 18 mm wide: two fingertips (9 mm each) round the 5 mm shank do not fit, and they reach 47 mm below the hand:
lowered over the gap they stop on the cooler and the cage and close on nothing (`controls/stock_only.py`). Tweezers 70
mm shorter (`controls/wrong_tool.py`, `short_tweezers`) put the hand on the tops of the cooler and the cage before
their blades reach the screw.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `screw_tweezers`
(PA12 finger pair: two blades 5 × 2 mm reaching 150 mm below the finger joints; opened to 9 mm they go down the gap
either side of the shank; TCP = between the blades, 3 mm above their tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `screw_in_the_tray` | at the end its middle inside the tray's walls, on its floor |
| `never_dropped` | it never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the screw dynamic with gravity at the end; only the declared paste's joint on it |

## 8. Stages
Screw out of the gap (its lowest point above the tops of the cooler and the cage) → in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(112000 + seed)`): the PC's place (± 12 mm, ± 15 mm), the screw's place in the gap (± 1
mm across, ± 40 mm along) and its turn (± 10°), the tray's place (± 10 mm, ± 12 mm). Hidden: the paste's hold U(0.2,
0.6) N.

## 10. Assets and licences
The PC, the screw and the tray are authored by the scene (this repository, CC-BY-4.0); the bench and the bay are those
of the CPU task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The screw has no thread in its collider (a smooth shank). Its start pose lies with the head on the board and the shank
level (the paste holds it so); freed, it may settle on its head's rim and shank tip.
