# CPU into the socket

| Field | Value |
|---|---|
| Setting / robot | Electronics: ESD service bench in a warehouse bay; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A suction cup `cpu_cup`); 1 tool change |
| Hidden property | how hard the tray's foam grips the CPU (2–5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The electronics cell of the fuse-holder task (ESD worktop z = 0.78, the robot on a riser plate at the origin, its tool
station at (−0.02, −0.60)). A motherboard (305 × 244 mm) on a 10 mm foam pad, its middle at (0.50, 0.06) ± 15 mm (static;
DIMM slots, VRM heatsinks, chipset and PCIe slots visual). Its LGA socket 45 mm behind and 20 mm left of the board's
middle (static colliders): a recess 45.6 × 38.1 mm over a pin bed 2 mm above the board, walls 6 mm thick and 2 mm
above the bed, two keys (3.0 × 1.5 mm, as tall as the walls) on the long walls 8.1–11.1 mm from the recess's −x end,
a gold mark on that corner. The load plate (a rigid body, 40 g, μ 0.4, angular damping 2/s): a steel frame 50 × 46 ×
1.2 mm round a 32 × 31 mm window, hinged 2.5 mm beyond the recess's +x end at the height of the closed plate's middle
plane (on the walls), set open at 110°. A CPU tray (static, 130 × 72 × 7.2 mm) at (0.47, −0.20) ± 10 mm with two pockets
45.8 × 38.3 × 4.2 mm. In its −x pocket a CPU (a rigid body, 35 g, μ 0.4): a substrate 45 × 37.5 × 1.2 mm with notches
3.6 × 1.8 mm in its long sides 7.5 mm from its triangle end (five box colliders), a heat spreader 30 × 29 × 3 mm; its
top flush with the tray's; its triangle toward −x or +x (by seed).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- the tray's grip: a D6 joint world → CPU (rotations locked, x and y left to the pocket, z limited to 0..10 mm down, so
  only a pull up loads it) breaking at the hidden grip, U(2, 5) N, plus the CPU's weight;
- the load plate's hinge: a revolute joint world → plate about y, −1 to 110° (0 = closed on the walls).
Nothing changes them at run time.

## 2. Goal sentence
"Set the CPU into the motherboard's socket, its gold triangle on the socket's marked corner, and close the socket's
load plate."

## 3. Design intent
The PC builder's most delicate step. A CPU in its tray has no edge to hold: it lies flush in a pocket, so it is lifted
by its heat spreader with a suction pen; it must be turned the right way round (the keys only let it in one way), set
down over the pins without being dropped on them, and held by the closed load plate. The foam's grip is felt, not
reported; the suction cup must fit the 29 mm heat spreader.

## 4. Why the stock gripper fails
The CPU lies flush with the tray's top with 0.4 mm round it: the fingertips (9 mm thick) cannot get beside it, and
there is no edge to pinch or hook. `controls/stock_only.py` (fingers open 50 mm over it, down guarded at 3 N, closed;
then the plate pushed shut): they stop on the tray's top and the CPU stays in its pocket. A cup with a 34 mm lip
(`controls/wrong_tool.py`, `wide_cup`) hangs off the heat spreader's edges and does not seal.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cpu_cup` (TPU95A
flange tool: a suction cup with a 24 mm lip on a 12 mm stem 84 mm long, so that the hand stays above the open load
plate; TCP (0, 0, 90) = the lip's centre). One tool change, one print. The same cup pushes the load plate shut.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cpu_seated` | its middle within 0.5 mm of the socket's (x and y), underside within 0.3 mm of the pins, yaw < 2°, tilt < 1°, in the last row |
| `plate_closed` | the load plate open less than 3°, in the last row |
| `pins_safe` | over the socket (middle within 5 mm, underside < 1 mm above the pins) it never comes down faster than 0.15 m/s |
| `released_and_still_1s` | both for the last ≥ 1 s, no robot/tool contact with the CPU or the plate, the CPU still |
| `nothing_dropped` | no CPU–bench, CPU–board or CPU–floor contact > 0.5 N |
| `physics_integrity` | the CPU and the plate dynamic with gravity at the end; every joint on them declared; no suction joint left on |

## 8. Stages
CPU lifted (10 mm) → CPU seated → plate closed → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(85000 + seed)`): the board's place (± 15 mm in x and y; the socket with it), the tray's
place (± 10 mm), which way round the CPU lies in its pocket (triangle toward −x or +x, half and half); hidden: the
foam's grip, U(2, 5) N.

## 10. Assets and licences
The board, the socket, the load plate, the tray and the CPU are authored by the scene (this repository, CC-BY-4.0); the
bay and the bench are those of the electronics cell (SimReady shelving, totes and drums from the image; Poly Haven
warehouse HDRI, CC0). The Franka Panda arm is the robot of the platform.

## 11. Risks
The socket's recess leaves 0.3 mm round the CPU: it goes in only centred to about 0.2 mm and turned within about
0.5°. The plate falls shut by gravity from about 75°, damped; it lands on the walls, not on the CPU.
