# Open the child-locked cabinet

| Field | Value |
|---|---|
| Setting / robot | Home: a home office, a cabinet on the desk; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `latchkey`); 2 tool changes |
| Hidden property | how far the latch tab must be pressed (3–6 mm of its 8 mm) and its spring's stiffness (1.0–1.5 N/mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The home office of the drawer task (visual: wooden floor, a window, a bookcase, a chair; the robot on a riser plate on
a wooden desk, top z = 0.78). A white cabinet (300 × 340 × 300 mm, 16 mm panels, static; a shelf, bottles and a box
inside, visual) stands at (0.78, 0.00) ± 15 / 30 mm, turned ± 6°, its front toward the robot. Its overlay door
(336 × 296 × 18 mm, 1.5 kg; a brass mushroom knob, Ø 30 mm head 48 mm out, 40 mm from the free edge, 70 mm below the
top) is hinged on the +y side about the vertical axis at its inner face's hinge edge. It starts 1.2° open, held by the
child-safety latch: 7.5 mm at the free edge. The latch's orange release tab (8 × 20 × 6 mm, 50 g) is on the door's
inner face, 22 mm from the free edge, its top 26 mm below the cabinet's top (10 mm below the top panel), reachable only
down the crack between the door and the top panel's front edge (6.9 mm wide at the tab). Tool station at
(−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the hinge `/Mech/Hinge`, a revolute joint world →
door (0–100° open) with a Coulomb friction drive (0.15 N m); the door's collisions with the cabinet are filtered. The
tab's slide `/Mech/TabSlide`, a prismatic joint door → tab (0–8 mm down) with a spring drive (2 N preload, stiffness
hidden); the tab's collisions with the cabinet and the door are filtered. The latch's catch `/Mech/LatchCatch`, a D6
joint world → door that limits the opening to 1.2° (its twist about the hinge axis), enabled at the start. The runtime
hook switches the catch off when the tab is down the hidden release depth (3–6 mm) and on again if the tab comes back
up (1 mm above that depth) while the door is within 0.3° of the catch (the hook's barb back at the strike).

## 2. Goal sentence
"Open the cabinet door past its child-safety latch, at least 60 degrees."

## 3. Design intent
Reach and coordination in one tool: something thin enough for a 7 mm crack and long enough to reach a tab 26 mm down,
that presses it a little at a time (the depth is hidden, the stop is hard, the force is limited) and, while still
pressing, moves the door on past the hook, here by pushing the door's inner face from inside the crack. Pressing and
pulling one after the other does not work: the hook catches again.

## 4. Why the stock gripper fails
The fingertips are 9 mm thick: none goes down the 7 mm crack; they stop on the door's top edge and the top panel, 26 mm
above the tab, and pulling the door by its knob only meets the catch (`controls/stock_only.py`). A latch key with a
9 mm blade (`controls/wrong_tool.py`, `latchkey_thick`) stops the same way. The reference tool used to press and then
pull one after the other (`controls/press_only.py`) lets the hook catch again.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `latchkey` (PA12
flange tool: the mount pad, a stem 12 × 20 mm down to z 32, a flat blade 3 mm thick (along the tool's x) and 16 mm
wide down to z 80; TCP (0, 0, 80) = the blade tip's middle) → T00. Two tool changes, one print. Wrong designs: a blade
thicker than about 6 mm, shorter than about 35 mm below whatever wider part sits above it, or too wide to sit on the
20 mm tab inside the crack.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `past_the_latch` | the door 2.2° open with the latch let go, at some time |
| `door_open` | at the end, the door ≥ 60° open |
| `tab_not_forced` | the robot/tool contact force on the tab never above 15 N (median over any 0.1 s window, 30 Hz log) |
| `released` | no robot/tool contact with the door or the tab (> 5 mN) in the last row, nothing attached |
| `hold_1s_final` | ≥ 60° open, still (angular speed < 0.1 rad/s) and untouched for the last ≥ 1 s |
| `physics_integrity` | the door and the tab dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Latch released → past the latch → door open (60°) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(45000 + seed)`): the cabinet's place (± 15 / 30 mm) and yaw (± 6°). Hidden: the tab's
release depth U(3, 6) mm and its spring's stiffness U(1.0, 1.5) N/mm.

## 10. Assets and licences
The room, the desk, the cabinet, the door, the knob and the latch are authored by the scene (this repository,
CC-BY-4.0); the station is the platform's; Poly Haven HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The latch is declared (a spring slide for the tab and a catch joint switched by the runtime hook from the tab's
measured depth; one joint state change each way), not a modelled hook and strike; the door is a free body on a
revolute joint with friction.
