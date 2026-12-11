# Seedling from the cell tray

| Field | Value |
|---|---|
| Setting / robot | Home: kitchen counter by the window, a small seedling nursery; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 J-shaped root pusher `root_pusher`); 2 tool changes |
| Hidden property | how hard the marked seedling's roots hold its plug (3–6 N pushed up from below) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the carafe task (counter top z = 0.80; the robot on a 12 mm riser). A cell tray (98 × 146 × 37 mm; 4 × 6
square cells 22 mm across and 35 mm deep at a 24 mm pitch, 2 mm walls, 2 mm floors with a 6 mm square drain hole each;
static) on a low wire rack (rails 10 × 10 mm along x under its side edges, four legs; underside 60 mm above the counter)
at (0.46, 0.06) ± 15 / 20 mm. Every cell holds a soil plug 21.4 × 21.4 × 30 mm with a seedling (visual); the 23 others
are static colliders. The marked plug (red stake; 20 g, raised for solver stability) is in column 1 (the second from
the front), rows 1–4. A terracotta pot (Ø80 × 70 mm, soil 20 mm below the rim; static) at (0.40, −0.20) ± 10 mm. Tool
station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the roots, a breakable D6 joint world → plug that
stops it rising (transZ −10..0 mm; rotations locked), break force = the hidden hold U(3, 6) N; the cell's friction, a
D6 joint world → plug that keeps it upright (rotX, rotY locked) with a linear drive along z (velocity target 0,
damping 1e4, force cap 0.8 N: it slides under more than 0.8 N and stays put under its 0.2 N weight). Once the plug is
out of the tray, the runtime hook lowers the friction joint's break force and torque (it breaks; listed in the audit
as declared joint changes): the plug is free.

## 2. Goal sentence
"Move the marked seedling, with its plug of soil, from the cell tray into the pot."

## 3. Design intent
A part that can only be reached from the far side: nothing of the plug can be gripped while it sits in its cell, and
the way in is a drain hole under a raised tray, so the tool has to go under the tray and push up (a J shape, with the
hand kept above the tray); a hidden hold felt as the push builds up; two tools in sequence (push it out, then the stock
fingers carry it).

## 4. Why the stock gripper fails
The plug fills its cell (0.3 mm all round) and its top is 5 mm below the rim: the fingertips (9 mm thick) cannot go
down beside it, and pressing on it only pushes it down. The tray's underside is out of the fingers' reach from above.
`controls/stock_only.py` (the open jaws over the marked cell, closed and lifted, along y and along x; then the closed
tips pressed on it): the plug stays in its cell. A pusher with a 7 mm pin (`controls/wrong_tool.py`, `fat_pusher`) stops
on the cell's floor round the 6 mm hole.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `root_pusher`
(rigid PA12 flange tool: a 10 × 10 mm shaft down to z 100, an arm 6 × 8 mm along +x to x 53, at x 50 a 4 × 4 mm pin
38 mm tall pointing back up; TCP (50, 0, 62) = the pin's tip) → T00. Two tool changes, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `plug_in_pot` | its middle ≤ 25 mm from the pot's axis, its bottom within 6 mm of the soil, tilt < 25°, in the last row |
| `released_and_still_1s` | so for the last ≥ 1 s, no robot/tool contact, still (< 1 cm/s, < 0.1 rad/s) |
| `nothing_dropped` | no plug–floor contact > 0.5 N |
| `physics_integrity` | the plug dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Plug loose (risen 2 mm) → plug out of the tray → plug in the pot → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(68000 + seed)`): the tray's place (± 15 / 20 mm), the marked row (1–4; always column 1),
the pot's place (± 10 mm); hidden: the roots' hold U(3, 6) N.

## 10. Assets and licences
The tray, the rack, the plugs, the seedlings and the pot are authored by the scene (this repository, CC-BY-4.0); the
kitchen, the counter and the station are those of the carafe task (NVIDIA HDRI and SimReady props from the image). The
Franka Panda is the robot of the platform.

## 11. Risks
The roots and the friction are joints, not soil; the plug's 0.3 mm clearance in its cell and the pin's 1 mm play in
the drain hole rely on PhysX contacts with 0.2 mm contact offsets; the seedlings are visual only.
