# Swap the coin cell

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench, a coin-cell holder on a circuit board; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `cell_pick`); 1 tool change |
| Hidden property | how hard the holder's spring clip presses a cell (8–14 N) |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the memory-module task; worktop z = 0.78). A circuit
board (100 × 80 × 1.6 mm, static) on four 8 mm standoffs at (0.48, 0.03) ± 15 / 20 mm. On it a CR2032 holder (static):
the pocket is the board's top (a gold contact pad), Ø 20.6 mm; a wall round its back half (12 convex sectors, r 10.3 to
12 mm, 5 mm tall), its top bent inward in a lip (r 8.8 to 10.3 mm, from 3.7 to 5 mm up: 0.5 mm above a seated cell) over
the cell's back edge, with a notch ± 12° (4.4 mm) through wall and lip at its back; open at the front (+x). A spring
clip: its pad (5.5 × 8.5 mm, 2 mm thick, its front lower edge chamfered 3 mm along x and 1.5 mm up; off to the +y side,
y 3 to 8.5 mm from the centre) presses a cell down. The old cell (Ø 20 × 3.2 mm, 10 g, μ 0.1, a 24-gon prism) sits in
the pocket; the new one lies on the board 30 / −25 mm (± 3 mm) from the holder's centre. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the clip's pad (`/Mech/ClipPad`, a free body) is on a
prismatic joint world → pad along z (`/Mech/ClipSpring`; from 0.4 mm below a cell's top, where it rests with no cell,
to 3.1 mm above it) with a spring drive whose force at a cell's height is the hidden 8–14 N.

## 2. Goal sentence
"Push the old coin cell out of its holder and slide the new one in under the spring clip."

## 3. Design intent
Positive pushing where friction fails: the cells are thin and smooth, so they can only be pushed by their edges; the old
one's only free edge is behind the notch in the holder's wall, so the tool must be thin enough to go down the notch,
and the same tool then steers both cells across the board by their edges.

## 4. Why the stock gripper fails
The fingertips (9 mm thick) do not fit the 4.4 mm notch, and the wall's lip covers the cell's back edge, so nothing but
a blade down the notch can reach it (a first version had no lip and a wall only 0.2 mm above the cell: a wide blade
pressed hard on the wall and slid inward wedged its corner on the cell's top back edge and pushed the cell out). Pressed
on its exposed front half and dragged, it slips (`controls/stock_only.py`): with every friction coefficient 0.1 (the
tools' friction combines to the lower), the drag μP never beats the clip's and the floor's μ(2F + P). A pick with a 6 mm
blade (`controls/wrong_tool.py`, `cell_pick_wide`) stops on the wall; pushed on regardless (the arm pressing it down
with ~75 N as it rides the wall), it dropped off the lip's inner edge into the cell's top (PhysX let it sink 2 mm) and
pushed the cell out once in the gate: hence `cells_not_crushed` (no tool force on a cell above 30 N; such a press would
bend the holder's contact springs), which it breaks.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cell_pick` (PA12
flange tool: a stem 8 × 8 mm down to z 82, a neck, and a thin flat blade 1.6 mm thick (along x) × 3 mm wide (along y),
14 mm long, at its foot; TCP (0, 0, 100) = the middle of the blade's lower edge). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_out` | at the end the old cell's centre ≥ 22 mm from the holder's centre |
| `new_seated` | at the end the new cell's centre within 1.0 mm of the holder's centre, tilt ≤ 5°, underside within −0.3…0.5 mm of the board, the pad lifted ≥ 0.2 mm (on it) |
| `released_and_still_1s` | for the last ≥ 1 s no robot/tool contact with a cell or the pad (> 5 mN), nothing attached, both cells move ≤ 1 mm, both conditions above hold |
| `physics_integrity` | the cells and the pad dynamic with gravity at the end; every joint on them declared |
| `cells_not_crushed` | at no time a robot/tool contact force on either cell above 30 N (the reference: ≤ 3.1 N) |

## 8. Stages
Old cell out → new cell seated → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(51000 + seed)`): the board's place (± 15 / 20 mm), the new cell's place (± 3 mm). Hidden:
the clip force U(8, 14) N.

## 10. Assets and licences
The bay, the bench, the board, the holder, the clip and the cells are authored by the scene (this repository,
CC-BY-4.0); the shelving, totes and drums are NVIDIA SimReady assets; the station is the platform's; Poly Haven HDRI
(CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The clip is a declared prismatic spring under a rigid pad (no bending spring strip); the cells are rigid prisms. A
printed vacuum cup does not seal on the cells (they are marked not sealable: their tops are embossed).
