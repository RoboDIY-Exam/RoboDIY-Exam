# Open the snap-cap tube

| Field | Value |
|---|---|
| Setting / robot | Lab: molecular-biology bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 lid flipper `flipper`); 1 tool change |
| Hidden property | how hard the red lid's latch holds (2–5 N pushed up at the tab) |
| Author | Yunbei Zhang |

## 1. Scenario
The molecular-biology lab of the tube-rack task (bench top z = 0.80; the robot on a 12 mm riser). An aluminium cooling
block (76 × 108 × 40 mm, static) at (0.44, 0.04) ± 15 / 30 mm holds 24 snap-cap tubes, 4 columns along x and 6 rows
along y, 16 mm apart: each tube's body (Ø10.8) and rim (Ø12 × 1 mm, its top 6 mm above the block) are static
colliders; each lid (Ø12 × 2 mm) sits on its rim, hinged at the rim's +x edge, with a tab toward −x (5 mm wide, 3 mm
beyond the lid, 0.8 mm thick, its underside level with the rim's top). The gap between neighbouring rims is 4 mm; the
tab fills 3 mm of it. One tube in the back column (+x), at rows 1–4, has a red lid (a 5 g rigid body, mass raised for
solver stability); the other 23 lids are static. Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the hinge, a revolute joint world → red lid about y at
the rim's +x edge (0 to 110°); the latch, a D6 joint world → red lid at the hinge that locks only the rotation about
y, breakable at a torque of the hidden pop force (U(2, 5) N) × 13.5 mm (the tab's middle from the hinge). Past 90° the
lid's weight takes it onto the 110° stop.

## 2. Goal sentence
"Flip open the lid of the red-lidded tube in the cooling block, so that it stays open."

## 3. Design intent
A thin feature in a tight space (a 0.8 mm tab in a 4 mm gap, between other lids' tabs), a hook that has to get under
it from the side, a latch of hidden force found by pushing, and a motion that follows the hinge past upright (a
straight lift leaves the lid short of upright, and it falls back).

## 4. Why the stock gripper fails
A fingertip is 9 mm thick and 26 mm wide; closed, the tips are 18 × 26 mm: nothing of them enters the 4 mm gaps
between the rims, and nothing of the lid sticks out but the tab, whose underside is level with the rims' tops.
`controls/stock_only.py` (the closed tips pressed into the gap beside the tab and swept through it, then lifted; then
the same tilted 40° so that a corner leads): the lid stays latched. A blade without a foot (`controls/wrong_tool.py`,
`flat_blade`) gets down the gap but only pushes on the tab's side.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `flipper` (rigid
PA12 flange tool: a 10 × 10 mm stem, a short taper, a blade 1.4 × 2 mm from z 23 to 44, a T-foot 1.4 mm thick, 10 mm
long and 1.2 mm tall at its end; TCP (0, 0, 44) = the foot's top face under the blade). One tool change, one print.
Wrong designs: a foot thicker than ~3 mm or a blade thicker than ~3 mm (they do not fit the gap), a foot longer than
~10 mm (it does not fit between two tabs on the way down), a hook from above (the tab's underside is level with the
rims).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `lid_open` | the red lid open ≥ 100°, in the last row |
| `lid_not_forced` | robot/tool force on the lid ≤ 15 N (median over any 0.1 s of the 30 Hz contact log) |
| `released` | no robot/tool contact with the lid (> 5 mN), no vacuum hold, in the last row |
| `hold_1s_final` | open ≥ 100°, released, and turning < 1° for the last ≥ 1 s |
| `physics_integrity` | the lid dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Lid popped (open > 2°) → lid past upright (> 90°) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(66000 + seed)`): the block's place (± 15 / 30 mm) and which row of its back column has
the red lid (rows 1–4); hidden: the latch's pop force U(2, 5) N.

## 10. Assets and licences
The block, the tubes and the lids are authored by the scene (this repository, CC-BY-4.0); the lab, the bench and the
station are those of the tube-rack task (Poly Haven / NVIDIA HDRI and SimReady props from the image). The Franka Panda
is the robot of the platform.

## 11. Risks
The lid's tab and the foot are thin convex colliders (0.2 mm contact offsets); the latch is a breakable joint (the
pop force is judged by PhysX's joint torque, not a snap-fit model); only the red lid is dynamic.
