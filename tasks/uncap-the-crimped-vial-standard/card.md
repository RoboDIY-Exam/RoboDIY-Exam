# Uncap the crimped vial

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy lab bench, a crimped sample vial in a vial block; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `cap_puller`); 1 tool change |
| Hidden property | how hard the crimp holds the cap (30–45 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A biology lab (visual: the lab of the test-tube tasks: vinyl floor, wall cabinets, a reagent shelf, a centrifuge, a
pipette stand). The robot stands on a 12 mm riser plate on an epoxy bench (top z = 0.80). An aluminium vial block
(80 × 60 × 40 mm, static) stands at (0.47, 0.04) ± 15 / 30 mm; in its middle well a 20 mm headspace vial (static): body
Ø 23 mm, its flat shoulder 27 mm above the block, a neck Ø 15 × 7 mm, a lip Ø 17 mm. On it a crimped aluminium cap
(Ø 22 × 7 mm, 10 g, μ 0.15; its colliders a top disc, a ring of 24 skirt sectors and a ring of 24 curl sectors whose
inner edge is at Ø 15.8 mm) sits on the vial's lip; between its curled lower edge and the shoulder there is a 7 mm gap.
A glass waste beaker (Ø 80 × 60 mm, static: a floor and a ring of wall sectors) stands at (0.40, −0.20) ± 15 mm. Tool
station at (−0.05, −0.60), beyond the bench's −y end (opening 250 × 150 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the crimp `/World/Cell/Mech/Crimp` is a breakable D6
joint world → cap: its rotations locked (it stays square on the vial), transZ limited to [−10, 0] mm (only a pull up
loads it; the vial's lip carries the weight), x and y free (the skirt round the lip holds it sideways). PhysX breaks it
when its force exceeds the hidden 30–45 N; then the cap lifts off freely. The cap's curled edge would be trapped under
the lip by geometry: the lip bead is visual only, the cap's collisions with the vial's neck are filtered out, and only
the lip's top face (a disc 13 mm across) carries it.

## 2. Goal sentence
"Take the crimped aluminium cap off the sample vial and drop it in the waste beaker."

## 3. Design intent
The small-scale version of a gear puller: friction on a smooth aluminium cap is not enough, so the tool takes the cap
from below, with lips thin enough for the 7 mm gap and short enough not to bind on the neck, closed by the jaws and
pulled straight up by the arm.

## 4. Why the stock gripper fails
Squeezed at the jaws' 70 N limit, the stock pads hold about 2 × 0.15 × 70 = 21 N on the smooth skirt, against 30–45 N
needed: they slide up it (`controls/stock_only.py`: closes on the skirt and pulls up 20 mm in 0.5 mm steps; the cap
stays on). Their 9 mm tips do not fit the 7 mm gap. A puller with 8 mm lips (`controls/wrong_tool.py`,
`cap_puller_thick`) cannot get its lips under the cap: down on the shoulder, their tops are beside the skirt.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cap_puller` (PA12
finger pair: the mount pad, a neck, a straight body 14 × 3 mm (y 3–6) down to z 60, and at its tip a lip 3 mm deep
(y 0–3) and 2.5 mm thick (z 57.5–60) that points at the other finger; TCP (0, 0, 58.75) = the lips' centre, within
60 mm of the finger origin: the full 70 N per jaw). Closed on the 22 mm skirt the bodies touch it at an opening of
16 mm and the lips reach 3 mm in under the curled edge, 0.5 mm from the neck. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `freed` | the crimp let go (the cap rose ≥ 1 mm) at some time |
| `off_the_vial` | all of the cap above the vial's lip (or its centre ≥ 30 mm from the vial's axis) at some time |
| `in_beaker` | at the end, its centre within 34 mm of the beaker's axis, its lowest point ≤ 3 mm above the floor |
| `released` | no robot/tool contact with the cap (> 5 mN) in the last row, nothing attached |
| `still` | its speed < 1 cm/s and angular speed < 0.1 rad/s in the last row |
| `hold_1s_final` | in the beaker, released and still for the last ≥ 1 s |
| `physics_integrity` | the cap dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Crimp freed → off the vial → in the beaker → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(50000 + seed)`): the block's place (± 15 / 30 mm), the beaker's place (± 15 mm).
Hidden: the crimp force U(30, 45) N.

## 10. Assets and licences
The lab, the bench, the block, the vial, the cap and the beaker are authored by the scene (this repository,
CC-BY-4.0); the stool and the bin are NVIDIA SimReady assets; the station is the platform's; Poly Haven HDRI (CC0). The
Franka Panda is the robot of the platform.

## 11. Risks
The crimp is a declared breakable joint (a one-sided limit along the vial's axis, the rotations locked), not a modelled
crimped skin; the cap's curl does not collide with the neck. A breakable joint can let go early on a hard knock: the
reference closes slowly.
