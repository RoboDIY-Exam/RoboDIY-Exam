# Gel onto the transilluminator

| Field | Value |
|---|---|
| Setting / robot | Lab: molecular-biology lab bench; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 gel paddle `gel_paddle`); 1 tool change |
| Hidden property | how hard the gel sticks to the tray's floor (4–8 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The molecular-biology lab of the one-arm lab tasks (epoxy bench top z = 0.80, the robot on a riser plate at the
origin, its tool station at (−0.02, −0.60)). A UV transilluminator (static, 240 × 200 × 60 mm; its top a glass plate
210 × 170 mm from its −x end, μ 0.25) with its −x end at x = 0.50 ± 10 mm, centred at y = 0 ± 15 mm. Against that end a
static gel casting tray on a stand: inside 110 × 78 mm, its floor 0.5 mm above the glass, acrylic walls 3 mm thick and
12 mm tall on the back (−x) and both sides, open at +x where it meets the glass. In it an agarose gel (a free rigid
body, 100 × 70 × 6 mm, 45 g, μ 0.25 static / 0.20 dynamic with the "min" combine mode: whatever touches it, the
friction is at most that) 5 mm from the back wall and 4 mm from each side wall. A comb and a glove box (visual).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- the gel's hold on the tray: a fixed joint world → gel with the hidden break force, U(4, 8) N (break torque 1e4 N m);
  nothing changes it at run time.

## 2. Goal sentence
"Slide the agarose gel out of its casting tray onto the transilluminator's glass."

## 3. Design intent
A daily step in a molecular-biology lab: after the run, the gel is slid out of its casting tray onto the
transilluminator to be imaged. It is soft and slippery, so it is never pinched; it is pushed by its back edge with a
spatula, and it first has to be broken free of the tray. The gaps round it in the tray are narrower than a fingertip,
so the robot needs a thin paddle; the gel's hold is felt, not reported, and the gel must not be pressed hard.

## 4. Why the stock gripper fails
The gel lies 5 mm from the back wall and 4 mm from the side walls, and the walls stand 6 mm above its top: the
fingertips (about 9 mm thick) do not get beside it, and a tilted fingertip's corner reaches about 2.5 mm into the gap,
not down to the gel. On top of it they slide: with the "min" friction the gel's grip on a fingertip is never more than
its grip on the tray, so it cannot be dragged, and pressing harder than 20 N crushes it. `controls/stock_only.py`
(closed fingertips pressed on its top near the back edge and dragged 60 mm): the gel stays in the tray. A paddle with a
6 mm blade (`controls/wrong_tool.py`, `fat_paddle`) does not go down the gap.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `gel_paddle`
(rigid PA12 flange tool: a 10 × 10 mm shaft down to z 120 and a blade 3 mm thick and 50 mm wide down to z 150; TCP
(0, 0, 150) = the middle of the blade's lower edge). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `gel_on_glass` | all four corners on the glass, its underside within 2 mm of it, tilt < 5°, in the last row |
| `gel_not_crushed` | the robot's and tools' contact force on the gel ≤ 20 N (median over any 0.1 s window, summed) |
| `released_and_still_1s` | on the glass for the last ≥ 1 s, no robot/tool contact with the gel, the gel still |
| `nothing_dropped` | no gel–bench or gel–floor contact > 0.5 N |
| `physics_integrity` | the gel dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Gel loose (moved 2 mm) → gel half out (its back edge within 50 mm of the glass) → gel on the glass → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(84000 + seed)`): where the transilluminator and the tray stand (± 10 mm in x, ± 15 mm
in y); hidden: the gel's hold, U(4, 8) N.

## 10. Assets and licences
The transilluminator, the tray and its stand, the gel and the props are authored by the scene (this repository,
CC-BY-4.0); the lab room and the station are those of the one-arm lab tasks (SimReady stool and bin from the image;
Poly Haven HDRI, CC0). The Franka Panda arm is the robot of the platform.

## 11. Risks
The gel's hold is a break force on a declared fixed joint (it breaks once under the push and does not come back). The
blade works with 1 mm on each side in the gap; the gel crosses a 0.5 mm step down from the tray's floor onto the glass.
