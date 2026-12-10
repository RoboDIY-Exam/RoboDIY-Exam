# Stir bar from a graduated cylinder

| Field | Value |
|---|---|
| Setting / robot | Chemistry teaching lab, lab bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (long tweezers `tweezers`); 1 tool change |
| Hidden property | none (the cylinder's bore and depth vary; the standard mode measures them) |
| Author | Yunbei Zhang |

## 1. Scenario
A glass graduated cylinder (bore Ø 22–28 mm, 170–205 mm deep, 1.6 mm wall, μ 0.5) on a blue hexagonal foot stands on
a black phenolic lab bench (top z = 0.90), held by a retort-stand clamp: static colliders. A PTFE stir bar (Ø 7 mm,
16–22 mm long, 4–6 g, μ 0.1) lies on its bottom. A white tray (inner 160 × 110 mm, 12 mm rim) stands on the bench. The
tool station (assumed tool-change and print service) is a cabinet beside the bench. No declared mechanism. Printed
tools are rigid in simulation (PA12 compliance is not modelled), a platform-wide simplification.

## 2. Goal sentence
"Take the magnetic stir bar out of the graduated cylinder and put it on the tray."

## 3. Design intent
Retrieving a stir bar from a tall cylinder is a daily chore in a lab (people use a magnetic retriever or long
tweezers). The agent has to see that neither the hand nor the stock fingers can enter a narrow, tall vessel, and design
slim tweezers that fit the narrowest bore, reach the deepest bottom, fit the printer's 250 mm build length, keep enough
grip after the lever derating, and use them gently (the glass force limit). It is the easiest task of the set.

## 4. Why the stock gripper fails (measured)
The hand (63 mm wide) cannot enter a bore of 22–28 mm, and the stock fingers reach only 47 mm below it, while the bar
lies 170–205 mm below the rim: a guarded descent down the axis stops on the rim. `controls/stock_only.py` (closed fingers, open fingers, a 20° tilted approach, each a guarded descent
followed by closing and lifting) stops on the rim every time (glass force 11 N); the bar stays in the cylinder.
`controls/wrong_tool.py` runs the reference program with tweezers whose prongs reach only 140 mm below the carriage:
the hand reaches the rim before the tips reach the bar.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (failed
attempt) → D:tweezers. No change back, no recovery needed.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bar_on_tray` | bar centre inside the tray's inner footprint; its lowest point ≤ 6 mm above the tray floor |
| `glassware_intact` | robot/tool ↔ cylinder contact force ≤ 25 N as the median over every 0.1 s window (3 log rows) |
| `released` | no robot/tool contact with the bar in the last row |
| `still` | bar speed < 1 cm/s and angular speed < 0.1 rad/s in the last row (finite differences of the logged pose) |
| `hold_1s_final` | on the tray, released and still in every row of the last ≥ 1 s |
| `bar_never_on_bench_or_floor` | no bar–bench or bar–floor contact above 0.5 N; never below the bench top − 20 mm |
| `physics_integrity` | the bar is dynamic with gravity; no joint references it |

## 8. Stages
1. `bar lifted`: the bar's centre 10 mm or more above where it lay.
2. `bar out of the cylinder`: its centre 5 mm or more above the rim.
3. `bar on the tray`: the `bar_on_tray` condition.
4. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 3000 + seed): cylinder bore 22–28 mm and depth 170–205 mm; bar length 16 mm to
min(22 mm, bore − 5 mm); cylinder place (0.44, 0.10) ± 15 mm; bar yaw 0–180°; tray place (0.30, −0.24) ± 15 mm. Public
seed 11; the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (lab bench, cylinder, foot, retort stand, stir bar, tray, stirrer, glassware, bottles, fume hood, room)
authored in `scene.py`. From the platform image: the platform's procedural `wall_paint.png`; the RoboDojo Franka
(Apache-2.0); NVIDIA Skies `hospital_room_4k.hdr` (NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- Long tools: the station's insertion height scales with the longer of the old and new tool, and the scene sets
  `IK_SMOOTH`: a 0.18 rad IK null-space jump swung the 228 mm tweezers into the glass (measured).
- The bar is slippery (PTFE, μ 0.1); the reference grips it across its diameter, with the jaw axis on its short axis.
