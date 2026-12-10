# Stir bar from a digestion vessel

| Field | Value |
|---|---|
| Setting / robot | Analytical chemistry lab, bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×3 (screwdriver bit `driver`, vacuum cup `cup`, long tweezers `tweezers`); 5 tool changes, with change-backs |
| Hidden property | each screw's thread hand; label spot (centre, east or west); screw friction torque 0.35–0.60 N·m |
| Author | Yunbei Zhang |

## 1. Scenario
A black fixture plate (180 × 180 × 30 mm) on the bench (top z = 0.86) carries a stainless digestion vessel (OD 100 mm,
its top face 225 mm above the bench) with a PTFE-lined bore Ø 22–26 mm, 150–180 mm deep (1 mm × 45° mouth chamfer,
liner μ 0.08). The vessel's raised rim forms a Ø 76.6 mm recess round its top face; in it a steel lid (Ø 76 × 8 mm,
0.3 kg, μ 0.35) lies flush with the rim top (0.3 mm side play), with a 12 × 34 mm paper label at one of three spots. Two
slotted cheese-head screws (heads Ø 10 mm, 0.5 mm below the lid top, a 2.0 × 2.5 mm slot with a 0.3 mm chamfer) sit in
two open slots of the lid, 31.5 mm from its axis. A PTFE stir bar (Ø 6 mm, 12–14 mm long, μ 0.1) lies on the bore floor.
A glass rinse beaker (inner Ø 60 mm, 70 mm high) stands on the bench. The tool station (assumed tool-change and print
service, 340 mm deep for long tools) is a cabinet beside the robot. The reference uses about 480 s of the 900 s of simulated time.

**Declared mechanisms** (`DECLARED_JOINTS`; the video footer states them):
- Screws (`/World/Cell/Mech/Screw0`, `Screw1`): links of fixed-base articulations, a revolute joint with a Coulomb
  friction torque (a saturated damping drive, 0.35–0.60 N·m, hidden) and a one-sided stop at the seat; each screw right-
  or left-hand (hidden). Axial travel and removal are not modelled.
- Lid clamp (`/World/Cell/Mech/CoverClamp`): a fixed joint lid ↔ world, released when both screws have been loosened
  720° or more, re-created when the lid is seated again (within 0.4 mm and 4°) and both screws are back within 30° of
  their seat. Both switches are logged as events.
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it.

## 2. Goal sentence
"Unscrew the lid of the digestion vessel, take the PTFE stir bar out of the vessel's deep narrow bore and drop it into
the rinse beaker, then put the lid back and screw it down."

## 3. Design intent
A routine lab chore turned into a chain: open a fastened, flush lid (each screw's direction found by touch, the cup spot
found by a failed seal), retrieve a slippery part from a deep, narrow bore without scraping its liner, and close up in
reverse order. Three tools for three physical problems, and two change-backs.

## 4. Why the stock gripper fails (measured)
Opened over the recessed lid, the stock fingers land on the rim: the lid is flush, with no edge to grip. Closed, the
26 mm fingertips stop on a screw head and cannot turn a 2 mm slot. The bar lies 150–180 mm down a 22–26 mm bore that the
hand cannot enter. `controls/stock_only.py` (fingers open over the lid, closed onto a screw head, the fingertips into
the screw-head slots to lift the lid, the open fingers over the lid at 90°) moves nothing; the clamp stays on.
`controls/wrong_tool.py` runs the reference program with tweezers whose prongs reach only 140 mm below the carriage: the
hand reaches the vessel before the tips reach the bar, which stays in the bore.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (failed
attempts) → D:driver → D:cup → D:tweezers → D:cup → D:driver: five tool changes, two change-backs. Recovery: a cup spot
that does not seal is tried at the next spot.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `stir_bar_in_beaker` | bar centre ≥ 3 mm inside the beaker's inner wall, between its floor and rim |
| `cover_closed` | lid on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 4° (mod 180°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released |
| `liner_intact` | robot/tool ↔ vessel contact force ≤ 25 N as the median over every 0.1 s window |
| `released` | no robot/tool contact with the bar or the lid, no vacuum hold, in the last row |
| `still` | bar and lid: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no bar/lid–floor contact above 0.5 N; the bar never below the bench top − 20 mm |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part declared, no suction joint left on |

## 8. Stages
1. `screws loosened`: the lid clamp has been released (both screws ≥ 720°).
2. `stir bar out of the vessel`: the bar's centre above the vessel's top face.
3. `stir bar in the beaker`: the `stir_bar_in_beaker` condition.
4. `lid closed`: the `cover_closed` condition.
5. `screws tight`: the `screws_tight` condition.
6. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 38000 + seed): vessel centre (0.50, 0.06) ± 12 mm; bore Ø 22–26 mm, depth 150–180 mm; bar
length 12–14 mm, yaw 0–180°; beaker (0.34, −0.22) ± 12 mm. A second rng (38500 + seed): label spot (hidden); lid yaw
± 15°; screw slot yaws ± 90°; screw friction torque 0.35–0.60 N·m (hidden); each screw's thread hand (hidden). Public
seed 13 (one right-hand, one left-hand screw, label at the centre); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (vessel, lid, screws, bar, beaker, fixture plate, bench, lab room, cabinets, hood, bottles, stirrer,
digestion block) authored in `scene.py`. From the platform image: the RoboDojo Franka (Apache-2.0); NVIDIA Skies
`surgery_4k.hdr` and SimReady props `tote_b02`, `steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and
materials terms).

## 11. Risks
- The screw, lid and clamp mechanisms are those of `replace-valve-cover-gasket` (the same blade, slot and seal-check
  limits apply; see its card); the tweezers are those of `stir-bar-from-graduated-cylinder` (`IK_SMOOTH` is set: a
  null-space jump swung long tweezers into glass there).
- The bar is slippery (PTFE, μ 0.1) and the bore is lined with PTFE (μ 0.08): the reference grips the bar across its
  diameter with the jaw axis on its short axis and lifts it straight up the bore axis.
