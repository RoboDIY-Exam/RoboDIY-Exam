# Ball bearing press-fit

| Field | Value |
|---|---|
| Setting / robot | Industrial assembly bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×2 (internal-grip prongs `expander`, ring press head `presshead`); 2 tool changes |
| Hidden property | press-in force (spring-shoe preload 48–64 N each); shoulder depth 14.0–15.2 mm |
| Author | Yunbei Zhang |

## 1. Scenario
A press fixture plate (220 × 220 × 30 mm) on the bench carries a cast-iron housing (OD 90 mm, top face 70 mm above the
bench), static. Its bore: Ø 47.5 mm (0.25 mm radial play on the bearing), 1 mm × 45° mouth chamfer, a plain 5 mm
lead-in, then four spring shoes, and a shoulder 14.0–15.2 mm below the top face (Ø 38 mm through-hole below it). The
bore is oiled (μ 0.12). A blue parts tray holds the bearing in a Ø 48.6 × 14.6 mm pocket; the bearing's top face is
0.4 mm below the tray top. The bearing is a 6204 (OD 47, bore 20, 14 wide, 110 g, μ 0.3), one rigid body (48 convex
annulus segments; rings and balls do not move relative to each other). The tool station (assumed tool-change and
print service) is a cabinet beside the bench.

**Declared mechanism:** the interference fit is modelled by four spring shoes in the clearance bore, one fixed-base
articulation each (`/World/Cell/Mech/Shoe0` to `Shoe3`, in `DECLARED_JOINTS`) with a radial prismatic joint and a spring drive:
protrusion 0.4 mm, 10° lead taper, travel 2 mm, k = 20 kN/m, preload 48–64 N per shoe (hidden), μ 0.3. The axial force
to press the bearing in is the shoes' friction. PhysX rigid bodies cannot hold a real interference fit stably, and a
rigid 0.1 mm seat drawer-locked a 0.3° tilted bearing 0.5 mm short of the shoulder (measured), hence the shoes, like a
tolerance ring. No joint references the bearing. The video footer states the mechanism.

**Measured, not simulated:** brinelling. Every robot/tool contact on the bearing within 16 mm of its axis contributes
the z component of its normal and friction impulses (PhysX friction anchors, `FRICTION_ANCHORS`) to the trace
(`inner_ring_axial_impulse_Ns`, `inner_ring_axial_N`).

## 2. Goal sentence
"Press the bearing into the housing bore."

## 3. Design intent
Two physical problems a person solves with printed tools: picking a flush part that offers no outside grip (grip it
from inside its bore), and pressing a bearing in without putting the press force through the balls (push only on the
ring being fitted). The press force and the seat depth are unknown, so the press has to be guarded and measured: press
until a fresh press no longer moves the bearing. One combined tool (prongs plus a ring) can also work.

## 4. Why the stock gripper fails (measured)
The bearing lies 0.4 mm below the tray top in a pocket with 0.8 mm side gap, so the open fingers land on the tray
around the pocket and cannot reach the 47 mm outer ring; with the bearing 2 mm proud, the stock fingers did grip the
exposed rim (measured), hence the flush pocket. The closed finger pair is 26 mm wide and cannot enter the 20 mm bore,
so the fingertips stop on the bearing face. `controls/stock_only.py` tries closed fingers on the centre, 60 mm open at
yaw 0° and 90°, and 45 mm open (fingertips on the face at the rim); the bearing is never lifted, so it stays in the
tray and every seed scores 0. Pressing with fingertips would load the inner ring anyway.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (failed
attempt) → D:expander (pick and place into the bore mouth) → D:presshead (press home). No change back, no recovery
needed.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bearing_seated` | final lower face within ±0.3 mm of the shoulder, axis within 0.5 mm of the bore axis, tilt < 0.5° |
| `no_brinelling` | axial force of robot/tool contacts at r < 16 mm from the bearing axis (normal + friction) ≤ 40 N as the mean over any 1/30 s window (one log row: impulse / time) |
| `released` | no robot/tool contact with the bearing in the last row |
| `still` | bearing speed < 1 cm/s and angular speed < 0.1 rad/s in the last row (finite differences of the logged pose) |
| `hold_1s_final` | released, still and seated in every row of the last ≥ 1 s |
| `never_dropped` | no bearing–floor contact above 0.5 N, never below the bench top − 20 mm |
| `physics_integrity` | the bearing is dynamic with gravity; no joint references it |

## 8. Stages
1. `bearing lifted`: the bearing centre ≥ 10 mm above where it lay.
2. `bearing in the bore`: its lower face below the housing's top face, axis within 1 mm of the bore axis.
3. `bearing seated`: the seat condition of `bearing_seated`.
4. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 4000 + seed): housing centre (0.50, 0.06) ± 12 mm; tray (bearing) centre (0.34, −0.20)
± 12 mm; bearing yaw ± 30°; spring-shoe preload uniform 48–64 N (hidden; at 28–48 N, as first proposed, a flat
punch on the inner ring seated the bearing within the 40 N limit on scenes with a preload near 40 N or less, measured); shoulder depth uniform 14.0–15.2 mm below
the top face (hidden). The bearing (a 6204) is the same in every scene. Public seed 11; the maintainers keep one hidden
seed.

## 10. Assets and licences
Own geometry (bench, fixture, housing, shoes, tray, bearing, arbor press, walls) authored in `scene.py`. From the
platform image: ambientCG Metal029 (CC0, bench top); RoboDojo brick texture `material_0564` and the Franka (Apache-2.0);
NVIDIA Skies `carpentry_shop_01_4k.hdr` and SimReady props `industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03`
(visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- Robustness of the reference (checked on 20 more seeds, 21–59 odd): three things made an earlier version fail on
  some seeds, and the reference handles each.
  - The two-prong grip lets the bearing hang tilted about the jaw axis. Set down like that, its low edge caught the
    mouth chamfer and it fell cocked 4–9° onto the shoes, where the pilot could push on the inner ring. The reference
    levels it with the hand and aligns its lowest point before lowering it.
  - `move_hand` never moves slower than 10 mm/s (it raises any lower speed), so a press reaches the shoulder at 10–15
    mm/s; the blow (500–1000 N for one log tick) can spring the bearing back up by 0.05–0.5 mm, often tilted. The
    reference measures the bearing after each press and presses again (see 6.3).
  - A guarded move that starts with the tool touching a part measures that part's contacts with everything else; with
    the pilot in the bearing bore that is the four shoes' normal force (up to ~200 N), so a press could stop at once.
    Every press of the reference starts with the head clear above the bearing.
- Fingertip taps on the bearing face during the stock attempt give a 1–2 sample transient on the inner ring (peak up to
  ~100 N in one 240 Hz step) whose 1/30 s impulse mean stays well below 40 N (6 N measured); the predicate uses the
  impulse mean, as the instruction states. The window was 0.1 s at first: a fast stroke of a flat punch through the
  shoes then averaged 31 N on one scene and passed; over 1/30 s the same stroke reads 54 N. Measured window means: the
  reference 23–27 N (stiffest and public scenes), the flat punch 54–136 N.
- The bearing resting in its pocket gives ~120 contact pairs per step; the scene uses the platform's `FAST_CONTACTS`
  path (same bookkeeping) to keep the simulation near real time.
