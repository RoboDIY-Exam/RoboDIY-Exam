# Open the jar with two arms

| Field | Value |
|---|---|
| Setting / robot | Kitchen counter; two Franka Panda arms side by side (fixed bases at y = ∓0.32), each with its own tool station |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the kitchen, the jar, the lid and the plate are the task's own |
| DIY | ×1 (`widejaw`, printed for both arms); 2 tool changes (one per arm) |
| Hidden property | the lid's friction torque (1.4–2.4 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A counter (top z = 0.80) with two Franka arms facing +x, bases (0, ∓0.32, 0.812); their tool stations at (−0.05, ∓0.92)
(opening 250 × 150 mm, 270 mm deep). A glass jar of pickles (body Ø95 × 120 mm, a Ø88 × 12 mm threaded neck, 0.65 kg,
glass μ 0.5) stands loose on the counter at (0.46, 0.00) ± 10 mm, turned ±60°. Its knurled steel lid (Ø100 × 16 mm,
40 g, μ 0.6; its skirt has 1.5 mm of radial play on the neck) sits on the neck. A white plate (floor Ø210 mm, a low rim
from r = 80 mm) stands at (0.40, −0.24) ± 10 mm. A tiled kitchen (cabinets, a window, a fridge, a kettle, a fruit bowl)
surrounds the counter (visual only).

Declared mechanisms (`DECLARED_JOINTS`: `/World/Cell/Mech/`; a floating-base articulation `/World/Cell/Mech/JarArt`
whose root link is the jar):
- Lid thread: revolute joint jar → thread link (an invisible, collision-free link, inertia 2e-5 kg m²) about the jar's
  axis with a saturated velocity-0 drive whose maximum torque is the hidden friction torque, and a one-sided limit at
  the seat (right-hand thread: the lid loosens counter-clockwise from above; the tightening way it does not move). The
  lid (the graded part, a free rigid body from the start, 0.2 mm above the shoulder) is held to the thread link by a
  fixed coupling joint (`/World/Cell/Mech/LidCouple`).
- Thread release: when the lid has turned 360° relative to the jar, the coupling joint is switched off (a declared joint
  state change, listed in `audit.json`); the lid is then free on the neck. No pose writes to parts. The lid's axial
  travel on the thread is not modelled.

## 2. Goal sentence
"Unscrew the lid of the pickle jar and put the lid on the plate; the jar must stay upright on the counter."

## 3. Design intent
Two-arm counter-holding of a loose object that is wider than the stock gripper: one arm must hold the jar that the
other arm's twist would spin, and both need jaws that open wider than the 80 mm stroke (an outward offset of the
gripping faces, kept clear of the round jar when it is held from the side); torque through printed pads against a
hidden friction torque.

## 4. Why the stock gripper fails
The stock fingers open to 80 mm: they cannot get round the Ø95 mm jar body or the Ø100 mm lid; they land on the lid's
top and on the jar's side and close on nothing, so they can neither hold the jar nor turn the lid.
`controls/stock_only.py` (both arms, guarded). With the right tool on one arm only (`controls/wrong_tool.py`: the wide
jaws turn the lid, the other arm does not hold the jar), the loose jar turns on the counter with the lid: its counter
friction (≈ 0.1 N m) is far below the thread's, so the thread never lets go.

## 5. Tool structure
Open set, one design on both arms: T00 → `widejaw` (TPU95A finger pair: a 20 mm wide, 6 mm thick jaw whose gripping face
stands 14 mm outward of the carriage plane, so the faces open 28–108 mm apart; a bridge 43 mm behind the TCP; TCP = jaw
centre, 60 mm below the finger origin; 70 N per jaw: ≈ 4.2 N m on the lid, ≈ 3.3 N m on the jar body). Two tool
changes, two prints (the limit of 3 counts both arms).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Lid unscrewed (thread released), lid on the plate (centre ≤ 70 mm from the plate's centre, lowest point ≤ 5 mm above its
floor), jar upright on the counter (tilt < 5°, bottom ± 3 mm), released and still for the last ≥ 1 s (no contact of
either arm or tool with the jar or the lid, |v| < 1 cm/s, |ω| < 0.1 rad/s), nothing dropped (no floor contact > 0.5 N),
physics integrity (parts dynamic with gravity at the end; every joint on a part declared).

## 8. Stages
Lid loosening (90° its loosening way) → lid unscrewed → lid off the jar (its bottom 10 mm above the jar's shoulder) →
lid on the plate → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(16000 + seed)`): the jar's place (±10 mm in x and y) and start yaw (±60°), the lid's
friction torque U(1.4, 2.4) N m (hidden), the plate's place (±10 mm).

## 10. Assets and licences
The kitchen, the counter, the jar, the lid, the plate and the stations are authored by the scene (this repository,
CC-BY-4.0); the sky is an NVIDIA sky HDRI in the image. The Franka Panda is the robot of the platform.

## 11. Risks
The thread is a friction drive on an invisible articulated link, coupled to the free lid by a fixed joint that is
switched off at the release (one declared joint change: the episode stays repeatable); the lid's rise on the thread is
not modelled; PhysX friction between the TPU jaws and the lid / the jar sets how much torque they carry.
