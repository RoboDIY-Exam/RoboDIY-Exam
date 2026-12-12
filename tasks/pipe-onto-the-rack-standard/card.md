# Pipe onto the rack

| Field | Value |
|---|---|
| Setting / robot | Industrial: a steel fitter's bench in a maintenance bay; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `pipe_cradle`, printed for each arm); 2 tool changes |
| Hidden property | how heavy the pipe is (3.6–4.2 kg); which end is heavier (its centre of mass up to 80 mm off its middle) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and the fitter's bench of the two-arm bolt task (bench top z = 0.80). Two arms on riser plates at
y = −0.32 (right) and +0.32 (left), both facing +x, each with its own tool station beyond its end of the bench. A steel
pipe (a rigid body: a 24-sided prism 100 mm across and 900 mm long, along y; 3.6–4.2 kg, its centre of mass U(−80, 80)
mm along its axis, both hidden; μ 0.40) rests in two V-blocks (static: 110 × 40 × 50 mm, a 90° V 40 mm deep) at
x = 0.45 ± 10 mm, y = ±0.36. A pipe rack (static) at x = 0.62 ± 10 mm: two saddles of the V-blocks' shape, their tops
at z = 1.05, on posts 40 mm square. Real PhysX colliders: the bench, the V-blocks and the saddles (two convex halves
each), the posts, the pipe. No declared joints.

## 2. Goal sentence
"With both arms, lift the steel pipe off its V-blocks and lay it in the rack's two saddles, keeping it level."

## 3. Design intent
A two-person lift: the pipe is too long and too heavy for one arm (its heavier side alone can be 2.9 kg against one
arm's 3 kg) and wider than the fingers open, so each arm needs a cradle that goes in under it, and the two must lift,
carry and lower it together. The API moves one arm at a time, so they take small turns; each arm sags by its own share
of a load that is not reported, so each brings the pipe's axis over it to a common height by measurement.

## 4. Why the stock gripper fails
The fingers open 80 mm; the pipe is 100 mm across: opened across it from above, the fingertips stop on its top and
close on nothing (`controls/stock_only.py`). A cradle on a short post (`controls/wrong_tool.py`, `short_cradle`, its V
60 mm below the hand) cannot get under the pipe: the hand itself runs into the pipe's side first.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode for both arms (60 s each).
Reference: each arm T00 → `pipe_cradle` (PA12 flange tool: a post 131 mm down from the hand, an arm along the tool's
+y into a V cradle 60 mm long, faces 27° from level (steeper than the pipe's friction angle: nudged up a face, it
slides back), its bottom line 71 mm in front of the post; the pipe's axis sits 56 mm above it, 13 mm clear of the
post, the hand 19 mm above the pipe; TCP = the middle of the V's bottom). Two tool changes, two prints of one design.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `pipe_in_the_saddles` | at the end its axis within 3 mm of its resting height and within 6 mm of the rack's x at both saddles, its middle within 30 mm of y = 0, tilt ≤ 1.5° |
| `kept_level` | its tilt (axis from level) never exceeds 5° |
| `never_dropped` | it never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of either arm or its tools with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the pipe dynamic with gravity at the end; no joint on it |

## 8. Stages
Pipe lifted (20 mm off its V-blocks) → over the rack → in the saddles → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(103000 + seed)`): the V-blocks' x (± 10 mm), the pipe's place along y (± 10 mm), the
rack's x (± 10 mm). Hidden: the pipe's mass U(3.6, 4.2) kg and its centre of mass U(−80, 80) mm along its axis.

## 10. Assets and licences
The pipe, the V-blocks and the rack are authored by the scene (this repository, CC-BY-4.0); the bench and the bay are
those of the two-arm bolt task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda arms are the robots
of the platform (robodiy_sim.bimanual for the second arm).

## 11. Risks
The sand is not simulated: "kept level" is the pipe's tilt and its centre of mass is fixed off its middle. The pipe's
collider is a 24-sided prism, so it rests in a V on two flats rather than two lines. Each arm is position-controlled
and gravity-compensated: under 15–28 N each cradle sags a few millimetres, which is why the reference brings the axis
to the target by its measured height, not by the commanded one.
