# Infuser out of the teapot

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a kitchen counter; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `tea_hook`); 1 tool change |
| Hidden property | how hard the wet leaves stick the infuser to the pot's bottom (1.5–3.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the carafe task (counter top z = 0.80). A porcelain teapot (static: a body 150 mm across and 100 mm
tall, a shoulder narrowing to a neck 70 mm across inside, its rim at z = 0.945; lid off) at (0.50, 0.08) ± 12/15 mm.
On its bottom, within 6 mm of its axis, a steel mesh tea infuser (a rigid body: a basket 44 mm across and 35 mm tall,
50 g, μ 0.35; on top, on a 2 mm stem, an upright loop of 2 mm wire, 18 mm across, 14 mm inside, its opening facing
U(0, 180)°). A saucer (static, 150 mm across) at (0.42, −0.20) ± 12/15 mm. Real PhysX colliders: the counter; the
teapot's bottom, 32 wall sectors, 4 × 32 shoulder pieces and 24 neck sectors; the infuser's basket, stem and twelve
wire pieces of its loop; the saucer's floor and rim. The wet leaves hold the infuser down (declared joint).

## 2. Goal sentence
"Lift the tea infuser out of the teapot by its small loop and set it down on the saucer."

## 3. Design intent
Fishing a small part out of a deep vessel by a feature too small for fingers: the hand does not go into the teapot's
opening and the fingertips reach far short of the infuser, so a long hook has to go down through the opening, thread
the loop along its axis, lift (breaking the leaves' hold), bring the hanging infuser up through the neck and set it on
the saucer, then come back out of the loop the way it went in.

## 4. Why the stock gripper fails
The hand (63 × 200 mm) does not go into the opening (70 mm across) and the fingertips reach 47 mm below it: lowered
over the opening, they stop 86 mm above the loop and close on nothing (`controls/stock_only.py`). A hook whose bar is
only 76 mm below the hand (`controls/wrong_tool.py`, `short_hook`) is stopped by the rim before it gets down to the
loop.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `tea_hook` (PA12
flange tool: a rod 6 × 6 mm reaching 169.5 mm below the hand, at its foot a bar 4 × 3.5 mm out along +x to x 14, its
last 3 mm turned up 5 mm; TCP = the middle of the bar's top, (7, 0, 166)). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `infuser_on_the_saucer` | at the end out of the teapot, its middle within 55 mm of the saucer's centre, its lowest point ≤ 6 mm above the floor, tilt ≤ 15° |
| `never_dropped` | it never touches the counter (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the infuser dynamic with gravity at the end; only the declared leaves' joint on it |

## 8. Stages
Infuser out of the teapot (its basket's bottom above the rim) → on the saucer → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(108000 + seed)`): the teapot's place (± 12 mm, ± 15 mm), the infuser's place on its
bottom (± 6 mm) and the way its loop faces (0–180°), the saucer's place (± 12 mm, ± 15 mm). Hidden: the leaves' stick
U(1.5, 3.5) N.

## 10. Assets and licences
The teapot, the infuser and the saucer are authored by the scene (this repository, CC-BY-4.0); the kitchen is that of
the carafe task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The loop is twelve straight pieces of wire, so its inside is a 12-sided polygon. The tea is visual (no fluid). The
leaves' hold is a fixed joint with a break force: it lets go all at once.
