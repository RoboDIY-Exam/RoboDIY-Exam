# Glass into the shadow box

| Field | Value |
|---|---|
| Setting / robot | Home: a desk in a home office; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `glass_cup`); 1 tool change |
| Hidden property | how hard the film of cleaning fluid holds the pane to the mat (1.5–3.0 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The home office of the picture task (desk top z = 0.78). A shadow-box frame lies face down (static) at (0.46, 0.14) ±
12/15 mm, turned U(−30, 30)°: walls 20 mm thick and 50 mm tall round an opening 181 × 131 mm, and inside, at the
bottom, a ledge 10 mm wide (its top at z = 0.788). A felt mat (static, 240 × 190 × 5 mm) at (0.40, −0.22) ± 10 mm,
turned ± 10°, and on it the glass pane (a rigid body: 178 × 128 × 3 mm, 170 g, μ 0.30), ± 15/12 mm and ± 8° on the
mat. Real PhysX colliders: the desk, the wall behind it, the box's four walls and four ledge strips, the mat, the pane.
A film holds the pane to the mat (declared joint).

## 2. Goal sentence
"Put the new glass pane into the shadow-box frame, down on its ledge."

## 3. Design intent
Fitting a pane into a deep frame: it lies flat and is wider than the fingers open, so it is lifted by suction; in the
box it has 1.5 mm to spare on each side, so it must be turned to the box within a degree and centred, and lowered 42
mm down inside the walls, which the hand (200 × 63 mm) cannot follow: the cup's stem must be long.

## 4. Why the stock gripper fails
The pane is 178 × 128 mm and 3 mm thick, flat on its mat: opened fully (80 mm) across its edge or its middle and
lowered, the fingertips stop on it and close on nothing (`controls/stock_only.py`). A cup whose lip is only 30 mm below
the hand (`controls/wrong_tool.py`, `stubby_cup`) holds the pane, but the hand meets the box's walls while the pane is
still 9 mm above the ledge.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `glass_cup`
(TPU95A flange tool: a stem 12 mm across down to a suction cup 40 mm across, its lip 100 mm below the hand; it holds
60 N; TCP = the lip's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `pane_on_the_ledge` | at the end in the box (its middle within 20 mm of the box's), its underside within 1 mm of the ledge, tilt ≤ 1.5° |
| `never_dropped` | it never touches the desk (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the pane dynamic with gravity at the end; only the declared film on it; no suction joint left on |

## 8. Stages
Pane off the mat (its underside 3 mm up) → on the ledge → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(114000 + seed)`): the box's place (± 12 mm, ± 15 mm) and turn (−30–30°), the mat's
place (± 10 mm) and turn (± 10°), the pane's place on it (± 15 mm, ± 12 mm) and turn (± 8°). Hidden: the film's stick
U(1.5, 3.0) N.

## 10. Assets and licences
The shadow box, the mat and the pane are authored by the scene (this repository, CC-BY-4.0); the office is that of the
picture task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The film is a fixed joint with a break force, so it lets go all at once. The pane is a rigid box: glass does not
break here, however hard it is pressed.
