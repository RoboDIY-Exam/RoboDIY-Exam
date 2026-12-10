# Ring out of the sink drain

| Field | Value |
|---|---|
| Setting / robot | Bathroom (BEHAVIOR-1K `Wainscott_1_int`, `bathroom_0` only, its pedestal sinks not loaded); Franka Panda, one arm, fixed base on a pedestal, facing −y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS; CCD on for the ring); the house is BEHAVIOR-1K, the sink, ring and dish are the task's own |
| DIY | ×1 (`hook`); 1 tool change |
| Hidden property | the drain's depth (88–100 mm); the ring's place in the trap arm (33.5–37 mm from the drain axis, never reported); the ring's mass (5–8 g) and friction (0.36–0.44) |
| Author | Yunbei Zhang |

## 1. Scenario
The task's own pedestal sink (fixed; ceramic, μ 0.5) at (4.09, 8.58): a rounded deck (540 × 440 mm, top z = 0.860), a
revolved basin draining through a Ø 38 mm opening at z = 0.700 into a vertical pipe (4 mm wall, μ 0.4), which turns into
a horizontal trap arm of the same bore toward −y, closed by a cleanout cap 58 mm from the axis, with a slip-joint groove
(4 mm wide, 3 mm deep) across it 33.5–37 mm from the axis. A gold ring (Ø 24 / Ø 18 × 3 mm, 16 convex sector colliders,
CCD) stands on edge in the groove, leaning 8° toward the wall. A glazed ring dish (Ø 100 mm, 16 mm tall, 80 g) on the
cabinet top at (4.55, 8.68, 0.895). The arm on a pedestal at (4.09, 9.20), base z = 0.86, facing −y; the tool station at
(4.70, 9.62). No declared mechanism.

## 2. Goal sentence
"A ring fell into the bathroom sink drain. Get it out and put it in the ring dish."

## 3. Design intent
Access round a bend, found blind: the part is beyond every straight line through the opening and its pose is not
reported, so the tool must turn the corner and the search must be done by touch (the floor of the trap, then the ring
itself). The placement then needs a controlled release from a hook.

## 4. Why the stock gripper fails (measured)
The stock fingers (and the hand) are wider than the 38 mm opening: lowered at any jaw angle, open or closed, they stop
on its rim (`controls/stock_only.py`). Straight tweezers that reach the bottom of a straight drain cannot reach into the
trap arm (`controls/wrong_tool.py`).

## 5. Tool structure
Open set. T00 → `hook` (PA12 finger pair; closed, the halves form one L-hook: 3 mm shaft, 190 mm reach below the clamp
face, a 30 × 4 mm arm with a 2.5 mm tip lip). No change back.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
In the dish (centre within 30 mm horizontally; lowest point between 3 mm below the dish's floor top and its rim; touching
only the dish). Out of the drain (centre above the deck). Released and still for the last ≥ 1 s. Dish in place
(< 30 mm, < 10°). Never dropped (never on the floor). Physics integrity.

## 8. Stages
Ring caught (≥ 10 mm above where it stood) → out of the drain → in the dish → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(700 + seed)`), all hidden: the drain's depth U(88, 100) mm, the groove's distance
U(33.5, 37) mm, the ring's mass U(5, 8) g and friction U(0.36, 0.44).

## 10. Assets and licences
The house `Wainscott_1_int` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The sink, the ring, the dish, the pedestal and
the tool station are authored by the scene (this repository, CC-BY-4.0).

## 11. Risks
The ring is thin (3 mm): CCD is on for it. The release relies on the ring sliding off the tilted tip; the reference turns
the hook to point at the robot (yaw 80, the end of the yaw range) because a tip-down tilt moves the hand toward the tip.
