# Cap off the bottle

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a counter with sage cabinets, a bottle in a holder; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `cap_claw`); 1 tool change |
| Hidden property | the pull at which the crimp lets go (40–60 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (the backdrop of the cake-ring task; counter top z = 0.80). A green glass bottle (static) stands in a wooden
holder at (0.47, 0.04) ± 15 / 30 mm: a body 60 mm across and 150 mm tall, a shoulder up to a neck 25 mm across, its mouth
230 mm up. On the mouth a crown cap (12 g, glossy paint μ 0.15): a top disc 32 mm across, a skirt (r 14.0–15.6 mm) 5.5 mm
deep round the mouth's bead, and at its lower edge a flare 32.6 mm across and 1 mm deep, 6.5 mm below the cap's top.
6 mm below the flare a glass collar (a neck ring 40 mm across, 4 mm high) rings the neck: under the cap's edge a slot
6 mm high. The bead under the skirt is visual; a thin band at the mouth's top (r 13.5 mm) holds the cap sideways. Tool
station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the crimp: a breakable fixed joint world → cap
(`/Mech/Crimp`), a D6 that keeps the cap square on the mouth (rotations locked, transZ limited to [−10, 0] mm so that
only a pull up loads it, x and y free: the band holds it sideways); PhysX breaks it when its force exceeds the hidden
pull (40–60 N); then the cap is free. (A crimp that broke on a pry torque did not work: the stock jaws merely closing
on the cap exceeded a torque limit of 1.0–1.5 N m and of 10–15 N m alike.)

## 2. Goal sentence
"Get the crown cap off the bottle."

## 3. Design intent
A claw under a lip: the cap is smooth and crimped, so it cannot be pulled off by friction or twisted or tilted off; it
has to be caught under its flared edge with something thin (it fits the 6 mm slot under the flare) and pulled up square.

## 4. Why the stock gripper fails
Pinched across the cap at the jaws' 70 N, the glossy cap (μ 0.15) holds at most about 21 N against the 40–60 N the
crimp takes, and the crimp takes any torque (a tilt or a turn does nothing); the fingers (9 mm thick) do not fit the
6 mm slot under the flare, and the collar (40 mm across) keeps a finger's corner more than 3 mm out from the flare's
edge (`controls/stock_only.py`: pull, tilt, turn; the crimp holds). A claw whose tines reach in only to 16.9 mm from
the axis (`controls/wrong_tool.py`, `cap_claw_wide`) is outside the flare (16.3 mm): it rises beside the cap and never
catches it.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cap_claw` (PA12
flange tool: a stem; a bridge 39 × 8 × 4 mm across y that passes over the cap's top; from each end a leg 2 × 8 mm down
outside the flare (|y| 17.5–19.5 mm); at the foot of each leg a tine 2.5 mm thick and 16 mm long along x pointing in to
|y| 13.8 mm; TCP (0, 0, 100) = the middle of the tines' tops). One tool change, one print. (A first design, a hook with
one lip under one side of the flare, pulled off-centre: the wrist gave, the lip slid along the flare and never pulled
more than 30 N.)

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `crimp_let_go` | at some time the cap has moved 1.5 mm or tilted 5° from its seat |
| `cap_off` | at the end the cap's centre is ≥ 25 mm from the bottle's axis, or ≥ 20 mm below the mouth |
| `released_and_still_1s` | for the last ≥ 1 s no robot/tool contact with the cap (> 5 mN), nothing attached, it moves ≤ 2 mm and stays off |
| `physics_integrity` | the cap dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Unseated → off → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(54000 + seed)`): the bottle's place (± 15 / 30 mm). Hidden: the pull-off force U(40, 60) N.

## 10. Assets and licences
The kitchen, the counter, the bottle, its holder and the cap are authored by the scene (this repository, CC-BY-4.0);
the station is the platform's; the HDRI is NVIDIA's. The Franka Panda is the robot of the platform.

## 11. Risks
The crimp is a breakable joint (the hidden pull), not a deformed skirt; the cap weighs 12 g, not 3 g, and its flare's
collider is 2.5 mm thick, not 1 mm (a heavier cap and a thicker flare keep the solver from letting a thin tine through
it); the cap's 21 crimp teeth are
visual (its flare a ring of 24 convex sectors). A printed vacuum cup does not seal on the cap (marked not sealable).
