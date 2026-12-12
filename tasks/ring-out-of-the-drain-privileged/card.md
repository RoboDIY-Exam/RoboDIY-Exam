# Ring out of the drain

| Field | Value |
|---|---|
| Setting / robot | Home: a bathroom vanity; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `ring_tweezers`); 1 tool change |
| Hidden property | how hard the hair holds the ring to the strainer (0.5–1.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A bathroom (vanity top z = 0.80). A white vessel basin on a short pedestal (static), its drain at (0.52, 0.10) ±
12/15 mm: a flat floor 140 mm across at z = 0.920, a wall rising at 45° to the rim (380 mm across, 120 mm up), and in
the middle of the floor the open drain, a pipe 40 mm across inside going 95 mm down to a strainer (top z = 0.829). On
the strainer, within 2 mm of the axis, a gold ring (a rigid body: a band 21 mm across, 17 mm inside, 4 mm wide, lying
flat; 8 g, μ 0.40). A ring dish (static, 90 mm across) at (0.42, −0.24) ± 12/15 mm. Real PhysX colliders: the vanity,
the basin's floor (24 sectors round the drain) and wall (4 × 32 pieces), the drain's pipe (24 sectors) and strainer,
the ring (12 sectors of its band), the dish's floor and rim. Hair holds the ring down (declared joint).

## 2. Goal sentence
"A ring fell down the washbasin's drain. Get it out and put it in the ring dish."

## 3. Design intent
Retrieving a small part from the bottom of a narrow, deep hole: the hand does not go in, the bowl keeps it above the
basin's floor and the fingertips reach far short, so thin tweezers long enough to reach 90 mm down the drain have to
pinch the ring's band between the band and the pipe's wall, pull it free of the hair, bring it out and drop it in the
dish.

## 4. Why the stock gripper fails
The hand (63 × 200 mm) does not go into the 40 mm drain and the fingertips reach 47 mm below it: lowered over the
drain until the hand meets the basin's floor, they stop about 40 mm above the ring and close on nothing
(`controls/stock_only.py`). Tweezers 70 mm shorter (`controls/wrong_tool.py`, `short_tweezers`) are stopped by the
basin's floor before they reach the ring.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `ring_tweezers`
(PA12 finger pair: two blades 6 × 3 mm reaching 155 mm below the finger joints, a pad 6 mm tall at each tip; opened to
25 mm they go down the drain either side of the ring; TCP = between the pads). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `ring_in_the_dish` | at the end its middle within 40 mm of the dish's centre, resting on its floor, below its rim |
| `never_dropped` | it never touches the vanity (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the ring dynamic with gravity at the end; only the declared hair's joint on it |

## 8. Stages
Ring out of the drain (its lowest point above the drain's top) → in the dish → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(109000 + seed)`): the basin's place (± 12 mm, ± 15 mm), the ring's place on the
strainer (± 2 mm) and its turn, the dish's place (± 12 mm, ± 15 mm). Hidden: the hair's hold U(0.5, 1.5) N.

## 10. Assets and licences
The basin, its drain, the ring and the dish are authored by the scene (this repository, CC-BY-4.0); the bathroom is
authored by the scene too (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The hair is a fixed joint with a break force: it lets go all at once. The ring is twelve flat sectors, so its outside
is a 12-sided polygon; the tweezers' pads pinch it across two of its flats or corners.
