# GPU out of the slot

| Field | Value |
|---|---|
| Setting / robot | Electronics: maintenance bay, ESD service bench; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 latch pusher `latch_pusher`, left arm); 1 tool change |
| Hidden property | how hard the slot grips the graphics card once its latch is pressed (12–20 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay of the two-arm tasks with an ESD service bench (bench top z = 0.80; right arm at y = −0.32, left at
+0.32, each with its own tool station). Between the arms an opened PC lies on its side, its motherboard up: a static
tray 330 × 270 mm whose board is 22 mm above the bench (components visual). In its first PCIe slot (two static walls
round a 2 mm groove, 11 mm tall, and its floor) stands a graphics card (a free rigid body, 0.8 kg, μ 0.5): a board
240 × 1.6 mm, 112 mm tall from the bottom of its gold-finger tab (85 mm long, 10 mm tall; 8 mm in the slot), a cooler
shroud 233 × 34 mm on its −y side, a bracket at its −x end. Its middle at (0.50, 0.00) ± 12 mm. In the next slot a
static capture card (110 × 20 mm, down to the board) 7 mm from the graphics card's back over its first 110 mm. The
slot's latch: a static tab in that gap (6 × 5 mm, 93–99 mm from the bracket end, its top 15 mm above the board). An
anti-static mat (320 × 300 × 3 mm, static) at (0.42, −0.36) ± 10 mm. Tool stations at (−0.05, ∓0.92).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- the slot's hold: a fixed joint world → card with break force and torque 1e4 N; while the robots or their tools push
  on the latch with at least 3 N (their contacts on it over the last 1/30 s) the scene's runtime hook sets the break
  force to the hidden grip, U(12, 20) N, and back to 1e4 N when the latch is let go, until the card has come loose
  (1.5 mm up). Every change is logged in the audit.

## 2. Goal sentence
"Take the graphics card out of its slot and lay it on the anti-static mat."

## 3. Design intent
A real two-hand job from the PC repair bench: a graphics card comes out of its slot only while the slot's retention
latch is held, and in a full machine the latch sits in the narrow gap between the card and the next one. One hand holds
the latch while the other pulls the card. The gap is 7 mm and the latch 100 mm down it, so the holding arm needs a thin
printed pusher; the pulling hand grips the card's top edge just past the next card's end, so the pusher has to reach
the latch from 80 mm along the gap, keeping the left hand clear of the right one. The grip of the slot is felt, not
reported.

## 4. Why the stock gripper fails
The latch is in a 7 mm gap, 100 mm below the cards' top edges: the stock fingertips (about 9 mm thick, 26 mm wide)
stop on the cards' edges, and nothing reaches the latch from the gap's open end without going into the gap. Without
the latch the slot holds the card with 1e4 N and the fingers slip. `controls/stock_only.py` (left arm: closed
fingertips down over the gap; right arm: the card gripped and pulled 20 mm): the card stays in its slot. A pusher 9 mm
thick (`controls/wrong_tool.py`, `fat_pusher`) does not go down the gap. One arm alone cannot hold the latch and pull
the card.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode, both arms together (60 s each).
Reference: left arm T00 → `latch_pusher` (rigid PA12 flange tool, 4 mm thick throughout: a 10 mm shank down to z 160
and, at its foot, a toe 8 mm tall running 85 mm along the tool's x; TCP (80, 0, 160) = the middle of the toe's end, on
its underside); right arm T00 throughout. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `card_on_mat` | its middle within 150 mm (x) and 140 mm (y) of the mat's middle, at most 70 mm above the mat, in the last row |
| `released_and_still_1s` | on the mat for the last ≥ 1 s, no robot/tool contact with the card, the card still |
| `nothing_dropped` | no card–bench or card–floor contact > 0.5 N |
| `physics_integrity` | the card dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Latch pressed → card loose (1.5 mm up) → card out (40 mm up) → card on the mat → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(83000 + seed)`): the card's place, with the PC, its slots, the capture card and the
latch (± 12 mm in x and y); the mat's place (± 10 mm); hidden: the slot's grip, U(12, 20) N.

## 10. Assets and licences
The PC, its cards, the latch and the mat are authored by the scene (this repository, CC-BY-4.0); the bay and the
stations are those of the two-arm tasks (SimReady shelving, totes and drums from the image; Poly Haven warehouse HDRI,
CC0). The Franka Panda arms are the robots of the platform.

## 11. Risks
The slot's release is a break force switched by the scene's runtime hook on the latch's contact force (declared;
logged in the audit). The pusher works with 1.5 mm on each side in the gap; the two hands are about 80 mm apart in x
while the latch is held. Once released the card stands on the mat on its gold fingers and bracket and tips over by
itself; where it lands within the mat varies a little.
