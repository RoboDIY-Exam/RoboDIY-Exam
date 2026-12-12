# Toast out of the toaster

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a kitchen counter; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `toast_tongs`); 1 tool change |
| Hidden property | how hard the toaster's guard wires hold the slice (0.8–2.0 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the carafe task (counter top z = 0.80). A two-slot toaster (static: 280 × 170 × 190 mm, its top at z =
0.990) at (0.52, 0.10) ± 12/15 mm; its slots run along x, 35 mm either side of its middle, each 130 mm long, 28 mm
wide and 120 mm deep. In the −y slot, on the rack, a slice of toast (a rigid body: 110 × 12 × 100 mm, 25 g, μ 0.6), ±
8 mm along the slot, its top 20 mm below the toaster's top. A plate (static, 260 mm across) at (0.40, −0.24) ±
12/15 mm. Real PhysX colliders: the counter; the toaster's top round the slots, each slot's walls, ends and rack; the
slice; the plate's floor and rim. The guard wires hold the slice (declared joint).

## 2. Goal sentence
"The toast did not pop up: get the slice out of the toaster and put it on the plate."

## 3. Design intent
Reaching into a narrow slot beside a thin part: the gaps either side of the slice are narrower than a fingertip and
the slice is longer than the fingers open, so thin tongs have to go down the slot either side of it, pinch it near its
top, pull it free of the guard wires and set it down on the plate.

## 4. Why the stock gripper fails
The gaps either side of the slice are 8 mm and a fingertip is 9 mm thick; across its length the slice (110 mm) is
wider than the fingers open (80 mm): lowered over the slot they stop on the toaster's top and close on nothing
(`controls/stock_only.py`). Tongs with blades 6 mm thick (`controls/wrong_tool.py`, `thick_tongs`) are wider than the
slot when opened round the slice.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `toast_tongs`
(PA12 finger pair: two blades 20 × 2.5 mm reaching 81 mm below the finger joints; opened to 18 mm they go down the slot
either side of the slice, 2.5 mm clear of its walls; TCP = between the blades, 6 mm above their tips). One tool change,
one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `slice_on_the_plate` | at the end out of the toaster, its middle within 100 mm of the plate's centre, its lowest point ≤ 3 mm above the plate, touching it |
| `never_dropped` | it never touches the counter (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the slice dynamic with gravity at the end; only the declared guard wires' joint on it |

## 8. Stages
Slice out of the toaster (its lowest point above the toaster's top) → on the plate → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(110000 + seed)`): the toaster's place (± 12 mm, ± 15 mm), the slice's place along its
slot (± 8 mm), the plate's place (± 12 mm, ± 15 mm). Hidden: the guard wires' hold U(0.8, 2.0) N.

## 10. Assets and licences
The toaster, the slice and the plate are authored by the scene (this repository, CC-BY-4.0); the kitchen is that of the
carafe task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The slice is a rigid box (toast does not crumble here); the guard wires are visual and their hold is a fixed joint with
a break force, so the slice comes free all at once.
