# Jumper onto the clear pins

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD service bench in a warehouse bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `jumper_tweezers`); 1 tool change |
| Hidden property | how hard the jumper cap grips the pins (1.0–2.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and warehouse bay of the CPU task (worktop z = 0.78). A motherboard (static, its top at z = 0.792) around
(0.48, 0.02) ± 12 / 15 mm. A 3-pin header (static base 2.5 × 7.5 × 2.5 mm; its pins, 2.54 mm apart along y and 6 mm
above the base, visual) at (0.58, −0.03) ± 16 mm, in an 11 mm lane between a VRM heatsink (+x, 25 mm tall) and five
capacitors (−x, 8 mm across, 12 mm tall). A jumper cap (a rigid body: 2.5 × 5.0 × 6.0 mm, 2 g, μ 0.45) on pins 1–2,
gripping them (a declared fixed joint, breakForce U(1.0, 2.5) N hidden). Real PhysX colliders: the bench, the board,
the heatsink, the capacitors, the header's base, the cap (one box).

## 2. Goal sentence
"Clear the CMOS: move the jumper cap from pins 1-2 of the header to pins 2-3."

## 3. Design intent
A small, precise move in a crowded place: the cap has to come straight up off its pins, over their tops, along by one
pitch (2.54 mm) and straight down within half a millimetre, while the parts round it leave an 11 mm lane that the
stock fingertips (9 mm thick each) do not fit. The tool has to be thin enough for the lane and stiff enough to pull
the cap off the pins.

## 4. Why the stock gripper fails
Opened round the cap, the stock fingertips stop on the heatsink and the capacitors, far above it
(`controls/stock_only.py`). Tweezers with 4 mm blades (`controls/wrong_tool.py`, `thick_tweezers`) are 13 mm across
opened round the cap, wider than the lane: they stop the same way.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `jumper_tweezers`
(PA12 finger pair: two blades 4 × 1.5 mm reaching 60 mm below the finger joints; TCP = between the blades, 3 mm above
their tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `off_the_pins` | at some point its bottom ≥ 6.5 mm above the base (clear of the pins' tops) |
| `on_pins_2_3` | at the end its middle within 0.5 mm of pins 2–3's middle, its bottom within 0.5 mm of the base, turned ≤ 10° from the header's line, tilted ≤ 5° |
| `never_dropped` | it never touches the bench (> 0.02 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 0.3 mm |
| `physics_integrity` | the cap dynamic with gravity at the end; only the declared grip joint on it |

## 8. Stages
Cap off the pins → on pins 2–3 → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(119000 + seed)`): the board's place (± 12 / 15 mm) and the header's place on it (± 4 /
6 mm more). Hidden: the cap's grip U(1.0, 2.5) N.

## 10. Assets and licences
The board, its parts, the header and the cap are authored by the scene (this repository, CC-BY-4.0); the bench and the
bay are those of the CPU task (Poly Haven HDRI and textures, CC0; SimReady props). The Franka Panda is the robot of the
platform.

## 11. Risks
The pins are drawn but have no colliders (they are inside the cap): seating is judged by the cap's pose on the base,
within 0.5 mm, and only after it has been lifted clear of the pins' tops, as a real cap must be.
