# Pin the extended table

| Field | Value |
|---|---|
| Setting / robot | Industrial: maintenance bay, steel fitter's bench; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 table hook `table_hook`, right arm); 1 tool change |
| Hidden property | how hard the extension's spring pulls it in (30–50 N at the stop mark) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and two-arm bench of the relay task (bench top z = 0.80; right arm at y = −0.32, left at +0.32,
each with its own tool station). Between the arms the steel table of a band saw (200 × 160 × 60 mm, static, a 9.5 mm
square pin hole 70 mm in front of its middle and 35 mm toward +y) at (0.53, 0.00) ± 12 mm; rails along both sides of
its top whose lips cover the extension's edges by 3 mm, 0.5 mm above it. The extension plate (a rigid body, 180 × 120
× 8 mm, 0.6 kg, μ 0.1 oiled with "min" combine) rides on two 1 mm runners on the table, 5 mm behind its middle; a
handle slot 5 × 40 mm through it, 12 mm from its front edge; a 9.5 mm square hole that lines up with the table's when
it is 100 mm out; a red stop mark. The pin (a rigid body, 40 g: a shaft 8 mm across and 40 mm long with a 1 mm lead-in
at its tip, a head 16 × 6 mm) stands in a holder (40 × 40 × 30 mm, a 10 mm square hole to the bench) at (0.37, 0.26) ±
10 mm.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the extension's slide, a D6 joint world → plate along x
from 0 (in) to 105 mm out (−x), every other axis locked, with a linear spring drive toward 0 of stiffness = the hidden
force at 100 mm (U(30, 50) N) / 0.1 m, damping 30 N s/m. The pin holds the extension out by contact alone.

## 2. Goal sentence
"Pull the saw table's extension out to its stop mark and lock it there with its pin."

## 3. Design intent
A two-hand job from the workshop: something sprung has to be held where it is while it is locked there. Let go, the
extension springs back, so one arm must hold it out against an unknown spring while the other lines the pin up and
puts it down through both holes. The extension's only handle is a slot narrower than a fingertip, and it is oiled, so
the holding arm needs a printed hook; the pin itself is a plain stock-finger part.

## 4. Why the stock gripper fails
The slot is 5 mm wide: a fingertip's corner tilted 45° reaches about 2.5 mm into it and rides out under the spring's
pull; the closed tips pressed on the oiled plate drag it at most 0.1 × the press, well under the spring; nothing of the
plate sticks out between the rails' lips. With the extension in, the table's hole is under the plate, and the pin
stands on it. `controls/stock_only.py` (right arm: press and drag, corner in the slot at ±45°, the jaws round the front
edge; left arm: the pin set down over the table's hole): the extension stays in. A hook 6 mm thick
(`controls/wrong_tool.py`, `thick_hook`) does not go down the slot.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode, both arms together (60 s each).
Reference: right arm T00 → `table_hook` (rigid PA12 flange tool: a 10 × 10 mm shaft down to z 40, a taper, a flat blade
3.5 mm thick and 30 mm wide from z 46 to 56; TCP (0, 0, 56) = the middle of the blade's tip); left arm T00 throughout.
One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `extension_out` | out ≥ 96 mm (the stop mark at 100, less the pin's play), in the last row |
| `pin_in` | its axis ≤ 3 mm from the table hole's, its head within 2 mm of the plate's top, tilt < 10°, in the last row |
| `released_and_still_1s` | both for the last ≥ 1 s, no robot/tool contact with the plate or the pin, both still |
| `nothing_dropped` | no pin–floor contact > 0.5 N |
| `physics_integrity` | the plate and the pin dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Extension out (90 mm) → pin in → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(77000 + seed)`): the table's place (± 12 mm each way), the pin holder's place
(± 10 mm); hidden: the spring's pull at the stop mark, U(30, 50) N.

## 10. Assets and licences
The saw table, its extension, the rails, the pin and its holder are authored by the scene (this repository, CC-BY-4.0);
the bay, the bench and the stations are those of the relay task (SimReady shelving, totes and drums from the image;
Poly Haven warehouse HDRI, CC0). The Franka Panda arms are the robots of the platform.

## 11. Risks
The extension is guided by its joint (its rails' lips are 0.5 mm above it); the pin holds it by contact against up to
50 N (rigid in simulation); the two hands work about 100 mm apart in x while the pin goes in.
