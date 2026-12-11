# Swap the worn keycap

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD service bench in a warehouse bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `key_cup`); 1 tool change |
| Hidden property | how hard the stem holds the worn keycap (2.5–4.5 N); how hard the new keycap must be pressed on (4–8 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench of the CPU task (worktop z = 0.78). A mechanical keyboard (static: an aluminium case 112 × 300 × 18 mm,
five rows of fifteen keys at 19.05 mm) at (0.52, 0.02) ± 12 mm, turned ± 4°. Keycaps 18 mm square at the foot, 14 mm
at the top, 8 mm tall: 1 mm apart at their feet, 5 mm at their tops. One key, chosen by the seed among the three middle
rows and the middle six columns, is worn (its top shiny, lighter grey): its keycap (a rigid body, 5 g) sits on its
switch's housing, held by the stem. The new keycap stands on a pad at (0.42, −0.20) ± 10 mm, turned up to 30° from the
keyboard; a bin (70 × 60 × 45 mm) at (0.62, −0.20) ± 10 mm. Real PhysX colliders: the case, the worn key's switch
housing and the eight keycaps round it (static frusta), the pad, the bin, the two keycaps (solid frusta); the other
keycaps are visual.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the stem's grip (`/Mech/StemGrip`), a fixed joint
world → worn keycap at its pose, PhysX breakForce = the hidden hold U(2.5, 4.5) N, breakTorque = the hold × 12 mm; the
click (`/Mech/Click`), a fixed joint world → new keycap at the seat, disabled at the start and enabled once by the
runtime hook when the new keycap sits on the switch between its neighbours (its middle within 1.6 mm of the seat's
axis, its foot within 0.4 mm of the seat, turned within 3°) and its push on the switch (its vertical contact impulse
per physics step) exceeds the hidden press-on force U(4, 8) N for 6 steps in a row (25 ms); enabled, the joint
centres it on the seat, as the stem would.

## 2. Goal sentence
"Pull the worn keycap off the keyboard into the bin, then press the new keycap on in its place, its legend the right
way round."

## 3. Design intent
A routine repair with nothing to grip: a keycap among its neighbours shows only its top. It must be pulled straight up
(a sideways pull levers on the stem) with a grip stronger than the stem's, and the new one must go down a well 1 mm
wider than itself, turned to within a few degrees (a corner turned 5° no longer fits), then be pressed on, firmly
but without leaning on the other keys.

## 4. Why the stock gripper fails
The fingertips are 9 mm thick; the gaps round the worn keycap are 5 mm at the top and 1 mm at the foot. Opened round
it and lowered, the fingers stop on the neighbouring keycaps; closed, they hold nothing; closed and pressed onto the
worn keycap's top, they only push it down (`controls/stock_only.py`). A wider suction cup, 18 mm across, made to hold harder
(`controls/wrong_tool.py`, `wide_cup`), overhangs the keycap's 14 mm top and finds no seal.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `key_cup`
(TPU95A flange tool: a stem 8 mm across down to a suction cup 13 mm across, its lip 110 mm below the hand; it holds
about 8.0 N; TCP = the lip's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `worn_keycap_in_bin` | at the end the worn keycap lies in the bin |
| `new_keycap_on` | at the end the new keycap has clicked on, its middle within 0.6 mm of the seat's axis, its foot within 0.4 mm of the seat, turned ≤ 3° from the keyboard |
| `other_keys_spared` | the robot and its tool never push on the keyboard (case or other keys) harder than 15 N |
| `released_1s` | for the last ≥ 1 s no contact of the robot or its tool with either keycap, nothing attached |
| `nothing_dropped` | neither keycap ever below the bench's top |
| `physics_integrity` | both keycaps dynamic with gravity at the end; every joint on them declared; no suction joint left on |

## 8. Stages
Worn keycap off (its foot 3 mm above the seat) → in the bin → new keycap on → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(98000 + seed)`): the keyboard's place (± 10 mm in x, ± 12 mm in y) and turn (± 4°), the
worn key (row 1–3, column 5–10), the pad's and the bin's places (± 10 mm), the new keycap's turn on its pad (± 30° from
the keyboard). Hidden: the stem's hold U(2.5, 4.5) N and the press-on force U(4, 8) N.

## 10. Assets and licences
The keyboard and the keycaps, the pad and the bin are authored by the scene (this repository, CC-BY-4.0); the bench
and the bay are those of the CPU task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the
robot of the platform.

## 11. Risks
The stem's cross and the keycap's socket are not modelled: the keycap is a solid frustum resting on the housing,
guided only by its neighbours, and the stem's grip and the click are declared joints. The legend is a visual mark: a
keycap turned 90° fits the well but fails `new_keycap_on`. The press-on force is read from the keycap's contact with
the switch, so a press through the other keys does not count.
