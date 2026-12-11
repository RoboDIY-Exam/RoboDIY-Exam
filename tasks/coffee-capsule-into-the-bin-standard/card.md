# Coffee capsule into the bin

| Field | Value |
|---|---|
| Setting / robot | Kitchen: home kitchen counter; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A suction cup `capsule_cup`); 2 tool changes |
| Hidden property | how hard the used capsule sticks in the brew chamber (3–6 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen and counter of the egg task (counter top z = 0.80; robot at the origin on a riser; tool station at
(−0.02, −0.60)). A capsule coffee machine (160 × 120 × 240 mm, static) at (0.55, 0.08) ± 12/20 mm. Its brew chamber,
20 mm in front of the machine's middle, is a counterbore 38 mm across and 1.5 mm deep over a bore 33 mm across (static
rings). The lever (a rigid body, 0.25 kg: a bar 150 × 60 × 30 mm and a handle 30 × 40 × 8 mm sticking out of its front
end) lies 0.5 mm above the machine's top over the chamber. The used capsule (a rigid body, 12 g, μ 0.4): a rim 37.4 mm
across and 1.5 mm thick flush in the counterbore, a conical body 30 to 24 mm across and 28 mm long. A capsule bin
(110 × 110 mm, walls 60 mm) at (0.36, −0.24) ± 10 mm.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- the lever's hinge: a revolute joint world → lever about y along its back bottom edge, 0 to 105°, with an angular
  damping drive (0.002 N m per deg/s): past about 79° its weight keeps it open, short of that it falls shut slowly;
- the capsule's stick: a D6 joint world → capsule, rotations locked, x and y left to the chamber, z limited to 0..10
  mm down (the counterbore carries its weight: only a pull up loads the joint), breaking at its weight plus the hidden
  stick, U(3, 6) N.

## 2. Goal sentence
"Take the used capsule out of the coffee machine into the capsule bin, and close the machine's lever."

## 3. Design intent
A daily kitchen chore with three parts: the lever is opened and closed round its hinge by its handle (the stock fingers
do this), but the used capsule lies flush in its chamber with a flat foil lid: there is no edge, no gap a fingertip
fits (0.3 mm round the rim) and nothing to pinch. A printed suction cup on the foil lifts it out against its stick.
Two tool changes, one print.

## 4. Why the stock gripper fails
Nothing of the capsule sticks out above the machine's top and its rim is 0.3 mm from the counterbore: the open jaws
close on nothing, and the fingertips pressed on the foil and dragged across it cannot lift it (its stick joint only
gives to a pull up). `controls/stock_only.py` (the lever opened, the jaws closed round the rim, the tips dragged across
the foil flat and tilted 40°, the lever closed): the capsule stays in. A cup 46 mm across (`controls/wrong_tool.py`,
`big_cup`), wider than the capsule, rests on the machine's top round it and takes nothing.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `capsule_cup`
(TPU95A flange tool: a 30 × 40 mm mount pad, a stem 12 mm across, a suction cup whose lip is 24 mm across at z 34–40;
TCP (0, 0, 40) = the lip's centre; holding force 27 N) → T00. Two tool changes, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `capsule_in_bin` | its middle within 50 mm of the bin's middle in x and in y, 2 mm below to 45 mm above the bin's floor, in the last row |
| `lever_closed` | open < 3°, in the last row |
| `released_and_still_1s` | both for the last ≥ 1 s, no robot/tool contact with the capsule or the lever, the capsule still |
| `nothing_dropped` | no capsule–counter or capsule–floor contact > 0.5 N |
| `physics_integrity` | the capsule and the lever dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Lever open (80°) → capsule out (20 mm up) → capsule in the bin → lever closed again → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(75000 + seed)`): the machine's place (± 12 mm in x, ± 20 mm in y), the bin's place
(± 10 mm); hidden: the capsule's stick, U(3, 6) N.

## 10. Assets and licences
The machine, its lever, the capsule and the bin are authored by the scene (this repository, CC-BY-4.0); the kitchen and
the counter are those of the egg task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The lever's weight balances it at about 79°: let go between 79° and 105° it falls open, short of that it falls shut;
the capsule's stick is a breakable joint loaded only by a pull up (a suction attach jerk can break it early: harmless,
the cup holds it then).
