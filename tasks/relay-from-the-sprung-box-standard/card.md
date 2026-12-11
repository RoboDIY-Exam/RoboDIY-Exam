# Relay from the sprung box

| Field | Value |
|---|---|
| Setting / robot | Industrial: maintenance bay, steel fitter's bench; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 lid lifter `lid_lifter`, right arm); 1 tool change |
| Hidden property | how hard the lid's spring pulls it shut (1.0–1.6 N m at 75°) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and two-arm bench of the punch-pin task (bench top z = 0.80; right arm at y = −0.32, left at
+0.32, each with its own tool station). Between the arms, a static steel box (160 × 220 × 50 mm, walls and floor 4 mm)
at (0.50, 0.00) ± 15 mm; a spare relay (20 × 20 × 28 mm, 40 g, a free rigid body) on its floor at box-local
(−30, +65) ± 8 mm. The lid (151 × 211 × 6 mm, 0.25 kg, a rigid body) closes flush inside the walls with 0.5 mm all
round; a pry notch 4 mm wide and 12 mm deep is cut into the front wall's top at box-local y = −80 mm. A parts tray
(90 × 90 × 20 mm, static) at (0.36, 0.25) ± 10 mm in front of the left arm. Tool stations at (−0.05, ∓0.92).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the lid's hinge, a revolute joint world → lid about y
at the back wall's top inner edge (0 to 100°; opening lifts the front), with an angular spring drive toward 0 (the
closed stop) of stiffness = the hidden closing torque at 75° (U(1.0, 1.6) N m) / 75°, damping 0.002 N m per deg/s.
The lid's collisions with the box are filtered (the hinge guides it).

## 2. Goal sentence
"Take the spare relay out of the steel box into the tray, and leave the box closed."

## 3. Design intent
A real two-arm job: the lid is sprung shut from any angle, so one arm must keep it open while the other reaches in
(no tool both holds the lid and grips the relay); a flush lid whose only access is a narrow pry notch, so the holding
arm needs a thin printed lifter with a foot under the edge; the spring's pull is felt while holding; and the box is
left closed, so the lid has to be let down, not dropped (a lifter pulled out at 76° lets it slam, which still closes
it; the reference lowers it).

## 4. Why the stock gripper fails
Nothing of the lid sticks out and it sits 0.5 mm from the walls; the notch is 4 mm wide, and a 9 mm fingertip's 90°
corner reaches at most 2 mm into it, while the lid's underside is 6 mm down. `controls/stock_only.py` (right arm: the
closed tips pressed into the notch and swept, then tilted 40°; left arm: the jaws closed on the lid's front edge and
lifted): the lid stays shut. One arm alone with a lifter cannot hold the lid and take the relay. A lifter 5 mm wide
(`controls/wrong_tool.py`, `wide_lifter`) does not enter the notch.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode, both arms together (60 s each).
Reference: right arm T00 → `lid_lifter` (rigid PA12 flange tool: a 10 × 10 mm stem, a short taper, a blade 2 × 2 mm
from z 24 to 50 ending in a foot along +x, 7 mm long and 1.5 mm tall; TCP (6.5, 0, 48.5) = the foot's top face near its
tip); left arm T00 throughout. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `relay_in_tray` | its middle ≤ 30 mm from the tray's centre, its bottom within 5 mm of the tray's floor, tilt < 20°, in the last row |
| `lid_closed` | open < 3°, in the last row |
| `released_and_still_1s` | both hold for the last ≥ 1 s, no robot/tool contact with the relay or the lid, the relay still |
| `nothing_dropped` | no relay–floor contact > 0.5 N |
| `physics_integrity` | the lid and the relay dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Lid open (45°) → relay out of the box → relay in the tray → lid closed again → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(67000 + seed)`): the box's place (± 15 mm each way), the relay's place on its floor
(± 8 mm), the tray's place (± 10 mm); hidden: the spring's closing torque at 75°, U(1.0, 1.6) N m.

## 10. Assets and licences
The box, its lid, the relay and the tray are authored by the scene (this repository, CC-BY-4.0); the bay, the bench and
the stations are those of the punch-pin task (SimReady shelving, totes and drums from the image; Poly Haven warehouse
HDRI, CC0). The Franka Panda arms are the robots of the platform.

## 11. Risks
The lid is guided by its hinge only (its collisions with the box are filtered); the foot carries the lid on a 2 × 1.5 mm
section (rigid in simulation); the two hands work about 100 mm apart in y and 100 mm apart in height.
