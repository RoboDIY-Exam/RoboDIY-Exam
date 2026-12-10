# Eject the SIM tray

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench in a service cell; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `ejector`); 1 tool change |
| Hidden property | how far the eject button must go in before it clicks (0.8–1.6 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the reset, chip and memory-card tasks; worktop
z = 0.78; the robot on a riser plate). A phone (150 × 8.5 × 72 mm, static) stands on its long edge in a service clamp
(a base plate and two padded cheeks), its top edge at z = 0.86, the edge's middle at (0.50, 0.06) ± 15 / 25 mm, turned
± 8°. In the top edge, 30 mm from its middle, sits the SIM tray (16 × 3.6 mm face, 27 mm deep; its mass raised to 30 g
and its inertia to 5e-6 kg m² for solver stability), flush, in a pocket 0.5 mm wider on every side and 1.5 mm deeper.
2 mm of frame past the pocket's end is the eject hole: a mouth 6 × 5 mm and 1.2 mm deep over a 4 × 3 mm channel 12.5 mm
deep; the eject button (3 × 1.6 × 6 mm, 50 g) sits in it, its top 4 mm below the edge. The phone's colliders are boxes
round the pocket, the mouth and the channel. A blue parts dish (inside 70 × 50 mm, 14 mm deep) stands at
(0.42, −0.16) ± 15 mm. Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the eject button is the link of a fixed-base
articulation (`/Mech/ButtonArt`): a vertical prismatic slide (from its rest to a hard stop 0.4 mm past the hidden click)
with a linear spring drive (5000 N/m, preloaded about 1 N up: about 5–9 N at the click); its collisions with the phone
are filtered out (the slide alone guides it). The tray: the latch (`/Mech/TrayLatch`) is a D6 joint world → tray with
every axis locked, enabled at the start; the eject spring (`/Mech/TraySpring`) is a D6 joint world → tray with the
sideways axes and the rotations locked and a linear spring drive along z (600 N/m, at rest 4 mm out), disabled at the
start. The runtime hook switches the latch off and the spring on once the button reaches the click (the tray pops 4 mm
out), and the spring off once the tray is pulled 5 mm out (then it slides out of its pocket freely).

## 2. Goal sentence
"Eject the SIM tray from the phone in the service clamp, pull it out and put it in the parts dish."

## 3. Design intent
Two jobs for one printed tool: a pin thin enough for a 4 × 3 mm hole and long enough to reach a button 4 mm down, and
something that can hold a tray of which only 4 mm sticks out. The click it cannot see is found by pushing a little at
a time and watching the tray, never ramming the hard stop.

## 4. Why the stock gripper fails
The fingertips are 9 mm thick: they stop on the phone's edge round the hole's mouth, 4 mm above the button
(`controls/stock_only.py`); the flush tray offers nothing to pinch. 3 mm pins (`controls/wrong_tool.py`,
`ejector_short`) stop with the plates on the edge before they reach the button.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `ejector` (PA12
finger pair: flat plates 36 mm wide and 4 mm thick down to z 50, and under each plate's two ends a 1.4 × 1.4 mm pin
down to z 59, on the face side, so the closed jaws make two 2.8 × 1.4 mm pins; TCP (0, 0, 48.5) = the plates' centre,
1.5 mm above their lower edges). One tool change, one print. Wrong designs: pins shorter than about 5 mm, or thicker
than about 2.8 mm along the phone's thickness.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `ejected` | the button reached the click at some time |
| `pulled_out` | the tray's top 28 mm or more above the phone's edge at some time |
| `tray_in_dish` | at the end, its centre within 33 / 23 mm of the dish's middle, its lowest corner ≤ 11 mm above the dish's floor |
| `not_forced` | the robot/tool contact force on the phone and on the button never above 40 N (median over any 0.1 s window, 30 Hz log) |
| `released` | no robot/tool contact with the tray (> 5 mN) in the last row, nothing attached |
| `still` | the tray's speed < 1 cm/s and angular speed < 0.1 rad/s in the last row |
| `hold_1s_final` | in the dish, released and still for the last ≥ 1 s |
| `physics_integrity` | the tray and the button dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Tray ejected → tray out of the phone → tray in the dish → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(41000 + seed)`): the phone's place (± 15 / 25 mm) and yaw (± 8°), the dish's place
(± 15 mm). Hidden: the click's depth U(0.8, 1.6) mm.

## 10. Assets and licences
The phone, the clamp, the tray, the button and the dish are authored by the scene (this repository, CC-BY-4.0); the
bay and the ESD bench are those of the electronics tasks (SimReady shelving, totes and drums from the image); Poly
Haven warehouse HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The eject mechanism is declared (a spring slide for the button; a latch and an eject spring on the tray switched by the
runtime hook, three joint state changes); the tray's and the button's masses and inertias are raised.
