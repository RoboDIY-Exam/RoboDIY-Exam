# Bearing housing service

Yunbei Zhang

A Franka Panda services a covered bearing housing on an industrial bench in Isaac Sim 5.1. The robot has its stock fingers and a print station. The episode allows four prints in 1000 simulated seconds. Each print costs 60 s.

## Assembly

Two captive slotted screws hold the steel cover in a close recess. A paper label can interrupt a vacuum seal. A narrow gap on one side of the cover shows where its lip may bind. The stamped cap around each slot opening sits above a narrower steel drive and a thin bottom closure. The depth varies independently between screws. The step shows in depth images and the floor can be felt axially. Each screw's thread hand and running torque are hidden. Play in the slot and at the seat can leave the wrist unloaded just before a damaging turn. Head rotation is visible. The wrist reports torque between moves.

A shielded 6204 bearing sits in a tray pocket. Recessed bronze lands mark the backing of its thin bore sleeve. The outer ring has two pairs of scallops with similar outlines and different depths. A brass oil tube projects above the housing shoulder. The tube, deeper scallops and sleeve backing vary independently in direction. Colour, depth and contact reveal them. The press resistance and shoulder depth also vary.

## Declared mechanisms

Four spring-loaded radial shoes on prismatic joints provide the press fit. Each screw turns on a revolute joint with friction and a seat stop. A fixed clamp releases when both screws are backed out and holds again when both return with the cover seated. The robot can hold the cover with its vacuum attachment. The bearing moves under contact, friction and gravity.

## Service limits

| Part | Permanent damage |
|---|---|
| Seal carrier | One screw leads the other by more than 360° between seat and release. |
| Brass insert | Turning torque from the robot exceeds 2.4 N·m about the screw in either direction. |
| Stamped screw cap | Torque on either cap above 0.30 N·m about its screw axis rolls the mouth over. |
| Slot floor | Downward robot load above 22 N dishes the bottom closure. |
| Free cover lip | Tilt exceeds 3° under an upward housing load above 12 N while the robot pushes down with more than 0.5 N or holds the cover by vacuum. |
| Oil tube | Downward load exceeds 30 N. |
| Bore sleeve | Combined radial load on its unsupported wall exceeds 6 N. |
| Bearing races | Axial load exceeds 40 N at radii under 16 mm, including load through a cover held by vacuum or touched by the robot at 0.5 N or more. |
| Wave washer | Downward load on the shoulder washer exceeds 75 N. |

Loads and angles for damage and floor contact are measured at 30 Hz. A limit counts if most readings in any 0.1 s are above it, even with a dip in between. Damage persists in the record. The parts keep their original visible shapes.

## Completion

Both screws must first be at least 720° out. The bearing enters with its lower face centre below the mouth and its centre within 1 mm of the bore axis. Either face can lead. At the seat its lower face centre must be within 0.3 mm of the shoulder, its centre within 0.5 mm of the axis and its tilt within 0.5°.

The cover then returns to within 0.4 mm of its seat and within 1 mm of the housing axis. Tilt must be within 1° and slot alignment within 5.5° in either half-turn orientation. Both screws must return to within 30° of their seats and the clamp must hold. Assembly distances and angles are judged to tenths of a millimetre or degree. During the final 1 s both parts must stay assembled, below 0.01 m/s and 0.10 rad/s, with suction released and each hand or tool contact below 0.5 N.

Floor load above 0.5 N on either part is a drop. The bearing centre must always stay strictly above the level 20 mm below the bench. Both parts remain dynamic under gravity, with only declared joints and all suction released at the end.

## Assets and licences

The bench, fixture, housing, screws, cover, bearing, tray and arbor press use original geometry. Platform assets include ambientCG Metal029 (CC0), the RoboDojo brick texture and Franka (Apache-2.0), and NVIDIA Skies and SimReady workshop props under the NVIDIA Isaac Sim additional software and materials terms.
