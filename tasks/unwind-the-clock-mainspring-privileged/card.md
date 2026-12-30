# Unwind the mainspring of a clock

| Field | Value |
|---|---|
| Setting / robot | Clock repair bench with two fixed-base Franka Pandas |
| Simulator | Isaac Sim 5.1, CPU PhysX, 240 Hz |
| DIY | Open set, two prints and two tool changes |
| Hidden property | Initial wind, free rest angle and winding-shoulder depth |
| Author | Yunbei Zhang |

## 1. Scenario

A face-down movement sits in a fixed stand. The train holds the barrel. A recessed repair extension turns the arbor. Its brass pilot and steel drive land meet at a shear pin. End thrust bears on the pivot. The blue wheel index and the marks beside the click tail show rotation, seating and clearance. The wrist feels the load transmitted through the tool.

The declared fixed-base articulation has a plate fixed to the stand and independent revolute bearings for the arbor and click. The winding spring goes slack at free rest. The click pivot has a return spring and a lift stop. The click, teeth, winding extension, guard and tools make physical contact. A sheared pilot or broken lip falls out of view and loses contact. A dented pivot increases bearing drag. An amber lamp on the guard lights at 10 N of measured end thrust and goes dark when pressure falls below that level. The lamp has no collision surface. Printing and mounting use the platform’s station service.

## 2. Goal sentence

Let down the clock mainspring under restraint and prove that the arbor has run down.

## 3. Design intent

The square and the click share the spring load. The brass pilot, pivot end, click spring and tooth lips can suffer permanent damage. The marks show wheel motion and click lift. The load history distinguishes a restrained let-down from a wheel that ran free.

## 4. Stock gripper

The guard limits access at the winding square and the click tail.

## 5. Tool design

The solver chooses the designs. Both arms draw on the same print budget.

## 6. Reference solution

The private package contains the program, designs and controls.

## 7. Success predicates

| Predicate | Evidence |
|---|---|
| Load taken | The square bears against unwind and the unloaded click rises under a light pull. |
| Restrained let-down | The clear wheel turns back a full tooth under continuous support. |
| Seated transfer | A backed tooth receives the load. The click stays seated while the square is free, including on approach. |
| Free proof | After a loaded transfer and a supported backward movement, the clear wheel stays within the allowed arc when free. |
| Rundown and release | After proof the click is seated, the spring is down, the parts are still and the arms are clear. |
| Damage | The pilot torque, axial end thrust, tail force at the stop and tangential tooth-tip force stay within their material limits. |
| Physics integrity | The arbor and click remain dynamic on their working hinges. |

## 8. Stages

Load taken → restrained let-down → seated transfer → done.

## 9. What varies between seeds

The stand position and square orientation vary. Both modes hide the initial wind, free rest angle and shoulder depth. Contact with the shoulder gives an axial wrist reaction.

## 10. Assets and licences

The stand, movement and bench use authored geometry. The arms and stations come from the platform. The image supplies the Poly Haven empty warehouse HDRI (CC0). Task content is CC-BY-4.0.

## 11. Risks

The material limits are assumptions for this movement. The fracture model removes the failed contact face. The click spring set remains a permanent grading failure. The simulator omits loose fragments and distributed plastic deformation. Clearance uses each mounted tool’s oriented bounding box. The arms can touch as their wrists turn.
