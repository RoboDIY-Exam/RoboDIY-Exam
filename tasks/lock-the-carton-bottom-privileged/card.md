# Lock the bottom of a carton

| Field | Value |
|---|---|
| Setting | Industrial packing bench with two fixed Franka Pandas |
| Simulator | Isaac Sim 5.1 with PhysX rigid-body contact and gravity |
| Tool budget | Two prints shared between the stations, 60 s per print |
| Episode | Four stages, 840 simulated seconds |
| Hidden property | Dust-flap springback |
| Author | Yunbei Zhang |

## The part

A frame holds the sleeve by its walls. The slotted flap, two diagonal dust flaps and T-shaped tongue hang over an open bay. The sleeve and the stand for the boxed spare part move between episodes. The two dust edges sag by different amounts when released. The outside face can lie flush with only one shoulder engaged. The wrist senses pressing force. Dots on the inside mark the two local tests.

## Inspection

Lines on the end walls mark the closed level. Above the box, a lamp on each clamp records the first lasting loss of overlap (amber), seat (blue) or corner height (red). A press at the test force clears the lamp once that corner is back in place.

A separate strip on each clamp shines bright pink at 4.4 N of sideways load on its pinned dust cut. It stays dim pink when the load eases. These two gauges feed the force stop on both arms. Even vertical tool travel can pull sideways on the trapped board. The indicators exert no force.

## Declared mechanisms and materials

Four limited revolute joints model the wall scores. The first fold leaves a permanent set. Each dust score has a different rest angle. Two revolute joints connect the shoulders to the tongue. Two prismatic joints connect the slot lips to the receiving flap. All eight joints are under `/World/Cell/Scores/`. Contact between the board faces carries the free box.

The board has a 1.2 mm contact gauge. The tear ratings apply to 0.7 mm unreinforced stock. A sustained transverse load on a caught shoulder releases its joint. A sideways load on a pinned dust cut reduces the torque at that score. These are local approximations to tearing. The panels remain rigid. Printing and tool changes are platform services.

The frame and packaging are authored geometry. The workstations and warehouse setting reuse the two-arm maintenance bench. The platform supplies the Frankas and NVIDIA SimReady props. The warehouse HDRI is from Poly Haven (CC0).
