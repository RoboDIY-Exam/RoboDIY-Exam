# Centre a pump cover in a four-jaw chuck

| Field | Value |
|---|---|
| Setting | Industrial metrology bench with one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX CPU dynamics at 240 Hz |
| Print allowance | Up to two designs |
| Author | Yunbei Zhang |

## The bench

A machinist must centre the finished bore of a thin aluminium pump cover for a facing cut. The bore can be eccentric to the rough casting. Four independent jaws carry spring pads with visible load scales. Four buttons on the rear face seat against the faceplate. Four on the front face meet the keepers. The four rear gaps show whether the cover stays seated.

The hand spindle has a guard. The index holes have steel bushings, felt wipers and thin end caps. The jaw cups have guide leaves and dust shields. The indicator has a brass lift eye and a ruby contact tip. A fixed camera shows the dial and the index together.

## Declared mechanisms

The chuck has a fixed-base bearing with detents, four frictional screw joints, screw-driven feeds and guided spring pads. Separate linkages magnify pad compression onto the witness scales. The cover is a free rigid body under gravity. Contact with the pads, faceplate and keepers carries it.

The indicator has a fixed-base pivot, two stops, an over-centre spring, a spring plunger and a dial drive. The dial magnifies plunger motion and stops at the ends of its travel. The scene declares the chuck and indicator joints. The tools transmit force through contact.

## Variation and damage

The fixture location, initial screw orientations, casting land angles, bore offset and dial zero vary. Each index bushing and jaw cup has its own working depth. The camera shows the spindle marks, indicator and pad scales. The wrist sensor reports the combined load on the hand.

Excess load can tear a wiper, dish a cap or shield, fold the fork, spread a guide leaf, dent a skirt land or bend the stylus. Each limit applies to one element in its stated load direction. The model assumes material service limits and latches damage while the collision shapes stay rigid. A damaged index hole, eye or jaw cup shows a red stripe. The event time marks the end of the first overload window for that element.

## Work order and grading

| Stage | Acceptance |
|---|---|
| Initial sweep | One full turn on the measuring stop with continuous bore contact before a jaw change. |
| Opposing jaws adjusted | At least one pair shifts the cover. Each advance follows relief of the opposite jaw. The four rear gaps stay in tolerance throughout. |
| Runout certified | After the last change, a full indicated turn meets the runout limit with all pads in their green bands. |
| Done | The indicator is parked clear, the spindle is home and the pads remain in band. The cover is still and the robot releases the work and fixture for the final hold. |

The operator's work order gives the tolerances and damage loads. Grading uses measured spindle travel, dial readings, spring loads, contact forces and final fixture state. A centred master and known eccentric settings were used to check the dial against seating and bore-shape errors. The reference program and controls are in the private package.

## Assets and licences

The task geometry and materials are procedural. The room uses the platform's wall paint, NVIDIA warehouse HDRI and SimReady shelving, totes and drums under their bundled licences. The Franka and station use the platform assets. Task content is CC BY 4.0 and code is Apache 2.0.
