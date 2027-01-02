# Set the stops of a knee brace

| Field | Value |
|---|---|
| Setting | Hospital orthotics bench, two fixed-base Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz with TGS |
| DIY | Open set, up to two prints |
| Hidden properties | Jig spring sense and strength, play in each pointer, keeper and clip height on each dog |
| Author | Yunbei Zhang |

## Scenario

Set the brace for a 20° to 80° demonstration arc and prove both stops under load. The thigh upright is clamped to the bench. A spring loads the swinging upright. A coloured needle at each end shows the torque where the sector bears on a stop. The orange index on the upright reads against the long scale. The clear guards have solid collision surfaces.

## Mechanism

The bench, track, keeper, guide ridges, guards and meter cases are fixed. Eleven moving parts have gravity and declared joints under `/World/Cell/Mech/`.

- The lower upright swings on a sprung hinge. The yellow drive rib sits on a second hinge with a spring leaf. The rib can deflect ahead of the upright.
- Each locking dog slides and turns on a coaxial joint. The teeth, shoulder, keeper and guide ridges use real collisions. A joint limit represents the spindle clip. Each pointer pivots on its dog. Its pull bar rocks on a cross pin. A concealed spring takes up pointer play when the dog lifts and centres the pointer again as the dog seats.
- The common cover has a hinged crossbar and two ramped shoes. An over-centre spring represents the catch. Reopening changes the spring direction. A shallow dog can change teeth under a shoe.
- Two sprung meter needles follow the contact torque at the stops. They can lag during a quick sweep. Each dial also has an amber warning lamp driven by the load between its dog and guide ridge. It lights at just over half the guide limit and stays lit briefly when the load falls.

## Fitting and damage

The sector must first be unloaded during the fitting. The two dogs must seat in the requested notches. With the cover latched, extension and flexion must each hold the specified torque, followed by a loaded return to extension. A lost seat or an opened cover invalidates that test. Both arms must release the fixture and the brace must settle.

The drive rib and rocking bars can crush under a squeeze. The shoulder and clip resist lift. A guide tongue can break under vertical, sideways or combined load against its ridge. The inner flag and its coloured bands show the position and depth of the dog. Either arm can load the open cover and its hinge lugs. Both the orange catch and its backing are fragile. The instruction gives the acceptance and damage limits.

Damage is an engineering model for moulded polymer parts. Loads come from net normal contact impulses, with opposing jaw loads counted separately. The cover measurement follows the crossbar as it turns. Grading records the time of the first damaging load and of the peak for each part. Damage persists through release. Fracture debris is not simulated.

## Variations and stages

The jig position varies. The spring can pull toward either end, and the pull changes with angle. Pointer play varies independently on the two dogs. Each dog also has two independent lift limits. These are concealed by the cartridge borders. Flag travel, wrist reaction, needle deflection and measured jaw opening are available to the operator.

Sector clear → both dogs seated → covered load test → done. The private package contains the reference program, printed designs and controls.

## Assets and licences

Procedural bench, clinic, instruments and brace geometry (CC BY 4.0), platform Franka assets and tool stations, and Poly Haven empty warehouse lighting (CC0).
