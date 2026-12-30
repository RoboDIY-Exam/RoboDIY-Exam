# Server node repair

| Field | Value |
|---|---|
| Setting | ESD service bench in a warehouse bay |
| Robot | Fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1 with PhysX contacts and gravity |
| Tool station | Stock fingers and up to five prints |
| Author | Yunbei Zhang |

## Scenario

A blue network cable shares a row of jacks with three neighbours. Its latch sits on top of the boot. The jack forms part of the cover interlock. The cover sits in a shallow steel rim. It has two captive fasteners and a paper label.

Under the cover, four memory sticks run along y and are spaced across x. A red mark identifies the failed stick. The green replacement stands in a separate holder. At each end of the failed stick’s slot is a sprung release lever. The jumper sits in a narrow lane between the heatsink and capacitors. Its header has three pins along y, numbered from the port end. The red bin is for the failed stick.

## Declared mechanisms

The assembly uses the following joints under `/World/Cell/Mech/` (`DECLARED_JOINTS`). The tools load the parts through contact. The mechanism switches follow measured loads and poses.

- **JackHold.** The jack resists withdrawal. Pressure on the latch lowers its holding force. The plug clicks when seated squarely with the latch free. The jack floor and the wall immediately below the ports share a load sensor.
- **Screw0 and Screw1.** Each captive spindle has thread friction, a seated stop and a spring-mounted insert. The crossed bezel has compliant tabs. Either pair of openings can feel seated, but only one drives the spindle. The spindle index shows motion, including elastic motion at the seat.
- **CoverClamp.** The cover releases when the plug clears the interlock and both spindles have loosened a full turn. It clamps again on a seated cover with both screws back near their seats and both inserts intact.
- **LeverAHinge, LeverBHinge, StickLock and StickEject.** Both levers must reach their release angle together. The failed stick rises and the levers swing onto their open stops. The stops carry the load from the tool in the last 5° of hinge travel.
- **StickInsert and StickLatch.** The service socket has a lengthwise-indexed contact carrier. Its moulded web enters a real notch in either card. A misregistered replacement bears directly on the web and stands high. The replacement feels spring resistance near the bottom of the slot. When it seats upright and square, the levers close and the stick stays latched. It fits either way along the slot.
- **PinGrip.** The cap holds on the starting pins until the applied force releases it. The header base supports the cap on either end face.

## Loads and visible warnings

Each fastener has two optical strain windows on the rim, visible in its close-up camera. The −x window monitors the bezel and the other monitors the insert. Either turns amber at 6.6° of elastic twist. Sustained twist above 12° tears the tabs or strips the insert and leaves a permanent red witness. An off-centre press can load the bezel even when wrist yaw stays fixed. The fastener and its strain windows are service-fixture adaptations. Their yield values are design settings.

The blue plug can pivot on the jack edge. Its load on the jack floor can exceed the force measured at the wrist. A wide lamp beside the row shows the highest warning reached. It turns amber at 27.5 N and stays red after a sustained overload above 50 N. The live warning also stops guarded hand moves. The stop reports the measured jack load and rearms once the load falls, even while the lamp remembers amber. A sustained push above 40 N on either memory lever also fails the repair. Loads from both jaws on the same lever add. At 30° open or more the local ejector stop has an 8 N limit. The web has a 7 N limit on its net contact load from the replacement. Three board windows warn at 55% of these fixture ratings and turn permanently red on failure. A fractured stop loses its over-centre return and allows the lever to fold past the stop to the housing. It cannot catch the replacement. When the indexing tongue shears away its bearing surface is lost. The replacement may drop farther or even latch, and the permanent red witness fails inspection. The loads come from collider contacts and the three-sample median at 30 Hz.

## Stages and final inspection

The stages are cable unplugged, cover off, failed stick released, failed stick in the bin, new stick latched, jumper on pins 2–3, cover screwed down, cable plugged in and final inspection. A later stage may count as soon as the preceding state holds. The service tolerances and order are in the work instruction.

Inspection checks the plug’s axial travel and latch, the cover’s travel and seated pose, and the screws’ accumulated travel along the threads. It checks the failed stick’s centre against the bin opening and rim, the latched replacement at its lower midpoint, and the jumper at the centre of the face resting on the header. The supported final assembly must remain still and released, with the vacuum off. A dropped service part, a failed fastener or an overload fails inspection. The record also verifies dynamic bodies, gravity and declared joints.

## Variation and sensing

Fixture positions, the blue port, the failed slot, the jumper header, the label and the orientation of the screw openings vary. The working drive pair and thread hand can differ on the two screws. The carrier registration varies along the rails. The seated board shows it and the web is visible in the empty socket. The friction, jack grip, lever spring and release angle, insertion resistance and jumper grip are hidden. Cameras show the parts, their indicators and their movement. The wrist senses contact force and torque. The privileged view reports measured geometry and states. While the cover screens the failed board or an ejector tab, its position is marked occluded. The carrier index is absent from observations in both modes.

## Assets and licences

The node and service fixtures are authored in `scene.py` under CC-BY-4.0. The cell uses the platform’s Franka Panda, NVIDIA SimReady warehouse assets under the Isaac Sim additional software and materials terms, and Poly Haven concrete and warehouse lighting under CC0.
