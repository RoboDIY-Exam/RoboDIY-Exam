# Bicycle hub: lock ring, worn sprockets and spacer

| Field | Value |
|---|---|
| Setting | Home workshop |
| Robot | Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 |
| Author | Yunbei Zhang |

## Scenario

A rear hub stands upright in a bench clamp. The largest sprockets stay on the wheel hub. A tray holds two new sprockets. A mat and a scrap bin stand beside the hub.

Change the two worn sprockets. Return the original spacer, lock ring and axle cap to the hub. The wide tooth in each sprocket must fit the wide groove. The grease-held spacer, moulded cap head, cap seal and damaged aluminium thread need care.

## Design intent and tools

Access around the axle is limited and the parts are oily. The operator can design and print tools at the station. The episode allows five prints at 60 s each and has a budget of 1,500 s.

## Declared mechanisms

- The lock ring turns on a friction joint. A fixed joint anchors the working thread. Metal chips on opposite thread flanks produce a local rise and extra drag under load. Excess travel into either chip strips the flank.
- A loose pilot supports the original ring when it returns to the damaged thread start. The rim drops at the open lead. Forcing the ring clockwise on the crest can ruin the start.
- Friction joints model the sliding fits of the sprockets and cap. A descending part can catch slightly above the nominal start of the fit and still stand high. The cap fit also limits rocking. Each fit releases when the part clears it.
- A grease joint holds the spacer until the tool exerts enough upward force. An uneven pull can crease the spacer before the grease yields.

The scene lists these joints in `DECLARED_JOINTS`. The parts remain dynamic under gravity. Contacts with the robot, hub, bench and bin are physical. The teeth have circular outer collision surfaces. The parts retain their rigid shapes after damage.

## Success and stages

The worn sprockets go in the bin. The new sprockets and the original spacer must sit flat at their specified heights, with the wide teeth aligned. The lock ring must be tight and the cap home. The instruction gives the seating tolerances and damage limits.

Both jaws contribute to a contact load. A squeeze can crack the moulded cap head even when the wrist feels little force. A hard or tilted press can damage the cap seal. The stages follow the physical stack. For the final second the parts must be released, still and in place.

## Scene variation

Fixture positions, part orientations, sliding forces and ring drag vary. The grease adhesion and the positions of both flank chips and the open lead are hidden. All three thread positions vary independently.

## Reference and assets

The maintainers keep the reference and controls in the private task files. The workshop and parts are original scene assets under CC-BY-4.0. The platform supplies the procedural wall and pegboard textures and the Franka Panda. NVIDIA supplies the indoor environment map.
