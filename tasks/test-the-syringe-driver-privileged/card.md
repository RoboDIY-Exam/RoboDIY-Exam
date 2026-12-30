# Prepare and test a syringe driver

| Field | Value |
|---|---|
| Setting | Hospital biomedical workshop |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 at 240 Hz, TGS |
| DIY | Up to three prints |
| Hidden properties | Screw phase, guide shim, gauge return setting and forward/reverse switch travel |
| Author | Yunbei Zhang |

## Scenario

A syringe driver has returned from carriage repair. Its dry service syringe has a spring scale independent of the drive alarm. A pusher can load that spring even if its catches have missed the thumb plate. Reverse pickup tests whether the catches hold.

The flange ears have separate inspection windows. The collar witness shows whether the nut is seated. The dust wipers hide the guide throat. Travel of the external spring gauge measures the required lift from flush. Its rest setting varies independently. The gauge and collar have millimetre scales. The white catch tips and the pusher face are visible on either side of the pocket. The wrist feels the net load on the hand. Opposing pushes on the catches can cancel at the wrist.

## Declared mechanisms

Guides constrain the moving parts. The clamp and the two catches each have spring detents. The carriage slides along the drive axis. A translating toothed rack represents the lead screw. Its teeth transmit thrust through contact with the spring-loaded half-nut. The collar tongue bears on the guide lips by contact. The gauge button has a vertical spring slide.

The plunger seal has drag. The thumb plate pivots on the rod and the spring follower moves independently. Displacement of the follower sets the scale reading. A spring-return rocker commands a single jog or continuous travel. Two concealed snap-action plungers close independently at 1.5–11.5° and release 0.6° before closure on the return stroke. The green pilot beside the keys shows electrical contact in both directions, even with the motor inhibited. Each plunger bottoms against the paddle 1.6° past its contact point. Above 8 N of downward stop reaction the shared moulded acetal switch carrier cracks, exposes an orange fracture on the paddle and opens the common circuit permanently. The rocker can still move. During a forward stroke, 16 N of forward thrust through the teeth stops the drive and lights the lamp. Reverse clears the lamp and releases the inhibit.

Direct hand pressure above 18 N across the clear barrel panels crazes the polycarbonate. White stress marks stay on the wall. A downward hand load above 12 N at the gauge stop buckles the indicator stem. Its slide then holds the button down at an orange witness. A downward ledge load above 16 N cracks a flange ear. A closing load above 12 N on a crest rolls the nut tooth. A guide load above 7.5 N folds the tongue. Either a roll or a fold raises the nut's lower stop and leaves the collar proud. A total hand or tool load above 12 N across both catches breaks a return link. Its guide then holds one tip open. Damage uses median net contact reactions over 0.1 s. The rocker measures the vertical reaction at the physical stop. The two clear panels and the two catch tabs each contribute their loads separately.

## Acceptance

Acceptance covers barrel seating, mesh in the striped band, open-pocket entry and reverse pickup. The syringe scale supplies the independent readings at the alarm and after unloading. The work order gives the acceptance limits and final hold.

## Variation and assets

The driver, tray and initial carriage positions vary. The dust cover conceals the screw phase. The guide and gauge share the same shim. The physics audit checks the dynamic bodies, gravity and declared joints. The driver, syringe, tray and bench use procedural geometry. The Franka and tool station come from the platform. The empty warehouse HDRI is from Poly Haven (CC0).
