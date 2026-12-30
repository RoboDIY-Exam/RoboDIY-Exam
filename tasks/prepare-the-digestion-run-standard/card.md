# Digestion run: stir bar, sample tube and sealed lid

| Field | Value |
|---|---|
| Setting | Analytical chemistry lab |
| Robot and simulator | Franka Panda, Isaac Sim 5.1, PhysX 5 |
| Tool station | Stock fingers and up to five prints |
| Author | Yunbei Zhang |

## The job

Prepare a digestion vessel for its next run. At handover, the used stir bar belongs in the wash tray and the clean bar on the bore floor. The loose cap belongs in the green tray. The open tube hangs by its collar inside the sealed vessel. The operating instruction gives the work order, handling limits and placement tolerances.

## Parts and instruments

Two captive screws hold a recessed steel lid above a ceramic seal. Each screw has a hidden hand and cam profile. They share a friction setting. The wrist senses resistance and the two coloured pointers show the travel of the seal shoes. The replacement stir bar has a glass jacket. Its strain band has a repeater beside the seal dial. A squeeze between the jaws can load the glass even when the wrist reads zero.

The orange-capped tube sits under a transport retainer in the rack. The rack dial shows the spring travel. At the stand a yellow pointer shows tube pressure, a pink pointer shows the load on the cap lip and a blue lamp shows gas flow. The thread hand and bleed-port position vary. The lip can tear under tightening or under pressure at release.

A bronze guide and a blue keeper support the collar. Both have slotted lands and separate pointers. The keeper has a ramp and a flat bearing face. A level collar can still be resting on an edge. The green mark indicates proof of capture. Amber on a strain indicator warns of reversible load. Red records permanent damage.

## Declared mechanisms

- Each screw turns on a friction-loaded revolute joint with a seat stop. Its cam drives a seal shoe. The difference in shoe travel represents seal strain. A fixed joint represents the lid clamp, which releases when both screws back out and engages when they return with the lid seated. Screw axial travel is omitted.
- The glass is a rigid contact body. Direct pushes from the arm and each tool body add to the jacket load. A fracture latches its indicator. The broken jacket stays on the bar.
- The slotted transport retainer has a vertical spring joint representing three steel leaves. Collar contact moves the retainer. Excess travel leaves a permanent set.
- A friction-loaded revolute joint represents the cap thread. Gas escapes while the bleed port is open. Tightening compresses the lip. As the last thread runs out, gas thrust transfers to the lip. Its contact hull remains after a tear. The cap rests on the neck after release.
- The guide and keeper each have a spring-loaded vertical joint. The collar ears contact the actual lands. Excess travel leaves a permanent set in the direction of loading. A bent land continues to carry contact.
- Printing and mounting use the platform tool service. The platform represents suction with its declared suction joint.

## Assets

The task supplies the bench fixtures and workpieces. The platform supplies the RoboDojo Franka (Apache-2.0), NVIDIA Skies and visual SimReady lab props under the Isaac Sim additional software and materials terms.
