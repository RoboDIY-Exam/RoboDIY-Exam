# Balance a surgical microscope

| Field | Value |
|---|---|
| Setting | Hospital biomedical workshop |
| Robot | Two fixed-base Franka Pandas with separate tool stations |
| Simulator | Isaac Sim 5.1, PhysX CPU dynamics at 240 Hz |
| Difficulty | Hard |
| DIY | Up to two prints across both arms, shared 900 s budget |
| Author | Yunbei Zhang |

## Scenario and goal

A hospital technician must balance a microscope after fitting a camera adapter. Its hidden ballast affects the tilt of the real moving mass under gravity. A horizontal release tests balance along the housing. At 60° the offset across the housing also matters. The pointer, slide indices, and witnesses for the brake and pin are visible. The fixed-base arms reach the assembly from opposite sides.

The handling journal can carry load in either direction. The adjustment shafts, pin eye and brake tab are recessed.

## Declared mechanisms

The bench mount, tilt bearing, two nested slides, two captive shafts, transport pin and brake use the joints under `/World/Cell/Microscope/Joints/`. The seven moving bodies are dynamic under gravity. The rotor, saddle, head and two screws have a combined mass of 0.92 kg.

- The bearing has viscous drag and spring-buffered rests. A sliding brake tab controls the pad. Gravity acts on the adapter's seeded centre of mass.
- Each recessed shaft turns through physical contact. A capped drive represents thread drag. A geared transmission moves the corresponding slide from the measured shaft rotation. Feed sense and socket clocking vary independently. The shaft faces are marked.
- Each insert has a brass entrance sleeve and flange above the steel drive flats. At 55% of the sleeve proof torque a switch stops a guarded move and the arm backs off along its approach. The switch rearms after unloading and the amber indicator stays visible. A torn tongue or a set thrust ring arrests the transmission. Excess torque at a travel stop strips the feed nut. The contact model resolves loads on the brass and steel separately.
- The pin slide models a detent and a groove that binds under side load. A torsional spring represents bush deflection while the pin is seated. Its restoring moment determines the transverse bush reaction. The eye's brass root carries the outward pull. Overload leaves the eye unserviceable even if it still moves.
- When the pin clears, a spring guide returns to a hidden index. The pin joint's travel limit represents the guide face and the inner bore. Once the pilot enters, it carries the guide. A folded guide blocks seating. The dial and pin carry visible service marks.

## Acceptance

Withdraw the pin under support. After the final supported adjustment, the head must pass both free-release tests. Engage the return guide, seat the pin at horizontal and leave the brake open with both arms clear. Any permanent damage fails inspection. The instruction gives the service limits and test tolerances.

## Variation and assets

The bench position, adapter ballast, guide index, initial shaft angles, floor depths and feed senses vary. Both observation modes keep the ballast, guide index, floor depths and feed senses internal. The wrist measures the combined contact wrench. In the slides camera, a tripped sleeve indicator shows an amber patch beside the affected guard.

The instrument and workshop geometry are authored for this task under CC-BY-4.0. The platform supplies the Frankas, stations, hospital HDRI and room assets.
