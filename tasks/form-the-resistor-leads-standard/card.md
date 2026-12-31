# Form the leads of a resistor

| Field | Value |
|---|---|
| Setting / robot | Electronics repair bench, two fixed-base Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz with TGS |
| DIY | Two prints shared between the arms |
| Hidden property | Elastic recovery of each lead |
| Author | Yunbei Zhang |

## 1. Scenario

Two numbered ceramic power resistors lie loose in a blue tray. Each has straight tin-plated copper leads.
The open nests have vertical graduations behind the leads. Each steel gauge has two slots with chamfered mouths.
The matching footprints on the green card have gold pads, fragile alumina lands and white stand-offs.
The tray, nests, gauges and card stay fixed to the bench.

**Declared mechanisms.** Each resistor is a free articulation. The joints under
`/World/Cell/R1/Wire*` and `/World/Cell/R2/Wire*` rotate about local y. A short elastic section at the seal
returns to straight. The remaining joints take a permanent set when pushed beyond their elastic travel.
The wire has a square collision envelope. Gravity and contact remain active. No fixture attaches to a part.

The seal load is the moment of external contact impulses on the entire lead about its root, including
friction. The gauge and land loads come from vertical contact impulses. The lands are rigid. A local
overload records permanent damage without separating the material.

The bench monitor interrupts hand, joint, jaw and wait commands on either arm when a seal or land
first reaches 55% of its rating. It also covers replanned paths. The reply identifies the site.
The interrupted drive holds its measured position. The other arm keeps its command. The monitor
rearms when the load falls below the warning level.

## 2. Goal sentence

Form, gauge and seat both ceramic resistors on their numbered footprints before soldering.

## 3. Design intent

The straight section at each seal needs support while the bend forms. The loaded and free shapes can differ.
The gauge can temporarily centre a tip that will miss its hole once the wire is free.

## 4. Why the stock gripper fails (measured)

The stock pads span the end seals. In the control run they could carry the blank but could not support
the roots in the confined space around the case. Both seal loads exceeded the limit.

## 5. Tool structure

The choice of designs, materials and allocation between arms is open.

## 6. Reference solution

The program, designs and controls are in the private reference package.

## 7. Success predicates

- Both blanks are first rested straight in their matching nests. The first blank must pass its gauge check and
  come clear before the second is nested.
- Each root has support during forming. Both legs point down with the leads unloaded in the nest.
- Both tips fit the matching gauge together under light pressure with the case level. The free tips
  still match the footprint after withdrawal. The tested bends hold through release.
- Both cases rest on the correct stand-offs with all four tips through the card. Both parts remain
  still and released for the final second. Neither touches the floor during the job.
- No seal or land suffers permanent damage. The `loads` camera shows amber for a warning and red for
  damage. The numbered rows show west and east seals in white frames and lands in gold frames.
- Bodies remain dynamic under gravity with only the declared lead joints. The work order and numerical
  tolerances are in the task instruction.

## 8. Stages

First blank in the nest → first pair formed → both pairs gauged → done.

## 9. What varies between seeds

Fixture positions, case lengths, hole spacings and the elastic recovery of each lead vary.
Camera positions stay fixed.

## 10. Assets and licences

Task geometry, materials and markings are procedural, CC-BY-4.0. The maintenance bay uses the platform's
SimReady shelving, totes and drums, CC0 floor textures, procedural wall paint and Poly Haven warehouse HDRI
(CC0). The platform supplies the Franka assets from RoboDojo (Apache-2.0).

## 11. Risks

The wrist measures the whole hand. A trapped wire can load a seal even with the hand still.
The pause cannot undo an impact or unload a trapped lead. The hinges omit out-of-plane yielding, strain hardening
and fatigue, though sideways forces and twist contribute to seal damage.
