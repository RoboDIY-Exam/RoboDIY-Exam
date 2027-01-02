# Fit the cylinder barrel

| Field | Value |
|---|---|
| Setting | Industrial service bench with two fixed Franka Panda arms |
| Simulation | Isaac Sim 5.1, PhysX CPU dynamics at 240 Hz |
| Printing | Three prints shared across both stations. The reference makes three tool changes. |
| Author | Yunbei Zhang |

A design mounted at both stations costs two prints. Returning to stock fingers is a change without a print.

## Scenario

Refit the cylinder barrel over the ringed piston and prove a full return stroke.

Two split iron rings surround the piston. Each gap must fit over its own locating pin.
The finned barrel rests on a separate cradle. Studs guide its flange onto the stand.
The lever moves the piston across the cylinder ports. The indicator marks the proof load
by resisting the lever near the top of the stroke.

## Mechanisms and contact

The stand has a fixed base. The piston and lever share a vertical slide with gravity return.
Each groove has a rotating hub with drag and three overlapping arcs on radial spring slides.
The arcs in a ring can slide past each other. The indicator button has its own spring slide.
These are the declared joints. The barrel moves freely. The pins, rings, bore, ports, studs,
lever and button make physical contact. Oily parts do not seal.

## What varies

The stand and cradle move and the starting gap angles change. Each pin angle and spring load
is hidden. A covered pin stops its ring early. A registered gap allows more travel. The
indicator setting is hidden too. The stripes show rest and first contact. The wrist feels
increasing resistance as the lever presses the button.

## Acceptance

1. Each exposed ring must register independently. Both gaps must then align together.
2. All six arcs must be compressed at once.
3. Entry starts above the upper ring with compression maintained and both holes over the studs.
   The upper ring must clear the taper before the skirt passes the lower ring's centre.
   Both rings must stay aligned and captured. All four flange corners must seat.
4. The lever must carry both rings across the ports and back while the barrel is held down.
   The lever must load the button. Finish with the piston at rest and the assembly released,
   seated and still for the last second.

The work order gives the operating limits. Scoring allows 0.04 mm on fit and travel,
0.15° on angles and 0.001 N on damage and proof loads. The independent ring check allows
0.001 mm on the open split. Timing allows 0.0001 s on the last second. [Work order](instruction.md)

## Risks and limitations

Stock fingers have limited access to individual rings and limited span around the fins.
Excess load can crack a ring, burr a groove, bend the top fin, buckle the hollow grip or
permanently set the indicator spring. Jaw opening, resistance and uneven entry give warnings.
The wrist measures the combined reaction at one arm. Opposing pushes can cancel there.
The force guard can overshoot, miss a load on the other arm or stop on tracking lag with
a low force reading. Neither reading gives the local fin load. A joint limit can send the
hand the long way round during a turn. The reply reports that detour after the move.

The arcs approximate a flexible ring. Damage is permanent in the result even though rigid
parts do not visibly deform.

## Assets and licences

The procedural bench, engine and stand are CC-BY-4.0. The Frankas and NVIDIA SimReady props
use their platform licences. The warehouse HDRI and concrete textures are from Poly Haven
(CC0). The walls use platform textures.
