# Pressure cooker lid: sieve cap, blocked vent and sealing ring

| Field | Value |
|---|---|
| Setting | Kitchen counter |
| Robot | Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1 with PhysX contacts and gravity |
| Equipment | Stock fingers and the tool-station printer |
| Author | Yunbei Zhang |

## Scenario

An upside-down lid sits in a stand. A perforated cap covers the vent. Below the inlet, a one-way flap hides a wedged pea. A blue clamp plate overlaps a worn sealing ring. Its nut stays captive inside the collar. A new ring, a mat, a waste bin and a drip tray are nearby.

The repair clears the vent and replaces the seal. The plate, nut and cap go back on the same lid. Camera views show exposed features. The wrist senses force and moment.

## Declared mechanisms

- **Cap clip and detent.** A breakable joint resists upward pull. On refitting, the detent holds the cap above its seat until it clicks. A loose cap can engage again.
- **Vent flap and pea.** A sprung hinge lets the leaf swing to one side. A breakable joint holds the pea until it releases into the tray.
- **Plate and nut.** A revolute joint supplies thread friction and the initial seat stop. A clamp holds the plate while the thread is engaged. On refit the dished washer acts as a spring, with a backing stop beyond its crush limit. The nut has no axial travel.
- **Rings.** A breakable joint represents the worn ring sticking in its groove. Six springs support the new ring until its underside reaches the seat with upper-face contact around the groove. The springs can engage again if the ring comes out.

## Material and sensing limits

A sideways load anywhere on the cap can dent its skirt. A squeeze on the plate collar can leave it oval. Vertical loads on the lip or flap can buckle the lip or kink the spindle. A sideways load can bend the red valve. The copper washer can flatten. Uneven insertion or a concentrated load can tear the new ring at its notch, even when the wrist reads a modest force. Sector load still counts after seating. Contact with other workpieces can load a ring sector or the valve, even at rest.

These effects use physical contacts or measured washer travel. A damaged surface shows a permanent mark. The rings move as rigid bodies. The springs represent local compliance. The collar has a rigid contact surface around the folded wall. The silicone and collar keep their collision shapes after visible damage so the remaining service stages are possible.

## Success and progress

The pea must be in the tray and the worn ring in the bin. The new ring must be aligned, snapped home and flat. The nut must have released and caught again. The cap must have come off and clicked back on. The material limits apply throughout. A floor strike above the stated load fails the repair. The completed assembly must be still and released, with the arm and tool clear. Parts remain dynamic under gravity, with only the declared joints. The task instruction gives the acceptance tolerances and damage limits.

Progress counts cap off, pea in tray, plate off, worn ring in bin, new ring laid in, ring pressed flat, plate and nut refitted, then cap clicked on. The final progress stage requires those stages in order and a successful repair.

## Variation

Fixture positions, lid orientation, ring orientation and nut flats vary. The inlet orientation and the opening side of the flap vary independently. Clip forces, thread friction and engagement, ring forces, pea depth and wedging force are hidden. Changes in motion and wrist load reveal when a part yields or releases.

## Assets and licences

Yunbei Zhang authored the kitchen, fixtures and workpieces. The RoboDojo Franka comes from the platform image under Apache-2.0. The indoor sky uses NVIDIA Isaac Sim's additional software and materials terms.
