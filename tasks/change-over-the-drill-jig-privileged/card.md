# Drill jig changeover

Yunbei Zhang · Industrial tool room · Franka Panda · Isaac Sim 5.1 / PhysX 5 at 240 Hz

## The jig

A slip-renewable drill bushing guides a drill and can be replaced as it wears. A retaining dog or segment normally keeps the bushing from lifting out. This jig uses two ears and a segmented keeper under a flexible brush. A draw clamp secures the bushing and a ground shim. A separate locating pin sets the workpiece height.

The bolt is recessed, the bushing sits down a well and the shim and pin have little side clearance. The standard fingers cannot reach and engage the recessed head. The parts do not seal against vacuum.

The tooling plate stays fixed. The positions of the fixtures, stands and scrap bin vary. So do the bushing dimensions and angles, spring forces, slot width and recess depths. The clamp's thread hand and friction, the keeper passages and backing positions, and the pin guide’s lateral setting and counterbore depth are hidden. Head marks, ear marks, wrist resistance, changes in travel and the fixture lights are available in both modes.

## Acceptance

Progress follows the open clamp, the discarded bushing, the seated replacement with proof, the clamp locked on the seated replacement and shim, and the complete jig with its locating pin. The last closure must capture both parts with proof present. The completed assembly and scrap must remain still and free of the robot for the final second. Loss of a part or permanent damage rejects the job. The [job sheet](instruction.md) gives the tolerances, loads and episode limits.

## Protection and sensing

The spring lands model thin phosphor-bronze tabs on a common carrier. They yield elastically under an upward pull. The backing buttons provide rigid support with less play. The keeper and both bushings make physical contact. The brush is visual. White on the rim shows combined upward contact on the buttons. Blue records a supported upward load from the replacement alone while the clamp is open. The clamp could otherwise hold an unretained bushing in place.

The insert senses torque about the seated bolt axis. The keeper senses axial load from the bushings. Its two ratings protect the unsupported lands and the assembly as a whole. Either can turn the shared light red. The shim floor is a ground strip carried on spring flexures. Its gauge includes every body pressing on the strip. The white light there indicates load on the strip independently of pad friction.

Each strain light turns amber at 55% of the relevant rating. The lands can unload after amber. Shoe friction can mask their load at the wrist or trip the hand’s force guard early. Red records permanent damage. The red latch represents loss of serviceability and the geometry retains its shape after overload. The strain lights and proof switch are instrumentation specific to this fixture.

The low boss models a transversely adjustable locating cartridge with a thin alumina wear washer around its entry chamfer. The counterbore houses a keyed cartridge that carries the steel pilot bore, ceramic face and retaining shoe. The operator sets all three together along world x during fixture setup. They stay at that setting during service. A slit felt wiper covers the counterbore. The pin and tool touch the ceramic annulus directly. A pin bearing on one edge can chip the washer. The boss light reports a 12 N face rating with the same warning and sampling as the strip. The steel lead-in shields the inner side of the washer. Both opposing jaws pressing its face load it in the same direction. The wiper is visual.

## Declared mechanisms

| Joint under `/World/Cell/Mech` | Function |
|---|---|
| Clamp | Revolute bolt with thread friction and a one-sided seat. Either thread hand is possible. Axial thread travel is neglected. |
| Pad | Spring slide for the shim. With the clamp open the spring force is zero at the free stop and rises with compression. Closure holds the current compression. |
| BushShoe0 through BushShoe3 | Four radial spring slides bear on the replacement. |
| BushHold | The closed draw clamp grips the bushing in the bore at its current pose. Opening releases the grip. |
| Keeper | The unbacked lands slide axially against a preloaded spring. A stop supports them from below. The guide constrains sideways motion and the buttons stay fixed. |
| Plunger | A radial spring shoe retains the pin. |

All four workpieces are dynamic under gravity. The carrier contacts the ears directly. No joint connects it to a workpiece.

## Assets and licences
Own geometry (bench, plate, locator, bosses, clamp, draw bars, bolt, springs, stands, bin, parts, CNC machine, trolley, room)
authored in `scene.py`. From the platform image: ambientCG Metal009 (CC0); the platform's procedural `wall_paint.png`; the
RoboDojo Franka (Apache-2.0); NVIDIA Skies `ZetoCG_com_WarehouseInterior2b.hdr` and SimReady props
`industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and materials
terms).

