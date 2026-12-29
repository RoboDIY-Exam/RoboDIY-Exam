# Service the camera mount

| Field | Value |
|---|---|
| Setting | Two Franka arms at the maintenance bench |
| Simulator | Isaac Sim 5.1, PhysX |
| Print budget | Four prints shared by the arms |
| Author | Yunbei Zhang |

## Scenario

A camera on a foam cradle needs a focusing screen, a replacement lens and a shutter test. The well contains a mirror, a tabbed screen, two spring tongues and a captive keeper. The old lens has a cork pad and the old screen has a case. The screen faces, mirror, release plunger, keeper, installation bayonet and shutter switch can suffer permanent damage.

## Physics and declared mechanisms

The lenses, screens, plunger, tongue slides, keeper and shutter button are dynamic bodies with gravity. The two screen tabs, support rails, mirror and holder have contact geometry. The robot handles the parts by physical contact.

The declared joints under `/World/Cell/Mech/` model the original bayonet, its sprung release plunger, the two bail slides, the keeper, the replacement bayonet and the shutter. The original bayonet releases at 58° of its 60° turn. The keeper models a captive spring-wire cam fastener. Its axial and angular motion couple through a cam track, and the latched keeper retains both slides. Strain windows on the camera shoulder show load on the optics, release plunger and keeper cup, and flex in the keeper wire. A fixed camera faces these windows from the far side of the shoulder. The installation joint engages at the seated, registered pose and locks at its notch. The shutter spring has two stiffnesses. Its force is continuous at the change of slope. Amber indicates the first pressure band at the switch travel. Green indicates a completed test.

## Evaluation

The service stages are the old lens on its pad, old screen in its case, fresh screen flat, frame secured with the keeper latched and tooling clear, replacement lens locked, shutter tested, and the intact final assembly. A damaged part may still move and later stages may still count. The episode records when each protected part first overloads.

## Variation and assets

Body and tray positions, starting lens orientation, spring settings, bayonet resistances, keeper track and shutter pressure points vary by seed. The camera fixtures and workpieces are authored geometry (CC-BY-4.0). The cell includes the maintenance bench, two robot stations, SimReady shelving and totes, the Poly Haven CC0 warehouse sky and the platform Frankas.
