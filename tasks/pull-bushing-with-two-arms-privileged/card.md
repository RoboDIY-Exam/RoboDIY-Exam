# Pull the bushing with two arms

| Field | Value |
|---|---|
| Setting | Maintenance bay with two Franka Panda arms and a steel bench |
| Simulator | Isaac Sim 5.1 with PhysX 5 CPU dynamics |
| Author | Yunbei Zhang |

## Scenario

A bronze oil bushing sits flush in a loose aluminium hub. Its outer edge is buried in the blind bore. The hub has a dark jacket, a green sight window, a bright rolled seal and a silver cover over the oil galleries. The blue parts tray has a thin insert. Both arms start with stock fingers and have their own print stations. The arms share three prints, at 60 s each, within a 245 s episode.

## What can be seen or felt

The bushing length and the hub and tray poses vary. The press fit holds harder than the hub weighs. Its release force is hidden. The wrist feels axial load and the cameras show whether the hub rocks. Inside the bushing, a solid shoulder and fragile oil passages change the bore profile. The depth, directions and backing level are hidden. Changes in jaw travel reveal changes in width.

The jacket and the porous bronze liner have separate, hidden load ratings. A film on the jacket turns amber before the jacket dents. A film on the bushing rim turns violet before the liner cracks. Opposed jaw loads can cancel at the wrist. The film can change and the part can break in a single jaw stroke, before the next camera view. The films retain their colour. A red mark records permanent damage.

## Success conditions

| Part or stage | Requirement |
|---|---|
| Extraction | The fit releases. The centre of the originally seated end clears the hub face by 1 mm along its axis. |
| Hub | Its underside centre never rises more than 3 mm above the bench. It finishes within that distance of bench height and within 5° of upright. |
| Tray | For the final 1 s the bushing stands inside the walls, either end up, within 15° of vertical. Its lower end centre is within 3 mm of the tray floor. |
| Release and rest | Both parts stay clear of the arms and tools during the hold. Each moves at most 1 cm/s and turns at most 0.1 rad/s. Touch counts at 0.5 N, or at the bushing's own weight on the bushing if lower. Any suction attachment is released. |
| Floor | Neither part bears on the room floor with more than 0.5 N. |
| Intact surfaces | Stay within each part's jacket and liner ratings. The sight window cracks above 36 N. An axial press above 16 N flattens the rolled seal and above 18 N buckles the gallery cover. Outward pull above 10 N tears an unsupported lip. The tray insert creases above 12 N from the bushing. |

The stages are bushing out of the hub, bushing in the tray, then done.

## Physical model

Both workpieces are rigid bodies under gravity. The only declared workpiece joint models the press fit. It releases under sustained axial tension for 0.1 s with the lower rim clear of the seat. The bore walls carry side loads and the seat carries compression. The bushing has increased rotational inertia for stability.

The strain films model peak-strain indicators. Contact loads on each material add across the touching fingers and rigid links. Loads on the sight window and rolled seal also count on the jacket. The tray responds to the net push from the bushing. The rolled seal, gallery cover and unsupported lips respond to the axial component in the damaging direction. A brief spike leaves the material intact. After an overload the witness stays red and the bodies retain their shape.

## Assets and licences

Task geometry is CC-BY-4.0. The bay uses SimReady shelving, totes and drums, the Poly Haven warehouse HDRI (CC0) and the platform's two Franka Panda arms.
