# Mount a tensile test coupon

| Field | Value |
|---|---|
| Setting | Materials laboratory |
| Robot | Two fixed-base Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5, 240 Hz |
| DIY | Open tool design, two prints shared between arms |
| Author | Yunbei Zhang |

## Scenario

Mount the coupon in the test frame, fit the extensometer and qualify the grip in a proof cycle.

The recessed rack holds a tabbed laminate. A horizontal proof frame has two pairs of wedge grips and a retracting tray. The extensometer has spring-loaded knives and return hooks. Its stand and the frame are visible from both arms.

## Mechanisms

The frame, coupon and gauge articulations are the declared joints. Contact carries the workpieces, draws the wedges onto the tabs and holds the knives against the waist.

- The red lever drives the grip cam through a fragile flexure and a viscous damper. The cam closes the wedge slides and withdraws the support. The top meter reads flexure twist. Amber starts at 2.5°. Above 5° the bonded ceramic strain element cracks.
- The gold feed drives a sprung travelling head. The green differential adjusts the wedge seats. The first draw and the load on a secondary bearing above 10 N can bend the coupon differently. Its signed pad offset and the size and direction of its trim response are hidden. The in-plane bend meter shows their effect.
- The coupon has an axial spring and separate pitch and in-plane rotation springs at the waist. The pointers read the rotation of one half relative to the other. The face leaf has a model stiffness of 2.0 N·m/rad. Its lacquer cracks above 0.022 N·m. The in-plane witness cracks above 0.018 N·m and the matrix above 0.075 N·m. Both bend pointers show amber at 0.009 N·m. The profile view shows unequal tab heights.
- The gauge slide measures knife spacing along the fixed beam's own axis. The red index shows the change from its calibrated spacing. A blue index follows through an oil damper. At 0.040 mm of lag a fixed amber strip lights below the scale, including when the indices run off scale. Above 0.070 mm the hairspring takes a set.
- For each clip blade, pushes from the coupon add toward the 16 N knife limit. Pushes from either hand and its tool anywhere on that blade add toward the 18 N ear limit. The knife chips the waist or the ear folds if its limit is exceeded. Stand contact contributes to neither load. The jaws, wrist and cameras show contact. Opposing pushes can cancel at the wrist.

The damage readings use rolling 0.1 s medians. A permanent failure records the first qualifying time and the peak. The indicators continue moving after damage. The couplings omit reflected reaction torque and the readouts have finite travel.

## Success and stages

| Stage | Work order |
|---|---|
| Tabs clamped | The two tab centres occupy their seats on the raised tray before closure. All four dots stay in their ±2 mm bands. Four faces bear on the tabs, the tray clears by 12 mm and each line stays at least 15 mm inboard of its jaw. |
| Balanced preload | The bare coupon holds 8–12 N within 0.025 N·m of zero in-plane bend. Hands and tools are clear except at the feed. Loss of seating or a loss of preload before capture calls for a fresh balance check. |
| Gauge fitted | At preload both knives are within 0.8 mm of their lines and the hook tips lie beneath and inside the waist edges. The released reading is within 0.3 mm of zero. |
| Done | Leave a qualified zero, hold 38–42 N with 0.4–0.9 mm extension for one second and return to preload. Keep the assembly engaged, bending within 0.040 N·m and drift within 0.5 mm of each dot's last zero reading. The stricter 0.018 N·m witness limit applies throughout proof and return. Only feed contact is allowed. Finish still, hands clear and within the zero band for one second. A failed excursion needs an unload to 5 N or less before another attempt. |

The work order gives the seating tolerances. Any permanent damage or dropped workpiece invalidates the run. The integrity audit requires live, dynamic workpieces under gravity, declared mechanical joints and contact-driven motion.

## Variation and assets

Frame, rack and stand placement, transverse seating play, tab friction and wedge lead vary across seeds. The pad offset and rocker leverage vary independently. The camera scales show bending, load, slip and extension.

The bench, frame, coupon and instruments are procedural assets under CC-BY-4.0. The platform supplies the arms, stations, NVIDIA SimReady shelf props and wall texture. The concrete and warehouse lighting are CC0 Poly Haven assets.
