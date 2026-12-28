# Injection tray: drawer, vial, crimp cap and swab jar

| Field | Value |
|---|---|
| Setting | Hospital medication room |
| Robot | Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 |
| Equipment | Stock fingers and a 3D printer. Up to five prints at 60 s each. Episode budget 1200 s. |
| Author | Yunbei Zhang |

## Scenario and goal

Lay out an injection tray. The marked vial has an orange cap and stands among eight neighbours in a drawer. A decapping block and a sharps bin stand nearby. A steel jar with a flush lid holds a bound cotton roll. On the tray are a vial ring and a kidney dish. Finish with the open vial in the ring, the cap in the bin, the swab in the dish, the lid seated and the drawer shut.

The stock hand has little clearance between the glass vials. The drawer face and lid have no handle, the cap is slippery and the jar bore is narrow. The fixed cameras show the work from several sides. The wrist senses load and the jaw opening shows resistance to a squeeze.

## What varies

The fixtures on the worktop can shift and the cabinet can turn. The tool station is fixed. Vial colours, the marked cell, the label angle and the swab pose can vary. The closed jar hides its contents in standard mode. In both modes the three strengths, drawer backing position, binding position and binding tightness are hidden.

## Materials and declared mechanisms

- A slide guides the drawer. An axial catch releases above a hidden outward pull of 12–28 N. Identical pads cover the bracket seats. The one over the backing feels firm. While the drawer sticks, more than 8 N outward on the lip outside its 40 mm wide backing strip tears the seam and jams the slide.
- A joint holds the cap crimp. It releases above a hidden pull of 30–45 N through the cap and fork. The fork holds the vial by contact. The glass supports the curl to a radius of 6.5 mm. Beyond this, the load through the crimp times the excess offset of the lift must stay within 0.055 N·m. An uneven pull can twist the wrist. A torn curl jams the crimp.
- Across the orange cap, more than 12 N perpendicular to its axis creases the skirt. A retained crimp jams. On the marked vial, more than 10 N directly on the glass neck and mouth chips the finish. Dark lines show the damage. The total robot and tool load on any one vial must stay within its hidden glass strength of 68–92 N.
- The blue binding forms a recess in the cotton. More than 4 N on the exposed cotton splits the wrap. More than 14 N on the whole roll crushes it. Either leaves loose blue tails.
- The rim supports the steel lid. On the mat, the underside diaphragm takes load first. More than 8 N of inward axial load, including the lid's weight, buckles the diaphragm. A red mark appears on top.

Damage is permanent. A material fails or a catch releases when the measured load is over its limit for most of a 0.1 s interval. Robot and tool loads count the net push of each contacting link, with both sides of a squeeze added. The pad compliance and fixture contacts act through the physics engine. The slide, catch and crimp are the declared scene joints. The tool service can make a temporary suction joint to the lid.

## Success conditions

| Part or condition | Requirement |
|---|---|
| Open vial | After crimp release the centre of the cap's lower edge must move more than 6 mm up or more than 12 mm sideways relative to the vial to count as off. Keep vial tilt at most 20° from release onward. Finish within 3 mm of the ring axis and 2 mm of tray floor height, tilted at most 5°. |
| Cap | Centre within 45 mm of the bin centre in each horizontal direction. Height from −2 to +60 mm relative to the bin floor, inclusive. |
| Swab | Centre strictly inside the dish outline. Height from −2 to +20 mm relative to the dish floor, inclusive. |
| Lid | Underside within 1 mm of seat height, centre within 2.5 mm of jar axis, tilt at most 1.5°. |
| Drawer | Within 3 mm either side of fully shut. |
| Other vials | Each within 5 mm sideways and in height of its place in the drawer, tilted at most 10°. |
| Bench and floor | A net contact force reading above 0.05 N for the orange cap or swab, or above 0.5 N for a vial or lid, fails immediately. The attached orange cap counts too. |
| Last second | All placements hold for 1 s. No part is attached to the robot or tool. Their load on each part, including the drawer, stays within the same touch limits. Each part stays within 2 mm of where it started that second. |
| Physics | All 13 parts respond to forces and gravity. Only the declared joints may act on them. Suction is released at the end. |

## Progress

The display records eight milestones in order. Order affects progress only.

1. Drawer at least 100 mm open, or marked vial in the block.
2. Marked vial within 3 mm of its block seat sideways and in height, tilted at most 5°. Crimp release also establishes seating.
3. Cap in the bin.
4. Lid underside more than 5 mm above the rim.
5. Swab in the dish.
6. Lid seated again.
7. Open vial in the ring.
8. Drawer shut.

## Model and assets

The scene models release and irreversible damage with load thresholds. It uses rigid parts with damping for small bodies. The cap has extra mass for stable contact. The glass is drawn opaque so it remains hidden inside the closed drawer. The reference program and tool designs are held privately.

The scene and room are authored assets under CC-BY-4.0. The drawer and crimp mechanisms draw on the drawer-without-a-handle and uncap-the-crimped-vial tasks. The lighting uses an NVIDIA HDRI. The Franka Panda comes from the platform.
