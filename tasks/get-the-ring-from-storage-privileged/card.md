# The ring in the cash box

| Field | Value |
|---|---|
| Setting | An oak dresser at home |
| Robot | Franka Panda, one fixed arm |
| Simulator | Isaac Sim 5.1, PhysX |
| Tool station | Stock fingers and a 3D printer |
| Author | Yunbei Zhang |

## Scenario

A herb pot hides the key to a cash box. Put the enamelled ring in the dish, the metal tray on the mat and the pots on their own saucers. The pots have one carrying collar and two decorative beads. Their profiles are visible from the side. The box has a recessed lock, a hinged lid and two spring bolts over the tray ears. The ring sits in velvet under the tray. The surrounding surfaces restrict access with the stock hand.

The layout, pot weights and bead sizes vary. The cylinder’s direction, friction and release angle are hidden. Its line shows rotation and its green flag shows release. Each bolt has its own direction and travel. Its eye shows movement and spring resistance is felt at the wrist. A bolt can spring back after its tongue clears the ear. Three marks identify pockets in the folded lid edge. Their hidden depths vary. Only the deepest has a backing shoe set behind the thin lip. Contact with a pocket back is felt at the wrist. The magnet and velvet give way at different loads from scene to scene. The band can stay in the slot after the velvet releases it.

## Material limits

Direct robot or tool load above 22 N cracks unsupported clay, above 48 N splits a collar and above 12 N chips the ring. The two jaws’ pushes add at the part. A direct handling load above 4 N on the unsupported lid hem creases it. Its mark is above the notch. The key blade twists above 0.36 N·m of torque from the cylinder. A buffer crushes above 6 mm of compression. A tongue pressing above 16 N creases its tray ear. The marks show amber at 55% of each limit and permanent red after damage. Resistance at a buffer starts before its mark turns amber. A single command can carry a part through both colours.

## Handling and placement

| Part | Rule |
|---|---|
| Key | At first release, bow base within 5 mm of the axis and within 18 mm above or below the seat. |
| Lid | Open at least 95° or closed to within 3°. |
| Bolts | Both parked when the centre of the tray’s underside first reaches the top of the front block, and throughout the final hold. |
| Tray | Within 40 mm of mat centre, underside within 3 mm of mat height, tilt at most 3°. |
| Ring | Within 40 mm of dish centre, lowest point from 1 mm below to 10 mm above the dish floor. |
| Pots | Each within 15 mm of its saucer centre, foot within 3 mm of saucer height, final tilt at most 5°. Never tip past 30°. |

Seating, lift and placement measurements allow 0.25 mm beyond the stated bounds. Tilt and lid angle allow 0.1°.

The final hold lasts 1 s. All movable parts must be free of robot and tool contact and suction holds. Each must move at less than 10 mm/s and turn at less than 0.10 rad/s. Room-floor contact is forbidden throughout. Sustained robot, tool or floor contact counts at 0.07 N on the ring, 0.25 N on the key and 0.5 N on the other movable parts.

The ordered milestones are pot lifted, key exposed, key seated, lock released, lid open, bolts parked, tray on mat, ring in dish, pots back and done. The lift is 20 mm. Exposure means the covering pot rises more than 30 mm or shifts sideways more than 70 mm, or the key shifts sideways more than 20 mm. For seating, the bow base must be within 2 mm of the axis and between 10 mm below and 4 mm above the seat. The privileged view reports covered objects as they come into view.

## Declared mechanisms and model limits

The world-to-part joints in `DECLARED_JOINTS` model the fittings.

- `Turn` guides the cylinder and supplies friction and end stops. Keyway contact transmits the torque.
- `Bolt` holds the lid until the cam releases. `Hinge` guides the lid. `Catch` models the magnet.
- `slide_left` and `slide_right` guide the spring bolts. Crossing dead centre changes the spring’s resting position. The tongues bear on the ears through contact.
- `Velvet` holds the ring until the pile gives way in any direction.

The pocket backs, thin leading lips and bearing shoe are separate contact surfaces on the lid. The workpieces are dynamic bodies under gravity. The dresser fixtures are static. The catch and velvet release once. Fractured pieces keep their collision shapes, and a crushed buffer takes a permanent set. The task geometry is authored under CC-BY-4.0. The robot and indoor sky come from the platform.
