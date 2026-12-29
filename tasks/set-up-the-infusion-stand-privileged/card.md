# Infusion set-up: bottle cap, spike, vent and clamp

| Field | Value |
|---|---|
| Author | Yunbei Zhang |
| Setting | Hospital ward trolley |
| Robot and simulator | Single Franka Panda arm, Isaac Sim 5.1, PhysX 5 |
| Tools | Stock fingers and a 3D printer |

## 1. Scenario

Three capped bottles stand together in a holder. One has a green band and a marked port under its disc. A winged drip set hangs in a white stand, with a sleeve over the spike and a vent lever recessed in its head. A roller clamp and an open waste bin share the trolley.

## 2. Goal sentence

Prepare the marked bottle with the spike locked in place, the vent open, the tube clamped shut and both discarded covers in the bin.

## 3. Design intent

The cap rim is smooth, the stand restricts access and the wet wings can slip under load. The thin sleeve can buckle between two jaws even when the wrist reads almost zero. The chamber is fragile and the bare spike is sterile. At the stopper, comparing light touchdown depths reveals how to orient the flat blade before committing to insertion. Two small lugs must lock beneath an opaque flange. Collar travel, wrist force and the collar's stress band give evidence of the load. A flush collar alone cannot establish that the set is retained.

## 4. Why the stock gripper fails

The stock pads slip on the flush cap. The stand walls, recessed lever and clamp housing limit clearance.

## 5. Tool structure

The operator can design up to five tools. The station prints each design once and mounts it on request.

## 6. Reference solution

The reference program, designs and control trials are held with the private task package.

## 7. Success predicates

- Both covers are free in the bin. Their centres must lie within 45 mm of its centre on each horizontal axis and between 2 mm below and 60 mm above its floor. Each neighbouring disc must be within 1 mm of its start.
- The spike is in the marked port. Its collar is within 1.5 mm of flush and its tilt is at most 3°. The flange must carry a sustained upward load while the set is held. Both tips must stay fully covered after that check.
- The vent is open at least 25° and the roller is within 1.5 mm of tube occlusion.
- The marked bottle can carry 150 N. Each contact from the robot or tool on a neighbouring bottle or its disc is limited to 1 N. Bottle readings are bounded by the net wrist load. The chamber and head can take 6 N combined, excluding the lever and the side pressure it transfers to the recess walls.
- The band pales at 16.5 N of axial compression on the flange or 9.9 N of tension. More than 30 N down folds the lug faces. More than 18 N up tears their roots. Either failure leaves a brown band. A 12 N squeeze blanches the thin sleeve and more than 20 N splits its wall. Downward blade contact on the split septum pales the port rim at 10 N and tears the lips above 22 N. The vent stops at 30°. At 28° open or farther, more than 20 N down cracks the hinge. Starting 0.25 mm before the hidden pinch point, more than 42 N forward shears the roller axle. These failures are permanent.
- Only the marked bottle and sleeve may touch the spike. The discs, sleeve, set and vent lever must stay off the trolley and floor, apart from support through the bin floor for the two discarded covers. The touch limit is 0.05 N. A force limit is exceeded when the load is above it for most of any 0.1 s. Use the net push between touching parts and add both jaws for a squeeze.
- For the final second, all final positions must hold, every moving part must be released and clear of the robot and tool, and each must stay within 2 mm of its starting position for that second. Only the built-in fittings may connect the seven dynamic parts, all under gravity.

## 8. Stages

Disc discarded, sleeve discarded, spike locked, vent open, tube clamped, done. These stages credit achieved states. The physical parts determine which operations can be done first.

## 9. What varies between seeds

Fixture placement, bottle selection and height, the port mark and the roller's starting position vary. The tool station stays fixed. The cap seal, sleeve fit, rubber, vent latch and roller vary in resistance. The sleeve hides the spike length. The stopper independently hides the slit and flange entry angles. Tube occlusion is felt at the roller.

## 10. Assets and licences

The ward and trolley parts are authored scene geometry, licensed CC-BY-4.0. The Franka robot and NVIDIA hospital lighting are platform assets.

## 11. Declared mechanisms and model limits

The cap seals and sleeve fit use releasable fixed joints. The vent has a hinge and a releasable latch. The roller has a sliding joint with friction and a stop representing the compressed tubing. Two convex rubber cheek colliders leave a hidden slit. When the full blade edge clears their face by 1.6 mm, they spread. This change of collision state represents local rubber deformation. The barrel encounters the rubber friction joint at 5 mm of tip penetration. Withdrawal more than 0.5 mm above the stopper closes intact lips. Torn lips remain open. The build declares these joints under its mechanism root. The retaining flange carries load by direct contact with the lugs.

An overloaded lug loses its bearing surface. A broken hinge or axle frees the lever or roller inside its housing. A split sleeve keeps its shape. The model uses rigid printed tools, raised part masses and fracture indicators. The loads approximate failures of moulded disposable parts. Only the tube at the clamp is represented.
