# Rehang a window sash

| Field | Value |
|---|---|
| Setting | Bathroom window repair on a workbench |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| Printer | Two prints available. Mounted tools can be changed again. |
| Author | Yunbei Zhang |

## Scenario and goal

Level the balance shoes, rehang the tilted sash, and test its travel before closing it.

A glazed sash rests on a padded stand. The sash, including its glass, and the cam and bolt surfaces cannot hold a vacuum seal. Each jamb has an open cam slot on a spring-loaded shoe. The lower pivot bars carry the weight of the sash. The seams around the pane mark the snap-in PVC face caps that retain the glazing. The upper square bolts retain the sash between the channel lips. A snap-in sill insert supports it when closed.

## What the installer can see and feel

The frame and stand positions, empty seat heights, brake resistance and the two keeper heights vary. Service windows reveal the seat and shoulder lines. A single seated bar can support the panel while the other bar misses its slot. The wrist feels the cam resist rotation and the balance take up the load. The left guide projects farther indoors and catches its bolt first. Each keeper carries a brass ear level with the centre of its own opening. An off-height tip meets a solid face. At the sill a slowing or stalled descent can precede clip damage even when the wrist reading barely changes.

## Acceptance

The shoes must be level while empty and again when both bars seat. Both bars must seat before the bolts enter the keepers. Travel counts with both balances following and both tips latched. The episode ends with the closed sash resting on the sill, clear of the robot. The instructions give the working tolerances and loads. [Work order](instruction.md)

## Mechanisms and material limits

Each balance has a declared vertical slide and a turning cam with a brake. Two declared spring slides carry the latch bolts. Physical contact carries the sash on its bars, guides the bolts and supports the sill load. The free sash has no hinge to the frame.

The glazing bead has a 32 N proof load for combined hand or tool push on the broad glass and frame faces. Each face cap shares the sash collider. The two faces carry opposing loads in a pinch, so the wrist can read near zero while the measured opening stalls. The lift hardware is separate from the glazed faces. The zinc cam lip deforms above 0.18 N·m about the cam axle. An 18 N transverse load is the proof limit for the partly supported zinc bar. The nylon bolt root and PVC sill clip have proof limits of 12 N and 18 N respectively. These are assumed bending limits for aged hardware. The sill cap and support share a rigid collision shape, so the load represents the reaction of the sill assembly in any direction. A load over its limit in any two thirds of a 0.1 s interval causes permanent damage, even with a lull between pushes. The rigid geometry keeps its shape.

## Assets and licences

The geometry of the window, stand, tiled wall and bench is authored under CC-BY-4.0. The indoor light uses the hospital-room HDRI supplied with the simulator. The robot and tool station come from the RoboDIY platform.
