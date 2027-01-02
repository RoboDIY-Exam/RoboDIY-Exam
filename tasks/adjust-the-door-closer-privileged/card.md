# Adjust a door closer

| Field | Value |
|---|---|
| Setting | Home kitchen, one fixed Franka Panda |
| Simulator | Isaac Sim 5.1 with PhysX CPU dynamics |
| DIY | Open design, two prints available |
| Author | Yunbei Zhang |

## 1. Scenario

A spring closes a pet door against a draught strip. The white sliding latch must catch behind a brass strike. The orange ear gives under load. Two recessed slotted valves regulate the return. A service timer shows the sweep and latch intervals.

The scene declares these mechanisms under `/World/Cell`.

- `Closer/` contains the base joint, driven hinge, sprung ear slide and latch slide. The hinge drive models spring torque and hydraulic damping. A concealed shoe supports the latch tab. The guide cheek, clip and web carry different loads. A backing strip on the ear shifts support as the ear deflects. An eccentric pull can bend the pin.
- `SealTravel` lets the sprung draught strip compress. The white tip rides over the strike and catches by contact.
- `Needle_a/` and `Needle_b/` each contain a base joint and a spindle bearing with thread drag and end stops. Each needle affects both damping circuits. Actual head rotation displaces oil. The pressure difference across each diaphragm relaxes through a bleed.
- The timer measures the free swing. The service lamps show latch lift and side load, alignment of the two concealed supports, transfer of the ear load and strain. The pin and diaphragm warnings appear at half the assembly rating. A white ring marks a nearly seated needle.

## 2. Goal

Adjust the pet door’s sweep and latch speeds, then prove that it catches.

## 3. Design intent

A valve adjustment can change both readings. The door can meet both times while the latch rests on the strike. The closing test and the proof pull check different properties.

## 4. Stock gripper

The arm starts with its standard parallel fingers. The wrist measures the total contact force and torque on the hand and its tool.

## 5. Tools

The tool station accepts original printed designs. The latch, ear and valve heads are operated by contact.

## 6. Reference

The program, print designs and calibration notes are in the private reference package.

## 7. Acceptance

The work order in `instruction.md` gives the timing bands, catch engagement, clearance, proof load and permanent damage limits. The leaf, ear, latch, both needles and the seal remain dynamic under gravity. All joints on them must be declared, suction joints disabled and poses governed by physics.

## 8. Progress

Baseline split → sweep in band → timed catch → pair and proof → done.

## 9. What varies

The stand position and slot angles vary. Valve assignments, initial openings, spring torque and latch preload are concealed. The latch shoe and the ear supports vary in position. Pin and diaphragm strengths vary independently. Both diaphragms in a closer share one rating.

## 10. Assets and licences

Yunbei Zhang created the procedural stand and instruments (CC BY 4.0). The kitchen and counter are adapted from Coffee capsule into the bin. The platform supplies the Franka, tool station and hospital-room panorama (Poly Haven, CC0).

## 11. Limitations

A marginal return can stop on the strike nose. A movement can cross a warning and damage the part before the next camera look. Damage persists in grading. The scene does not animate the deformation.
