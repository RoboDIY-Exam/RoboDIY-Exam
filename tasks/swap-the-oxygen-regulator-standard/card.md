# Oxygen cylinder regulator service

| Field | Value |
|---|---|
| Setting | Hospital equipment room, isolated supply |
| Robot | Fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX at 240 Hz |
| Reference | Five prints and nine tool changes |
| Author | Yunbei Zhang |

## Service

The yoke holds a regulator on an indexed cylinder outlet. The old regulator and seal have separate disposal trays. Two replacements stand on the rack. Their feet and the outlet can be inspected. The matching regulator must seat on a clean seal. Its orange transport shoe goes in the blue waste bin. The other regulator stays capped in its stand. The public seed is 11.

## Declared mechanisms

- The captive bolt uses a revolute joint at `Mech/Vent` for the thread and friction, and a prismatic carriage at `Mech/Vent/LeadSlide` for the thread crest. Thread hand, friction and angular start vary. The window shows head rotation and the drop at the start. A crossed thread meets a one-sided stop. The wrist feels the reaction and an amber strain indicator on the guard responds to tightening load against the stop. A forced jam permanently strips the thread. A separate blue-green flag on the rim retains a warning of high guard load.
- The bar pivots at `Mech/YokePivot`. The fixed joint at `Mech/BoltClamp` models the captive bolt holding the bar. At the seat, elastic bolt twist represents washer load. The washer needs a sustained preload through the fitted assembly and can be crushed.
- The transport shoe has a detent and a keeper. The shoe slides on `Mech/Snap_`. Its stud travels across the shoe on `Mech/CrossSlide_`. The detent load and keeper exit vary. The first click can leave the keeper engaged. The rack cameras show the stud inside its rim. Each stand has a blue-green movement indicator for a capped foot. Separate stress bands on the rim and stud warn of permanent damage to the keeper and the stud root.

The stand, pins, foot holes, rings, groove, trays and tools transmit load through rigid contact. Gravity acts on the workpieces. The cradle and cylinder are fixed. The cell is procedural and uses the platform hospital HDRI, SimReady stool and waste bin. The robot, printer and tool station come from RoboDIY.

## Grading

The service record covers bolt release, yoke clearance, retirement of the faulty regulator, seal disposal and installation, shoe disposal, replacement seating and closure of the yoke. Completion requires a released, settled assembly with its thread, washer and both protectors intact. The work order gives the handling and load limits.
