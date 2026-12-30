# Align a light beam with two mirrors

| Field | Value |
|---|---|
| Setting and robot | Optical breadboard in a laboratory, one Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 CPU dynamics at 240 Hz |
| Printed designs | Up to two |
| Hidden properties | Incident ray origin and direction, fine-screw lead and drag, clamp take-up, thrust and return bearing positions, both flag striker lengths, cap bearing lines, glass, pin, ear and screw-support strengths, screw-head elevations |
| Author | Yunbei Zhang |

## 1. Scenario

Two vertical steering mirrors fold a red beam across an optical breadboard. The second mirror starts in a shipping comb. A sill, three rear pads and a sliding keeper support the glass. A frosted flag and a fixed screen have ruled faces with a central circle.

The declared joints under `Mechanisms` are fixed-base articulations. Each `Adjuster` has a capped velocity drive for thread drag and a sprung lateral bearing for stem deflection. A ThrustFlex slide models the axial spring of the bearing cartridge. Its cantilever bracket carries the bending moment from contact on the head. The brass ledge at each well is flush with its unloaded slot lips. A yielded support binds the feed at its last setting. The intact head’s measured rotation and lateral deflection set the axial target of a `Tip` prismatic spring. The tip bears on the arm of the spring-returned `M1` or `M2` yaw carrier. Each `Clamp` slide loads a `Shoe` against that arm. When take-up ends, the brake grips the carrier at its measured yaw. The keeper's bistable guide and the vertical SillSpring belong to M2. The spring carries the glass rest. Each clamp yoke captures a folded bronze tab between staggered upper and lower bearing fingers. Thrust loads bear on the lower finger and return loads on the upper finger. Two rows of index ends identify their positions. Vertical wing load bends the tab about the edge of the engaged finger. A folded wing releases the shoe and its brake. The EarFlex slide carries the bronze ear on its compliant root. An overloaded keeper loses its detent and springs open. These failures use the existing guide and shoe drives. The flag turns on a bounded hinge with an over-centre detent. The LowerPlunger and RaisePlunger articulations each guide a spring-return slide. Its foot pushes one side of the flag rocker through rigid contact. An adjustable nose and a matching travel collar set its stroke. The collar carries an outboard witness that can be touched while the button is at rest. At the end of working travel a shoulder on the slide touches the tip of a bronze stop leaf. The StopLeaf joint models the elastic tip deflection. Overload sets its spring neutral lower in the guide. Each cap spans a hinge and a retaining pin. The stripe and the collar side identify the bearing line. The CapPivot spring represents the elastic support before shear. Sustained overload releases the pivot drive and frees the cap to fold.

The blank remains a free rigid body with gravity. The optical model intersects one ray with the measured finite front faces, applies specular reflection twice and clips against the moving flag before the far screen. A diffuse red disk at the first valid intersection is visible to the fixed and wrist cameras. The verifier scores that same point. The unprotected silver covers the front face around three bare keeper lands. Sustained normal pressure above its handling limit leaves a visible scuff at the contact and rejects the glass. Two camera-visible panels display silver and bevel loads, stem bending, keeper-ear load and the largest wing moment on each tab from contact impulses. The clamp channels also resolve vertical friction on the operating lip. A third panel measures the two flag pins and stop leaves. The pin channels resolve the moment of the axial contact impulses about the bearing into the reaction at the retaining pin. The stop channels measure axial load directly. Both count jaws separately. Each gauge has a live pointer and a peak pointer for sustained load. Amber indicates strain. The rim, both caps, the keeper ear and both screw supports carry calibrated strain indicators. Each latches a white segment and repeats it in a dark window on the panel. The gauges have no colliders.

## 2. Goal sentence

Replace the second mirror and align the clamped beam through both target circles.

## 3. Design intent

Two target distances distinguish a beam that crosses the near bullseye at an angle from one that stays on centre. The clamp shoes can shift either reading when they seat.

## 4. Why the stock gripper fails

The comb cheeks obstruct the stock pads. The adjuster guards restrict access to the recessed heads.

## 5. Tool structure

The station accepts up to two custom prints. Each costs 60 simulated seconds.

## 6. Reference solution

The reference program and its designs are in the private package. The standard episode supplies cameras, camera calibration, depth and a wrist sensor.

## 7. Success predicates

| Predicate | Requirement |
|---|---|
| Mirror retained | Coating toward the light, back covering all three pad centres, glass centred sideways and in height, keeper at its witness and glass released |
| Open pair | With both clamps open, centre the near spot, read the far spot, and bring both inside their circles at matching settings |
| Clamp correction | Read both targets after closure, reopen both clamps, change the setting and relock |
| Final readings | Hold both spots centred in order with the mounts clear. End with the flag down and released |
| Damage | The bevel, cap pins, keeper ear and both stem supports have individual ratings and white warning marks. Other limits are 0.50 N normal to the bare silver, 0.004 N·m about either edge of the loaded clamp bearing and 0.40 N axially on either flag stop leaf. Exceeding a limit for more than half of a sampled 0.1 s interval rejects the episode. A wrist stop can come after damage |
| Integrity | Workpieces dynamic with gravity and only the declared fixture joints |

## 8. Stages

1. Mirror retained on all three pads.
2. Near spot centred, then far spot read.
3. Both spots centred after clamp compensation.
4. Done after the final undisturbed far hold and all damage checks.

## 9. What varies between seeds

The mounts and comb change position. The comb angle, hidden incident ray, screw response, clamp take-up and independent thrust and return bearing positions on both mounts vary. Each flag direction has its own striker reach, stop, bearing position and pin rating. The glass edge and keeper ear strengths vary. Each adjuster has an independently set working height and support rating.

## 10. Assets and licences

The bench, optics, housing, ruled targets and laboratory fixtures are procedural. The Franka comes from the platform's RoboDojo assets (Apache-2.0). The NVIDIA Skies warehouse interior HDRI is supplied with Isaac Sim under its additional software and materials terms.

## 11. Risks

A dark screen can mean a miss on either finite mirror or light intercepted by the flag. The optical model uses a single collimated ray at fixed source height. The dot has finite display size. Damage thresholds model rejection of the optic or stem after overload. The keeper and clamp failures disable retention through the declared slide and brake mechanisms. The gauges retain the event. After yield the adjuster head can still turn while its screw feed stays at the last setting. Permanent damage to the thin metal is represented in the drives and peak indicators. A sheared flag pin releases the corresponding pivot. The pin fracture is represented by releasing the hinge spring. A fresh flake marks the overloaded bevel. A mark on the silver identifies the damaged contact region. The bare islands and the marked patch interrupt specular reflection when the ray strikes them.
