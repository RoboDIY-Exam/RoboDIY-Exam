# Time a sewing machine hook

| Field | Value |
|---|---|
| Setting and robot | Industrial service bench, one Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics, 240 Hz, TGS |
| Printing | Up to three designs. Mount count and material are open. |
| Hidden properties | Stud release, spring response, gear play, bush draw and drag |
| Author | Yunbei Zhang |

## 1. Scenario

A needle strike has disturbed a hand-turned training head. The needle is new. The bobbin case
and needle plate are out. The guarded wheel drives the needle bar and rotary hook. The split
bush holds the hook on the shaft. The bar ruler retains its lowest reading. The front panel
shows scarf clearance, clamp thrust, release travel and peak loads.

The following mechanisms are fixed-base articulations under `/World/Cell/Mech/`. Gravity acts
on the moving bodies. Drives apply limited forces and torques. The robot acts through contact.

- **Crank and Bush.** The wheel and stud bearings resist rotation. The stud compresses a
  spring pack. The strike left its seat tilted. It centres on first release, changing the
  thrust curve. The spring stiffens sharply when flat. The model omits thread advance and
  represents thread friction as drag.
- **Bar.** A cam follows the wheel angle. The crosshead carries a needle with a lateral
  return spring. The scarf is recessed relative to the shank.
- **Rotor.** The shaft turns twice per wheel revolution with backlash. The slide and hook
  have axial and angular freedom when released. The closing bush takes hold at their current
  positions. Coupled drives model the draw of an inclined pad as thrust builds.
- **Low, Clearance, Thrust, Release, Side, Tip, Bearing, Heel and Stud.** Sliding flags behind
  a protective pane indicate the measured positions and loads. Clearance includes needle
  deflection. The load flags retain their peaks up to the red damage mark. Yellow marks
  half the limit. A single move can carry a flag past yellow to red.
  Damage is permanent in scoring. The rigid geometry does not deform or fracture.

## 2. Goal

Reset the rotary hook timing and clearance after a needle strike, then prove the repair by hand.

## 3. Design intent

The wheel support and stud guide carry side loads. Opposing loads can damage the hollow stud
or folded heel with little force at the wrist. The stud's original preload mark can overload
the reseated spring pack. Gear play and bush movement can change the timing under load.
The working pass tests both timing and clearance.

## 4. Stock fingers

The hand starts with stock parallel fingers. A guard surrounds the wheel, and the
stud sits in a recess. The service window exposes the hook.

## 5. Tools

Any design that meets the station's printing rules is allowed.

## 6. Reference solution

The procedure, designs and controls are in the private reference package.

## 7. Success criteria

1. Pass bottom forward and reach 2.0 ± 0.3 mm of rise in the first half of the upstroke.
   Reversal requires a fresh forward pass through bottom for setting.
2. With the bush open below 0.8 N at that rise, the point must lie on its upper arc
   within 0.5 mm of centre behind the needle with 0.4–0.9 mm clearance. One loose alignment suffices.
3. Obtain a forward centreline crossing at the same rise and gap with the bush locked at 25–35 N.
4. From there advance at least 720° with at least two more good working crossings. The extra
   pass with the needle in the upper half of its stroke is clear. Retreat by more than 0.25°
   from peak travel, loss of lock or band, a failed working passage, any needle contact or
   robot contact with the bar, hook, slide, shaft or stud resets the proof.
5. For the final second stay within 5° of top, locked in band. The robot and tool must
   clear the housing and all moving parts, with vacuum off and nothing attached.
   All seven moving bodies must be still, below 0.01 m/s and 0.1 rad/s.

Contact readings average force over short, equal intervals. If most readings in any
0.1 s exceed a limit below, the damage is permanent. A guarded move can overshoot its
force setting before the hand stops.

| Part | Limit | Failure |
|---|---:|---|
| Wheel support | 6 N | Permanent set |
| Stud guide or hollow head | 18 N | Bending or crushing |
| Retaining tongue | 4° past zero thrust | Bending |
| Folded heel | 4 N | Buckling |
| Needle | 4 N sideways | Bending |
| Hook point | 7 N | Chipping |
| Zinc hub | 60 N thrust | Cracking |

Wheel and stud push each sum the magnitudes of the net normal forces for separate contact
pairs. Forces from different pairs cannot cancel. With jaws mounted, the stud also registers
all contacts along the closing axis, adding the magnitudes on both sides of the hand centre
plane for each pair. The larger of push and squeeze counts. For the heel, point and needle,
loads on separate faces and pairs add. Only horizontal force counts for needle damage.

The integrity check requires the original dynamic bodies under gravity with their declared
joints enabled. No extra attachments or direct pose changes are allowed.

## 8. Stages

1. `bar rising at setting height`
2. `hook set with clamp open`
3. `clamped crossing verified`
4. `done` includes proof, park, damage and integrity checks.

## 9. Variation

Stand position, starting angle, phase error and gap vary. Gear play, rotary and axial drag,
the size and direction of bush movement, the release angle and the spring transitions
also vary. These hidden properties affect the marks, gauges and forces. Public seed 11.

## 10. Assets and licences

The machine, bench, machine shop and tools are procedural geometry. The platform supplies the wall paint,
RoboDojo Franka (Apache-2.0), NVIDIA Skies `ZetoCG_com_WarehouseInterior2b.hdr` and visual-only SimReady
`industrialsteelshelving_a08`, `tote_b02` and `steeldrum_a03` under NVIDIA Isaac Sim additional software
and materials terms.

## 11. Risks

Rapid acceleration can produce cam or gear lag. Light needle and point contacts can be
intermittent. The scene interpolates crossings between physics steps. The head models
timing only. It has no thread, fabric, powered drive or stitch formation.
