# Inspect grooves and seat plate

| Field | Value |
|---|---|
| Setting / robot | Industrial, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 with CPU dynamics at 240 Hz and TGS |
| DIY | One print and two tool changes |
| Hidden property | The depth of each groove floor |
| Author | Cheng Wan |

## 1. Scenario

A free 70 g plate measures 80 × 50 × 25 mm. The two grooves are 66 mm long, 6 mm wide and
20 mm apart. Six marks per row at 10 mm pitch index the contact sites. The opaque couplant
surface sits 12 mm above the underside. It models optical occlusion only, with no fluid
forces. The task measures contact at the rigid floors. It makes no claim about material removal.

The blue nest leaves 1 mm play on each side. Matching 5 mm diameter, 18 mm tall pins stand on
the green support. The 7.6 mm through-bores have 24 facets and are offset from the bottom
centre by (−24, −19) and (20, 19) mm. The contact geometry leaves both bores open. The two
supports are fixed. The plate has gravity, no joints and no constraints to either support.
The platform's usual measured suction seal is available on suitable surfaces.

## 2. Goal sentence

Contact the marked sites on both groove floors, then lift the plate and seat it on both locating pins.

## 3. Design intent

A plate needs a low-load inspection before it leaves a fixture. A single fixed descent risks
missing one row or overloading the other. Play in the nest matters again when both bores must
register in the same motion.

## 4. Why the stock gripper fails

A stock fingertip is about 9 mm thick. The shoulders are only 6 mm apart, and the floors
are 16–21 mm below the top. The stock control attempts both rows and the transfer. On a
development scene, the stock fingers qualified 0 of 6 sites in one row and 0 of 6 in the
other. The printed wrong-tool control qualified 0 and 0 on that same scene. Both
programs finished normally and failed the inspection requirement.

## 5. Tool structure

Open set, with three prints allowed. The reference calls for one print and a return to the
stock fingers. The plate stays in the same world throughout, including station visits.

## 6. Reference solution

The program, designs, controls and trial records stay in the private package.

## 7. Success predicates

- Each orange tick points across the adjacent groove to a site on its centreline. Inspect at least
  11 of the 12 sites, with at least 5 in each row, before the first lift. A site needs 0.12 s of
  accumulated tool contact inside that groove within 4.5 mm in plan and 1 mm in height of its floor
  target. Only contacts whose normal load on the floor is 0.25 to 12 N per point and at least 90%
  of the contact force count. Each site counts at most once per physics step (240 Hz).
- During inspection the plate's bottom centre must stay within 3 mm horizontally and 1.5 mm vertically
  of the centre of the blue nest's supporting face. Lift that point at least 25 mm above the face.
- Keep sustained load on the plate and both fixtures at or below 60 N throughout. For each 30 Hz
  sample sum the peak robot or tool contact force for each pair with the plate or either fixture.
  The sustained load is the median over three consecutive samples.
- For the entire final second, each bottom bore centre must be within 1.2 mm horizontally of its
  pin axis, the plate's bottom centre within 3 mm vertically of the green supporting face and its
  upper face within 3 degrees of level, facing up. Let go completely, with no robot or tool contact
  or suction attachment. The plate must stay below 0.01 m/s and 0.1 rad/s throughout that second.

Only in-episode inspection counts. The audit also requires a dynamic plate with gravity,
no pose writes after reset and no undeclared attachments.

## 8. Stages

1. **one groove inspected** — at least five accepted sites in either row.
2. **both grooves inspected** — at least eleven accepted sites total and five in each row.
3. **plate lifted** — the first 25 mm lift follows inspection.
4. **both pins seated** — both bore errors, height and tilt meet their limits after the lift.
5. **done** — all predicates hold, including the final second and the load limit.

## 9. What varies between seeds

Each support moves independently by up to 8 mm in x and 10 mm in y. Each groove floor
is independently 4–9 mm above the underside. All variation comes from the episode seed.
Both observation modes withhold floor levels and inspection counts.

## 10. Assets and licences

The task uses procedural geometry and materials (CC BY 4.0) and the platform's Franka
and tool station. The Franka asset comes from RoboDojo (Apache 2.0). No external downloads.

## 11. Risks

Tool tilt can cause a shoulder strike. The contact filter excludes wall loads and repeated
reports in the same physics tick. Small changes of grasp angle can leave one bore on a pin.
A transient seated pose alone cannot pass the final release test.
