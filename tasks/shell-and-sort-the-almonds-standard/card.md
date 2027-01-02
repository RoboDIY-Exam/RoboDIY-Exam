# Shell and sort almonds

| Field | Value |
|---|---|
| Setting / robot | Confectionery kitchen, two fixed Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz, TGS |
| DIY | Two prints per episode. |
| Author | Yunbei Zhang |

## 1. Scenario

A hand screw cracker has a fixed brass stop, a moving anvil and two spring seats. A covered chute contains a second almond. An ivory dish holds the kernels and a two-wing blue bowl holds the shells. Each hollow shell half has a slightly compliant curved wall and rigid end lands. Each kernel is a free body. The shell halves carry the mass of their guide shoes.

The following mechanisms are declared under `/World/Cell/Mechanism`.

- **Wheel and anvils.** A fixed-base revolute joint carries the wheel. Wheel rotation drives two spring-guided slides. The clutch responds to compression along the screw axis at both ends. Its resistance drops on fracture.
- **Shell bonds and guides.** The shoes allow lateral play until both anvils seat the shell at working height. End compression releases the weaker seam bond. The remaining bridge bears the bending load on the lips, whose stiffnesses differ. A common spring couples the two guides after bridge release. Each guide releases its half at the rail end.
- **Feed.** A cap on a return spring rocks on a crossed flexure. Its centre of mass lies on the vertical through the support, keeping the idle top level. Plunger travel operates the escapement. When the screw and guides are clear, the chute guides deliver the second almond.

The amber lens on the fixed anvil represents a load warning. It lights when the combined shell and end-face pushes on either kernel reach 8 N. The same lamp also warns at that load across the anvils on an unseated shell. A shell caught against a loaded slide may slip and transfer that load abruptly. The lamp goes dark on unloading. The lens has no collider or joint.

## 2. Goal sentence

Recover two whole brown-skinned kernels and sort the shells for the confectioner.

## 3. Design intent

The two nuts present different seating and fracture problems. The jaw opening, wheel resistance, seam, lip stiffness and paddle tilt give feedback during work. Opposing jaw loads can cancel at the wrist. A force guard can stop after a hand or tool has already overloaded a part.

## 4. Why the stock gripper fails (measured)

The stock fingers fouled the surrounding hardware. Neither nut registered.

## 5. Tool structure

The operator designs tools for the two arm stations.

## 6. Reference solution

The program, designs and negative controls are in the private package.

## 7. Success predicates

Each shell must register, crack, peel under light end load and leave both guides. The first lot must already be in its dishes at the second nut's first registration. Feeding requires clear rails, an open screw and sufficient plunger travel.

Permanent failures include buckled shoulders, rib overrun, torn lining, unequal empty-shoe travel, feed overload or excess tilt, kernel splitting and direct puncture. The operator's instruction gives all limits. For a squeeze, the net pushes of the two jaws add. Contacts on several facets under one jaw count as one resultant. The score records the time and contacts of the first confirmed violation of each damage limit.

For the final second, both kernels and all four halves must rest within the walls and below the rims of their respective dishes. Position is judged at the kernel centre or the original almond-frame centre of a half. Both hands must be clear and the screw open. All ten moving parts remain dynamic under gravity. The audit checks pose writes, joints and suction.

## 8. Stages

1. First almond registered.
2. First seam peeled.
3. First lot sorted and second registered.
4. Done, with both kernels intact, four empty halves sorted and the screw open.

## 9. What varies between seeds

Cracker position, nut sizes, order, lateral seat offset, wheel drag, fracture strengths, weak end, adhering lip and wood springback vary. The location of the feed support and its two bending stiffnesses also vary. The next nut is concealed until feed.

## 10. Assets and licences

Procedural kitchen, dishes, almonds and cracker, CC BY 4.0. Poly Haven Empty Warehouse 01 lighting, CC0. The standard Franka, hand and station assets retain their simulator licences.

## 11. Risks

Guided shoes constrain pitch and retain their effective mass after discharge. The feed drive approximates gravity delivery. Damage persists in the score without visible mesh deformation. The warning lens represents instrumentation. A trapped shell can pass through the warning range in one move, even at low speed. Local compliance and limits on individual contact impulses reduce jolts at the joins between shell sections. Speculative collision detection helps thin halves land without passing through one another. The force guard can still overshoot.
