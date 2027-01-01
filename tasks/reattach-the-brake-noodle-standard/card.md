# Reattach the brake noodle

| Field | Value |
|---|---|
| Setting | Bicycle repair bench |
| Robot | Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX CPU dynamics, 240 Hz, TGS |
| DIY | One printed finger pair and one tool change |
| Hidden property | Brake arm spring preload |
| Author | Yuan Liu |

## 1. Scenario
A fixed dark cylinder represents the rim on a compact repair stand. The tool
station has a 250 by 220 mm opening. Two 72 g brake arms pivot 74 mm apart.
A 12 g holder swings on the right arm. The 18 g bent guide has a 4 mm diameter pilot
and a shoulder. The holder bore is 5.4 mm in diameter and opens into a 2.4 mm slot.
The model assigns the 1.6 mm steel cable segment an effective mass of 5 g and a nominal
reach of 44.4 mm. It pivots at the pilot and slides through the left arm until it runs
out of slack. The two arm hinges, holder hinge, compliant housing joint, cable pivot and
sliding eye are declared under the brake joint root.

## 2. Goal sentence
Seat the bent cable guide in the swinging brake holder and leave it engaged after release.

## 3. Design intent
Coordinate a moving slotted plate, a flexible housing and opposed spring loads in a narrow gap.

## 4. Why the stock gripper fails (measured)
The stock pads grip the upright bend but leave the swinging holder unsupported.
The guide passes beside the holder as the arm springs open. On the 0.5.0 public scene,
the stock control reached a minimum radial error of 12.04 mm. A separate
flat-blade control approached from the side and reached 8.23 mm.
Both completed their moves without reaching the required radial error below 0.95 mm.

## 5. Tool structure
Open set. The reference changes from the stock fingers to a single printed
finger pair for the brake assembly. It keeps that pair mounted through release.

## 6. Reference solution
The private package contains the program, the printed design, the reference
procedure and the controls.

## 7. Success predicates
Throughout the final 1 s, the tip depth must exceed 3.5 mm, the absolute axial gap must
stay below 0.25 mm, the outer radial error below 0.95 mm and the angle below 3 degrees.
Both arms must be open more than 2 degrees from vertical. All five parts must be detached
from the robot and move slower than 0.005 m/s and 0.1 rad/s between consecutive 30 Hz
poses. For the round cable, rotation measures the change in direction of its axis.
Spin about that axis leaves both cable ends and the collision shape in place.
A robot or tool contact counts when the pair’s peak sum of normal force magnitudes
(`F`) exceeds 0.05 N. Opposing contact forces can cancel in the average net force (`N`)
while the tool still grips a part. Require dynamic parts, gravity, all six joints enabled
and no undeclared joints.

## 8. Stages
1. `seated` requires the final guide pose to meet the four fit limits.
2. `done` requires the full second of stable seating after release and physics integrity.

## 9. What varies between seeds
Stand x 0.38–0.42 m, y −0.04–0.04 m, swing stop 34–36 degrees, hidden preload 2–7.5 N.

## 10. Assets and licences
The stand, brake and workshop geometry are procedural (CC BY 4.0).
The platform supplies the Franka robot, tool station and Poly Haven
empty_warehouse_01 environment map (CC0 for the map).

## 11. Risks
The straight sliding cable cannot wrap around obstacles. The effective mass is 5 g,
the contact offset is 1 mm and the rest offset is zero. In a failed withdrawal on
0.5.0, the jaws opened less than commanded and a printed finger crossed the cable.
A reduced replay measured 3.24 mm of overlap. A separate obstructed joint move
jammed the tool against a brake arm while the cable stayed clear. The contact
point forces added to more than 1,000 N for 2.4 s. The average net force was lower.
Check the measured opening and whether a move reached its target.
The verifier checks fit and release at 30 Hz. It does not limit impact loads, inspect
every 240 Hz contact or test a subsequent braking cycle.
