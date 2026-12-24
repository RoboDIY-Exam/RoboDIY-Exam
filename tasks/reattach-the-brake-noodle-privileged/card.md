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
A 12 g holder swings on the right arm. The 18 g
bent guide has a 4 mm diameter pilot and a shoulder. The holder bore is 5.4 mm in diameter
and opens into a 2.4 mm slot. A 0.70 g steel cable segment has a 1.6 mm diameter and a
44.4 mm nominal reach. It pivots at the pilot and slides through the left arm until it runs out
of slack. The two arm hinges, holder hinge, compliant housing joint, cable pivot and sliding
eye are declared under the brake joint root.

## 2. Goal sentence
Seat the bent cable guide in the swinging brake holder and leave it engaged after release.

## 3. Design intent
Coordinate a moving slotted plate, a flexible housing and opposed spring loads in a narrow gap.

## 4. Why the stock gripper fails (measured)
The stock pads grip the upright bend but leave the swinging holder unsupported.
The guide passes beside the holder as the arm springs open. On the public scene,
the stock control reached a minimum radial error of 11.85 mm. A separate
flat-blade control approached from the side and reached 8.44 mm.
Both completed their moves without reaching the required radial error below 0.82 mm.

## 5. Tool structure
Open set. The reference changes from the stock fingers to a single printed
finger pair for the brake assembly. It keeps that pair mounted through release.

## 6. Reference solution
The private package contains the program, the printed design, the reference
procedure and the controls.

## 7. Success predicates
Depth > 3.5 mm, absolute axial gap < 0.25 mm, outer radial error < 0.82 mm, angle < 3 degrees.
At entry require opening at most 0.2 mm above the minimum in the previous 0.15 s.
Maintain contact with holder or guide for 0.15 s with jaw span variation at most 0.2 mm while
seated. Stay seated through release. For the last 1 s require no robot contact, both arms more than
2 degrees from vertical and all parts slower than 0.005 m/s and 0.1 rad/s as measured from consecutive 30 Hz poses. Require dynamic parts, gravity,
all six joints enabled and no undeclared joints.

## 8. Stages
1. `held_seated` requires continuous seating with contact and limited jaw motion.
2. `done` requires the held seat to survive withdrawal and settling with physics integrity.

## 9. What varies between seeds
Stand x 0.38–0.42 m, y −0.04–0.04 m, swing stop 34–36 degrees, hidden preload 2–7.5 N.

## 10. Assets and licences
The stand, brake and workshop geometry are procedural (CC BY 4.0).
The platform supplies the Franka robot, tool station and Poly Haven
empty_warehouse_01 environment map (CC0 for the map).

## 11. Risks
A straight sliding cable segment can transmit lateral loads but cannot wrap
around obstacles. Fast contact at the finger edge can separate the simulated
cable pivot anchors temporarily. In a side-entry trial the palm also braced
against the rim. In one additional reference test the holder opening
jumped 3.16 mm in a single physics step. The guide and lower lip briefly
overlapped by 2.59 mm and the attempt failed. The verifier checks seating and release from 30 Hz poses
and contacts. It does not limit impact loads, check every 240 Hz contact
or test a subsequent braking cycle.
