# Loosen guarded pipe unions

| Field | Value |
|---|---|
| Setting and robot | Industrial, one fixed Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX CPU dynamics at 240 Hz, TGS |
| DIY | Two printed tools, two changes |
| Hidden property | Thread hand and friction torque of each union |
| Author | Cheng Wan |

## 1. Scenario

Two 50 g brass hex nuts, 26 and 30 mm across the flats, sit in wells 64 mm in diameter.
Each has six collision sectors around a real central bore and a red witness mark. The 12 mm
risers join above the arm's workspace. Each 12 mm tall nut turns on a declared vertical
revolute joint on a fixed base. A seat stop allows 0.3 degrees of play. A capped dissipative
drive resists rotation. This represents the turning part of loosening a captive union.
It omits axial travel, thread pitch, fluid pressure and separation.

## 2. Goal sentence

Loosen both pipe unions by one full turn each without overloading the manifold, then withdraw.

## 3. Design intent

Access is limited by a pipe passing through each nut. Unlike a fastener with an exposed
end, the pipe has no free end in the workspace. Each seat needs a separate direction check.
One short turn cannot complete the job.

## 4. Why the stock gripper fails (measured)

On the public scene the top of the smaller nut is 53.8 mm below the guard rim.
The stock hand approached the pipe from the side in two flat alignments and with a
30 degree tilt. All three approaches stopped on contact with the pipe. With the tilt,
the palm touched the pipe while the fingertips were still about 93 mm above the nut.
Neither nut turned. The peak three-frame median load was 57.1 N, below the 150 N limit.
A closed head also left both nuts at zero degrees.

## 5. Tool structure

The two sizes have separate printed flange tools. Only stock fingers and the common printer
are available initially. No tool change back is required.

## 6. Reference solution

The maintainer package contains the private program and designs.

## 7. Success predicates

Each nut must finish at least 360 degrees from its starting angle in its loosening direction.
Reverse motion subtracts from that turn. Either nut may go first. For each recorded frame take
the largest robot or tool contact force on a guard or pipe. The median in every three consecutive
frames at 30 Hz must be at most 150 N. During the last 1.0 s, neither the arm nor its tool may
touch the two nuts, guards or pipes. Both nuts must stay below 0.10 rad/s angular speed and
0.01 m/s linear speed throughout that second.

The record must be continuous. Both moving parts must remain dynamic with gravity enabled
and exactly the two declared revolute joints.

## 8. Stages

One union turns 90 degrees in the loosening direction, one reaches 360 degrees, both reach
360 degrees, and the final state satisfies every predicate.

## 9. What varies between seeds

The manifold shifts by up to 3 mm in x and 2 mm in y. The rim is 0.966–0.970 m above the
floor. Initial nut yaw varies from −25 to +25 degrees. Each joint can be left or right
handed, with resistance from 0.35 to 0.65 N m. The hidden values are independent.

## 10. Assets and licences

Procedural scene geometry and the platform tool station. The platform supplies the CC0
ambientCG Metal009 texture and the Poly Haven University Workshop sky.

## 11. Risks

Body contact can occur away from the fingers, especially when the wrist approaches a
riser. The load rule covers arm links. A rotating witness mark can disappear behind a
guard, so the agent can select fixed views of both wells.
