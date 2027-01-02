# Repair a keyboard space bar

| Field | Value |
|---|---|
| Setting and robot | Electronics bench, one Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz, TGS |
| Budget | Two prints, 780 s including printing |
| Hidden properties | Post grips, pilot heights, pad backing on each insert, loose end and wire alignment |
| Author | Yunbei Zhang |

## 1. Scenario

Three ribbed posts hold a hollow keycap. The middle post operates the switch. A steel equaliser wire links two sliding end inserts. One tip has escaped. Each replacement insert has a narrow cantilevered cheek and a pilot that fits inside the cap. The bench has a service cradle, millimetre scales, inspection cameras and a switch lamp.

The cap is free. Three spring slides guide the posts against physical stops. Six lateral spring slides carry the friction ribs. Two additional vertical spring slides represent flexure of the split pilot clips. Each clip carries one of two identical service pads. The insert body supports the other. One cylindrical joint represents the two wire bearings. The catches, ribs, windows and sockets transmit force by contact. No part seals to suction.

## 2. Goal

Repair the sticking space bar and demonstrate that it works from both ends.

## 3. Design intent

The switch can light even when the bar fails to track at one end. The cap conceals the wire alignment and the unequal pilot heights. The support under each pair of replacement pads is enclosed. Light pressure moves the spring pad relative to its shoulder before a hard stop takes the load. Cameras and scales show the exposed parts and their travel. The wrist senses resistance, but opposing loads on the skirt can cancel.

## 4. Stock gripper

The stock control tests whether the unmodified hand can remove the cap intact in the limited space around it.

## 5. Tool choice

Open design. The print budget applies to distinct designs. Remounting a design is allowed.

## 6. Reference

The reference program, designs and service sequence are private.

## 7. Acceptance

- Leave the cap released on the cradle, legend up, centred within 4 mm per horizontal axis and within 0.6 mm of support height. Level means within 5° here and on the board.
- Both tips must overlap their windows by at least 1.5 mm and be within 1 mm of centre vertically. With the cap parked, each bare insert must travel at least 3 mm while the other travels at least 2 mm. Both return within 0.5 mm of home.
- Release the fitted cap up with each socket within 0.6 mm of its shoulder vertically and 0.8 mm per horizontal axis of its post.
- Test both top dots within a 6 mm radius. The switch and opposite dot must travel at least 2 mm together. Up means lamp off and both dots within 0.6 mm of home. End fitted, up, engaged, still and released for a full second.

Each test loads just one point through the return. Either end may go first. A lost seat cancels the fitted tests. Lost wire engagement cancels both pairs. Release requires clear tools and robot, vacuum off and no attachment. A dropped part or permanent damage fails the job.

## 8. Stages

Cap in cradle → bare inserts tracked → three sockets seated → done.

## 9. Variation

The jig location, individual post grips, pilot heights, independent pad backing, loose side, escape distance and window alignment vary. The clips bound the axial travel. White witness bands on the two tips show their progress into the windows. The wire and posts move under physical loads.

## 10. Assets and licences

Task geometry and markings are original (CC BY 4.0). The bench and bay use the router example's procedural materials, Poly Haven warehouse HDRI and concrete (CC0), and platform NVIDIA SimReady shelving, totes and drums under their NVIDIA asset terms. The platform supplies the robot and station.

## 11. Risks and feedback

The work order gives the warning and failure loads. Yellow marks the end at risk of a torn stop, broken window cheek, split anti-rattle sleeve or buckled pilot support. Turquoise tubing covers the straight runs at the two wire ends. Side loads on each run include both jaws. Violet marks flex or load on the split pilot clip before it creases. Cyan warns of skirt compression. Pink indicates pressure outside the top test areas or on both at once. Red indicates a displaced socket. Warning lights remain visible briefly after unloading.

The force limits are engineering estimates for aged mouldings. Rigid contacts approximate flexible plastic. Some small bodies use increased mass or inertia for stability. Damage is permanent even when no fracture is visible.
