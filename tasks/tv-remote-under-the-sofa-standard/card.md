# TV remote under the sofa

| Field | Value |
|---|---|
| Setting / robot | Living room (BEHAVIOR-1K `Merom_1_int`, room `living_room_0` only, its armchair removed); Franka Panda, one arm, fixed base on a 0.30 m pedestal, facing +x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house, the sofa and the coffee table are BEHAVIOR-1K assets, the remote, the tray and the sofa's feet are the task's own |
| DIY | ×1 (`hook200`); 2 tool changes, with a change back to the stock fingers |
| Hidden property | where the remote lies under the sofa (no pose until it is out; found by contact) |
| Author | Yunbei Zhang |

## 1. Scenario
The BEHAVIOR-1K sofa `sofa_xhxdqf` (the house's own, scale as in the house) is loaded again 66 mm higher and stands on six
58 mm feet (the task's own, fixed; declared scene edit: the stock model sits 19 mm above the floor, so nothing could be
under it); its front edge is at y = 8.786 and the gap under it about 60 mm. It is a dynamic part (it must not be pushed
more than 30 mm). The TV remote (the task's own: 180 × 48 × 18 mm, 0.12 kg, a smooth case, μ 0.3 with friction combine
`min`, so a fingertip pressed on top can never out-pull the floor) lies on the floor under it. The coffee table
`coffee_table_fqluyq_0` (top z 0.387) carries a rimmed tray (the task's own: outer 244 × 100 mm, inner 236 × 92 mm, rim
16 mm, floor 2 mm, 0.35 kg, μ 0.6 combine `min`): the remote fits only within about ±14° of its long axis. The arm stands
on a 0.24 × 0.24 × 0.30 m pedestal at (3.02, 8.16), its base turned to face +x (so the hand's yaws for the sofa side and for
the tray behind the robot are all within the API's range); the tool station (opening 500 × 500 mm: the rake is 235 × 200
mm) is south-west of it at (2.55, 7.80). The armchair `armchair_qplklw_0` is removed (it loads sunk into the floor). No
declared mechanism.

## 2. Goal sentence
"The TV remote slid under the sofa, out of sight. Put it in the tray on the coffee table."

## 3. Design intent
Search by contact through a clearance the hand cannot enter: a tool must be long (reach 200 mm under the sofa with the
hand outside), low enough to pass over the remote under a 60 mm gap, and wide enough to sweep a lane per pass; whether
it has caught the remote is learned only from contacts and from the remote showing up. Then a change back to the stock
fingers, a carry round the arm's base and a placement aligned with a narrow tray.

## 4. Why the stock gripper fails (measured in the original setup)
The hand does not fit under the sofa; the stock fingertips reach about 110 mm under the front edge, short of the
remote's far side (135–185 mm), and pressing on the smooth case from above cannot drag it. `controls/stock_only.py`:
tilted and straight fingertip pushes and drags on three lanes. A sturdier rake (`controls/wrong_tool.py`: an 18 mm shaft
and a 48 mm bar) does not fit between the remote and the sofa's underside.

## 5. Tool structure
Open set. T00 → `hook200` (PA12 flange tool: a vertical shank, a 235 mm shaft 6 mm tall and a 200 mm bar hanging 12 mm;
TCP = the bar's underside centre, 219 mm ahead of the flange and 234 mm below it) → T00 (change back). Recovery: a drop
that stops high means the remote lies under the shaft: the lane is shifted sideways and swept again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
In the tray (touching only the tray), inside (the whole footprint inside the tray's inner rectangle), resting (underside
within −2…+5 mm of the tray's floor, tilt < 8°), released and still for the last ≥ 1 s, tray stays (< 25 mm, < 10°,
touching only the table), sofa stays (< 30 mm), cleared (at some moment the whole footprint in front of the sofa's edge),
physics integrity.

## 8. Stages
Remote in sight (its centre ≥ 20 mm in front of the edge) → cleared → lifted (50 mm above the floor) → in the tray →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(200 + 7 · seed)`). Hidden: the remote's centre x U(2.42, 2.74), depth behind the front
edge U(136, 150) mm, turn ±U(5, 15)°. Varies: the tray's offset (±12 mm in x and y) and turn U(76, 110)°.

## 10. Assets and licences
The house `Merom_1_int`, the sofa and the coffee table are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence:
downloaded by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The remote, the
tray, the sofa's feet, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The
Franka Panda is the robot of the platform.

## 11. Risks
The sofa is dynamic on six small feet: it must settle on them at the start. The sweep relies on guarded moves near the
floor (the TCP goes 4 mm below the floor's top on a drop, which the floor stops). The carry turns the hand by about 250°
in all while the arm swings round its base; a waypoint whose yaw falls behind the robot is moved to the API's edge.
