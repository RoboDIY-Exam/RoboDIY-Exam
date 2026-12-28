# Injection tray: drawer, vial, crimp cap and swab jar

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Lay out the injection tray. Put the orange-capped vial in the tray ring, open and upright. Put its cap in the sharps bin and the swab roll in the kidney dish. Leave the drawer and jar closed.

### At the bench

The drug cabinet has a smooth drawer front with a lip along its lower edge. Inside are nine vials in a foam box, with tall divider pins between them. The marked vial has an orange cap. The other caps are blue or grey. The dark decapping block has a base plate, a round seat mark, a back stop and a steel fork open toward the robot. The yellow sharps bin is beside it.

The steel jar has a narrow bore and a flush lid with a paper label. There is a teal lid mat beside it. A cotton swab roll lies inside. The tray has a white vial ring and a kidney dish. The tool station stands beside the bench. Tools must fit through its 250 × 150 mm opening.

The fixtures on the bench can shift between scenes. The tool station stays in place. The cabinet angle, the marked cell, the other cap colours and the label angle can vary. In standard mode the closed lid hides the roll. The cameras show contact surfaces. The wrist reports force and torque. The jaws report their actual opening. Opposing jaw forces can cancel at the wrist. Both modes hide the backing position, binding position and tightness, and the three material or release strengths.

### Handling limits

Damage is permanent. A material fails or a catch releases when the measured load is over its limit for most of a 0.1 s interval. Robot and tool loads add the net push from each contacting link. A squeeze counts both jaws. An engagement below the damage limits can be released and tried again.

- **Drawer.** The runners start moving above a hidden outward pull of 12–28 N. An internal strap backs a 40 mm wide strip of the lip. The three crown pads look alike. The pad over the strap feels firm and the others yield. While the drawer sticks, more than 8 N outward on the lip outside the backed strip tears its seam and jams the drawer.
- **Crimp.** The fork bears down on the vial shoulder. The crimp releases above a hidden upward pull of 30–45 N. The load through it is the smaller of the upward load on the cap and the downward load from the fork. An uneven pull can twist the wrist. The glass supports the curl out to a radius of 6.5 mm. Multiply the load through the crimp by the distance the upward force acts beyond that radius. Above 0.055 N·m the curl tears and the crimp stays stuck.
- **Skirt and glass.** More than 12 N of robot or tool load across the orange cap, perpendicular to its axis, creases the skirt. A dark line appears. A crimp still on the vial jams. More than 10 N of direct robot or tool load on the marked glass neck and mouth chips the glass and leaves a dark line. Any vial breaks above its hidden glass strength of 68–92 N. This limit covers the total robot and tool load on that vial. Load on the separate orange cap counts on the cap.
- **Swab.** The position and tightness of the blue binding are hidden. Its recessed waist is visible in the open jar and feels narrower than bare cotton. More than 4 N of robot or tool load on the exposed cotton splits the outer wrap. More than 14 N on the whole roll crushes it. Either leaves loose blue tails.
- **Lid.** The jar rim supports the lid. On the mat, its thin underside diaphragm bears the load first. The wrist can feel this contact. More than 8 N inward along the lid axis on the diaphragm buckles it and exposes a red mark on top. Its weight contributes to this load.

### Conditions for success

- **Vial.** Once the crimp has released, the marked vial must stay within 20° of upright. The cap counts as off once the centre of its lower edge has moved more than 6 mm up or more than 12 mm sideways from its fitted position on the vial. It then stays counted as off. At the end the open vial must stand within 3 mm of the ring axis, with its bottom within 2 mm of the tray floor and tilt at most 5°.
- **Cap.** Its centre must finish within 45 mm of the bin centre along both x and y. Its height must be between 2 mm below and 60 mm above the bin floor, inclusive.
- **Swab.** Its centre must finish strictly inside the dish outline. Its height must be between 2 mm below and 20 mm above the dish floor, inclusive.
- **Lid.** Its underside must finish within 1 mm of the seat height. Its centre must be within 2.5 mm of the jar axis and its tilt at most 1.5°.
- **Drawer and neighbours.** The drawer must finish within 3 mm of fully shut in either direction. Each of the other eight vials must finish in its original cell, within 5 mm of its place sideways and in height, tilted at most 10°.
- **Bench and floor.** No vial, cap, lid or swab may touch either surface at any time. This includes the cap while still on the vial. A touch counts as soon as the net contact force reads above 0.05 N for the orange cap or swab, or above 0.5 N for another part. Even a brief touch above the limit fails the episode. Picking the part up again cannot undo it.
- **Final hold.** Keep every final placement for the entire last 1 s. Each of the 13 parts, including the drawer, must stay within 2 mm of its position at the start of that second. Nothing may be attached to the robot or tool. Their total contact load on each part must stay within the same touch limits.
- **Physics.** At the end, all parts must respond to forces and gravity. The only allowed joints on them are the drawer slide, drawer catch, cap crimp and temporary lid suction. Suction must be released at the end.

The progress display follows the milestones below in order. You may do the jobs in any order the scene allows. The order affects progress only.

1. Drawer at least 100 mm open. A vial seated in the block also establishes drawer access.
2. Marked vial within 3 mm of the block mark sideways and in height, tilted at most 5°. Release of the crimp also establishes seating.
3. Cap in the sharps bin.
4. Lid underside lifted more than 5 mm above the rim.
5. Swab in the kidney dish.
6. Lid back on the jar.
7. Open vial in the tray ring.
8. Drawer shut.

### Robot conventions

Distances are in metres, time in seconds and angles in degrees. World z points up. The robot base is at (0, 0, 0.812) on the riser. Bench height is 0.80 m. Quaternion order is (w, x, y, z).

`move_hand` moves the tool's working point (TCP). For the stock fingers this is the centre between the pads. A printed design sets it with `tcp_mm`. For a finger pair it lies on the hand axis at that height. The tool points down at zero tilt. At zero yaw the jaws close along world y. At 90° they close along world x. At yaw ψ the tool's x axis points along (cos ψ, sin ψ, 0). Tilt turns the tool about the jaw axis. A flange tool turns with the wrist.

The hand takes the shorter turn to the requested yaw. If the wrist stop intervenes, the reply reports an alternate turn or explains why the move could not start. The stock fingers open to 80 mm. The hand and tool geometry are in the inventory. Jaw commands set an opening. When a surface blocks the jaws, the force grows with the gap between commanded and actual opening, up to the tool's force limit. This applies in both directions.

## How you control the robot

The robot is a service of this episode. In your shell, `./robot <command>` sends one request and prints the reply
(`./robot --help`); in Python, `robot_client.connect()` returns an object with the same methods (`api_reference.md`),
and `python3 run_program.py my_program.py` runs a program `run(api)` that uses them. The simulation advances only while
a request runs: between requests the world stands still, however long you think.

- Sensing: `./robot observe` returns the joint angles, the tool's working point (TCP), the jaw opening, the mounted
  tool and the wrist force/torque. `./robot look` saves images, depth images, intrinsics and poses of the cameras
  (the fixed cameras of the cell and `wrist`, on the hand; `./robot spec` lists them). In this episode `./robot observe` also reports the exact poses and sizes of the objects and fixtures (`objects`, `fixtures`).
- Acting: `./robot move_hand X Y Z` moves the TCP in a straight line (`--stop N`: a guarded move that stops when the
  tool touches something with more than N newtons); `move_joints`, `set_jaws`, `set_vacuum`, `wait`.
- Tools: `./robot request_tool T00` mounts the stock fingers; `./robot request_tool D:<name>` uploads
  `designs/<name>/`, has the station print it (the first time) and mounts it. A print can take 15 minutes of wall
  time: give the command a long timeout. If a command is cut off, its request still completes, and the next request
  waits for it.
  `./print_check.sh designs/<name>` checks a design with the same printer first, for free. `printer.md` says how to
  design a tool.
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up, or at the first request
  after its simulated time is used up (`time_s` in `./robot observe`). The robot then holds still for 2 s, and the state
  it ends in is judged.

## Rules

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1200 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
