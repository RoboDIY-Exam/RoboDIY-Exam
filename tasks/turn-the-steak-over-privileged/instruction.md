# Turn the steak over

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Turn the steak in the skillet over, so that its seared (brown) side faces up, and leave it lying flat in the skillet.

The robot stands on a pedestal in a restaurant kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX:
real contacts, gravity on), at the cooking island, facing north (+y).

- On a burner stands a skillet: a flat floor 280 mm across, a flared wall 40 mm tall to 324 mm across, the handle toward
  +x; 1.8 kg, a free body on the grate (not fixed).
- In it lies a thick round steak: 110 mm across, 25 mm thick, its edges chamfered 4 mm, 260 g. Its seared (brown) side
  is down; its raw (red) side is up.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands to the robot's right, slightly behind it.
  The robot starts with its stock fingers (T00). At the station the robot gets the stock fingers back
  (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Turned over:** at the end the normal of the steak's raw face points more than 155° away from up (the seared side
  faces up).
- **Flat in the skillet:** at the end its centre lies within the floor's radius minus 30 mm of the skillet's axis, and
  its lowest point is at most 6 mm above the floor.
- **Stayed in the skillet:** during the whole episode the steak touches nothing but the skillet, the robot and its tools.
- **Skillet in place:** the skillet moves less than 30 mm and never tilts more than 5°.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the steak or
  the skillet, and the steak is still (speed below 1 cm/s).

None of these conditions holds at the start.

What differs from scene to scene: the skillet's place on the burner (within 20 mm) and the steak's place in it (within
25 mm).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (−3.60, −13.04, 0.86), on its
  pedestal, and the robot faces +y (north). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` they close along world (−sin ψ, cos ψ, 0). Because the
  robot faces +y, its wrist is mid-range at `yaw_deg` near 90: `move_hand` accepts a yaw within 170° of 90 (that is, any
  yaw except −100…−80). `tilt_deg` (|tilt| ≤ 75) tilts the tool axis about the jaw axis: at yaw ψ, a positive tilt leans
  the tool's lower end toward (cos ψ, sin ψ, 0) and raises the tool's +x side. There is no roll: the jaw axis stays
  horizontal.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests; a long move combined with a large turn may not be
  trackable, so turn in place in steps. How far the wrist can turn at one place is limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange; they open to 80 mm. A finger tool's jaw
  drive pushes with up to its force limit in either direction (closing or opening); long fingers are derated by their
  lever (printer.md).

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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up. The robot then holds
  still for 2 s, and the state it ends in is judged.

## Rules

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
