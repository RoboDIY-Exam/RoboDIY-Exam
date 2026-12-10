# Take the red-capped tube from the full rack

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the red-capped tube out of the full rack and stand it in a well of the empty rack.

The robot stands at a lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A full rack of 15 mL tubes stands on the bench in front of the robot: 4 rows of 6, 21 mm apart (rows along y). The
  tubes are 16 mm across and 120 mm tall with their screw caps; the caps are 17.5 mm across with flat tops, so only
  3.5 mm lie between neighbouring caps. One tube, somewhere inside the rack (never at its edge), has a red cap; the
  others have blue caps and do not move. Each tube stands on the rack's base and passes through a top plate 60-68 mm
  above the bench.
- The red-capped tube (30 g) sits snugly in its well: it comes up only once the lift on it exceeds a small force. How
  snugly it sits is not reported.
- Beside it stands an empty rack with 2 rows of 3 wells, 18 mm across and 25 mm apart, of the same height.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).

Success is judged on the episode:

- **In the empty rack:** the red-capped tube stands in one of the empty rack's wells: its axis within 3 mm of the
  well's centre, its bottom within 5 mm of the rack's base, tilted less than 10°.
- **Released and still:** for at least the last 1 s of the episode it stands so, nothing of the robot or its tool
  touches it, no vacuum holds it, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the tube never touches the floor.

None of these conditions holds at the start.

What differs from scene to scene: where both racks stand, which inner place of the full rack holds the red-capped
tube, and how snugly it sits. The last is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the
  bench top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  narrower than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit.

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
