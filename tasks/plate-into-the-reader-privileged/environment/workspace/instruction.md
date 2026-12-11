# Plate into the reader

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Put the 96-well plate into the plate reader's drawer, A1 corner first as marked, and close the drawer.

The robot stands on a riser plate on a lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A microplate reader (300 x 260 x 105 mm) stands on the bench; it does not move. Its drawer is out, in front of it: a
  carrier 150 x 110 mm whose recess fits a standard plate with 0.7 mm to spare all round at its floor (its walls, 6 mm
  high, flare to 2 mm at the top), cut through at the middle of both long sides by finger notches 40 mm wide. A red
  mark in the recess's corner toward the robot and to its left (-x, +y) shows where A1 goes.
- The drawer slides back into the reader (150 mm) only while it is pushed harder than its slides' friction, and stays
  where it is let go; closed, its front lip (25 mm high) is flush with the reader's front. How hard it slides is not
  reported.
- A 96-well plate (127.8 x 85.5 x 14.4 mm, 60 g, its A1 corner tagged red) lies flat on the bench beside the reader,
  turned a little. It is wider than the stock fingers open (80 mm), whichever way it is taken.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm).

Success is judged on the episode:

- **Plate in the drawer:** at the end the plate lies in the recess: its middle within 2 mm of the recess's middle in x
  and in y, its underside within 1 mm of the recess's floor, A1 where it is marked (turned less than 3°), tilted less
  than 3°.
- **Drawer closed:** at the end the drawer is pushed in at least 147 of its 150 mm.
- **Released and still:** for at least the last 1 s of the episode both hold, nothing of the robot or its tool touches
  the plate or the drawer, and the plate is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the plate never touches the floor.

None of these conditions holds at the start (the drawer is out and empty).

What differs from scene to scene: where the reader and the plate stand, how the plate is turned, and how hard the
drawer slides (hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the
  bench top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with `yaw_deg =
  90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's width),
  point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is fixed to
  the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  narrower than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit; stopped by something while opening, they push outward the same way.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
