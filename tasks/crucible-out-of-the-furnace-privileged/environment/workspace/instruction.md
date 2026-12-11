# Crucible out of the furnace

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the crucible out of the hot pot furnace and set it down on the ceramic tile, upright.

The robot stands at an epoxy lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a top-loading pot furnace stands on the bench, its lid swung open behind it; it does not
  move. It is a drum 260 mm across, its top at z = 1.060, centred at (0.52, 0.10) ± 10 mm. Down its middle runs a well
  120 mm across. How deep the well is is not reported: its floor is 120 to 150 mm below the furnace's top. The well
  is hot: nothing of the robot itself may touch the furnace, only a tool may go in.
- On the well's floor, in its middle (± 3 mm), stands a porcelain crucible with a melt in it: a flared body 32 mm
  across at its foot and 44 mm across at its top, 45 mm tall, under a flat flange 60 mm across and 3 mm thick
  (0.18 kg).
- On the bench to the robot's right lies a ceramic tile (100 x 100 mm, 10 mm thick) at (0.40, −0.22) ± 12 mm.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm).

Success is judged on the episode:

- **On the tile:** at the end the crucible stands on the tile: its foot within 1 mm of the tile's top, its middle
  within 30 mm of the tile's middle (in x and in y), tilted at most 5°.
- **Never spilled:** the crucible never tilts more than 15° (the melt).
- **Robot kept off the furnace:** nothing of the robot itself ever touches the furnace (a tool may).
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the
  crucible, and it stays put (it moves at most 1 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the furnace and the tile stand, where the crucible stands in the well (± 3 mm),
and how deep the well is (hidden: it is not reported in either mode; while the crucible is in the well, neither is its
height).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis, at most 75°. A flange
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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
