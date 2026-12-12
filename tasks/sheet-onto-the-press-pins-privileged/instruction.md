# Sheet onto the press pins

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the top sheet off the stack and lay it on the press's die, its two holes over the die's two locating pins.

The robot stands on a steel fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- To the robot's right (toward −y) a stacking fixture stands on the bench: a steel pallet plate (280 x 210 mm, 20 mm
  thick) at (0.44, −0.24) ± 12 mm, turned ± 4°, with a stack of blank aluminium sheets on it and an angle guide (30 mm
  tall) at each of the stack's corners. Each sheet is 220 x 150 mm and 1.5 mm thick (oiled aluminium, 134 g), its long
  side along the pallet's x, with two holes 8.5 mm across on its long centre line, 85 mm either side of its middle.
  The top sheet's top face is at z = 0.8335; the guides stand 16.5 mm above it and 2 mm clear of its edges, so it
  cannot be slid off the stack, only lifted. An oil film sticks it to the sheet under it until it is pulled off harder
  than that; how hard is not reported (between 4 and 6 N). The stack under it does not move.
- To the robot's left (toward +y) stands a press: its die (a steel block 250 x 170 mm, its top at z = 0.830) at
  (0.48, 0.24) ± 12 mm, turned ± 6°, with two locating pins (6 mm across, 12 mm tall, their tips coned) on its long
  centre line, 85 mm either side of its middle. The press's frame and ram are high above the die (out of the way).
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). A design can be a suction cup (see the printer's documentation): with the vacuum on it holds a part when its
  lip sits fully on a flat patch of it; how hard it holds grows with the lip's area.

Success is judged on the episode:

- **On the pins:** at the end the sheet lies flat on the die over both pins: its underside within 0.5 mm of the die's
  top, tilted at most 1°, each of its holes' middles within 1.25 mm of a pin's axis.
- **Never on the bench:** the sheet never touches the bench (dropped or dragged).
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the sheet,
  and it stays put (it moves at most 1 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the stacking fixture and the die stand and how they are turned, where the top
sheet lies in its guides (± 1.6 mm), and how hard the oil film sticks it (hidden: it is not reported in either mode).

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
