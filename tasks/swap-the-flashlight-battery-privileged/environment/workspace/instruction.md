# Swap the flashlight battery

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the dead cell out of the flashlight into the bin, then put the new cell in, its + end down.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a flashlight stands head down in a stand on the bench, its tail cap off; neither moves. Its
  head (38 mm across) sits in the stand; above it the body tube, 24 mm across, rises to its open rim at z = 0.930. Its
  bore, 17 mm across (widening to 20 mm in the last 2 mm at the rim), runs 95 mm down to the contact in the head.
  The flashlight stands at (0.50, 0.04) ± 12 mm.
- In the bore stands the dead cell: an AA cell, 14.5 mm across and 50.5 mm long (its + end a nub 5.5 mm across and 1
  mm tall, its − end a flat face), 23 g, + end down on the contact, so its − end is 44.5 mm below the rim. Corrosion
  holds it in until it is pulled harder than that; how hard is not reported (between 1.5 and 4.0 N).
- Beside the robot, in front of it, the new cell stands in a stand (a plate with a ring 18 mm tall round the cell), −
  end up, at (0.46, −0.14) ± 10 mm; its − end is 50.5 mm above the stand's plate (32.5 mm above its ring). Further
  along, a small bin (70 x 60 mm, 45 mm tall, open at the top) at (0.62, −0.12) ± 10 mm.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). A design can be a suction cup (see the printer's documentation): with the vacuum on it holds a part when its
  lip sits fully on a flat patch of it; how hard it holds grows with the lip's area.

Success is judged on the episode:

- **Dead cell in the bin:** at the end the dead cell lies in the bin.
- **New cell in:** at the end the new cell stands in the flashlight on the contact: its + nub within 1.5 mm of the
  contact, its axis within 1 mm of the bore's axis, upright (tilted at most 3°) with its − end up.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches either
  cell, and the new cell stays put (it moves at most 1 mm).
- **Nothing dropped:** neither cell ever falls below the bench's top.

None of these conditions holds at the start.

What differs from scene to scene: where the flashlight, the new cell's stand and the bin stand, and how hard the
corrosion holds the dead cell (hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 500 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
