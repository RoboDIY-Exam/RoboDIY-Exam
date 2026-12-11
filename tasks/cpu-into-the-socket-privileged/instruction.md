# CPU into the socket

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set the CPU into the motherboard's socket, its gold triangle on the socket's marked corner, and close the socket's load
plate.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A motherboard lies on an anti-static foam pad on the bench; it does not move. On it, in front of the robot, is an
  LGA socket: a recess 45.6 mm along x and 38.1 mm along y, its walls 2 mm tall round a bed of contact pins. Two keys
  stand out 1.5 mm from its long walls 8 to 11 mm from its −x end, the end marked with a gold triangle on the socket's
  corner. The socket's load plate (a steel frame 50 x 46 mm round a window 32 x 31 mm) is hinged at the socket's +x
  end and stands open past vertical (110°); closed, it lies on the socket's walls.
- Beside the robot, in front of it, lies a two-pocket plastic CPU tray. In its −x pocket lies a CPU: a substrate 45 x
  37.5 x 1.2 mm with a gold triangle in one corner and a notch in each long side near that end, under a heat spreader
  30 x 29 mm and 3 mm tall, 35 g in all. It lies flush with the tray's top with 0.4 mm round it in its pocket, its
  triangle toward −x or toward +x; the pocket's foam grips it until it is pulled harder than that. How hard the foam
  grips is not reported.
- The CPU goes into the socket only with its triangle at the socket's marked end: the keys go into its notches. Turned
  the other way it sits on the keys. The pins under it must not be hit: the CPU must not come down onto them faster
  than 0.15 m/s.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). A design can be a suction cup (see the printer's documentation): with the vacuum on it holds a part when its
  lip sits fully on a flat patch of it.

Success is judged on the episode:

- **CPU seated:** at the end the CPU lies in the socket: its middle within 0.5 mm of the socket's middle in x and in y,
  its underside within 0.3 mm of the pin bed, its triangle at the marked end (turned less than 2°), tilted less than
  1°.
- **Plate closed:** at the end the load plate is closed (open less than 3°).
- **Pins safe:** while it is over the socket (its middle within 5 mm of the socket's, its underside less than 1 mm
  above the pins), the CPU never comes down faster than 0.15 m/s.
- **Released and still:** for at least the last 1 s of the episode both hold, nothing of the robot or its tool
  touches the CPU or the plate, and the CPU is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the CPU never touches the bench, the board or the floor.

None of these conditions holds at the start (the CPU is in its tray and the plate open).

What differs from scene to scene: where the board and the tray lie, which way round the CPU lies in its pocket, and
how hard the foam grips it (hidden: it is not reported in either mode).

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
