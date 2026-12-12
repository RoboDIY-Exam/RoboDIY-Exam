# Drive out of the bay

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Pull the failed drive (its amber light on) out of the server's front bay onto the service tray.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a 2U server stands on the bench, its front toward the robot at x = 0.60 ± 10 mm (its middle
  at y = 0.06 ± 15 mm); it does not move. Its front holds four drive bays side by side, 92 mm apart, their floors at
  z = 0.810. One drive shows an amber light: it has failed (which one changes from scene to scene); the others show
  green.
- Each drive sits in a sled (120 mm long, into the bay, 76 mm wide, 18 mm tall; 300 g) flush with the server's front,
  in a bay 78 x 20 mm. A latch holds the sled in until it is pulled out harder than the latch holds; how hard is not
  reported (between 8 and 14 N). The sled's pull tab is a small flat lever, 10 mm wide and 2 mm thick, standing out 12
  mm from the sled's top front edge, its top flush with the sled's top; a slot 4 mm (front to back) by 6 mm goes
  through it, its middle 5 mm out from the sled's front. The tab's top is coated and slippery. Beside each tab, 3 mm
  off its sides, two guards (12 mm wide, standing out 14 mm from the server's front) start 1.5 mm above the sled's
  top.
- In front of the server, level with the bays' floors (its top at z = 0.810), a service tray (190 mm deep, 400 mm
  wide) takes the sled when it comes out.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm).

Success is judged on the episode:

- **On the tray:** at the end the failed drive's sled lies on the tray, out of its bay: its back edge at least 5 mm in
  front of the server's front, its bottom within 1.5 mm of the tray, tilted at most 3°.
- **Never dropped:** the sled never touches the bench.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the sled,
  and it stays put (it moves at most 1 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the server stands, which drive has failed, and how hard its latch holds
(hidden: it is not reported in either mode).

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 300 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
