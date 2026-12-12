# Glass into the shadow box

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Put the new glass pane into the shadow-box frame, down on its ledge.

The robot stands on a riser plate on a desk in a home office (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- On the desk, at (0.46, 0.14) ± 12/15 mm and turned between −30° and +30°, lies a shadow-box frame, face down; it
  does not move. Its walls (20 mm thick, 50 mm tall: their top at z = 0.830) stand round an opening 181 x 131 mm;
  inside, at the bottom, runs a ledge 10 mm wide all round, its top at z = 0.788.
- To the robot's right, on a felt mat (240 x 190 mm, its top at z = 0.785) at (0.40, −0.22) ± 10 mm, lies the new
  glass pane: 178 x 128 mm and 3 mm thick, 170 g, turned some way. It was just cleaned: a film of the cleaning fluid
  holds it to the mat until it is pulled off harder than the film holds; how hard is not reported.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the desk. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). A design can be a suction cup (see the printer's documentation): with the vacuum on it holds a part when its
  lip sits fully on a flat patch of it; how hard it holds grows with the lip's area.

Success is judged on the episode:

- **On the ledge:** at the end the pane lies in the shadow box on its ledge: its middle within 20 mm of the box's
  middle, its underside within 1 mm of the ledge, tilted at most 1.5°.
- **Never dropped:** the pane never touches the desk.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the pane,
  and it stays put (it moves at most 1 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the shadow box and the mat lie and how they are turned, where the pane lies on
the mat and how it is turned, and how hard the film holds it (hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the desk
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts
  the tool axis about the jaw axis, at most 75°. A flange tool is fixed to the hand: it turns with the wrist. A suction
  cup (`vacuum_cup` in a design) holds a part only after a seal check on a flat surface; `set_vacuum` turns it on and off.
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
