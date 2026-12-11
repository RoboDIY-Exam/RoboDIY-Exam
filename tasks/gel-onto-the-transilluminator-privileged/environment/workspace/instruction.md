# Gel onto the transilluminator

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Slide the agarose gel out of its casting tray onto the transilluminator's glass.

The robot stands on a riser plate on a lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A UV transilluminator (240 x 200 x 60 mm) stands on the bench; it does not move. Its top is a glass plate 210 x
  170 mm, from its end toward the robot (−x), centred across it.
- Against that end stands a gel casting tray on a stand; neither moves. Its floor is level with the glass (0.5 mm
  above it); its acrylic walls, 12 mm tall and 3 mm thick, close its back (toward the robot) and both sides, and its
  far end (+x) is open where it meets the glass. Inside, it is 110 mm long and 78 mm wide.
- In the tray lies a freshly run agarose gel (100 x 70 x 6 mm, 45 g): 5 mm from the back wall and 4 mm from each side
  wall. It is soft and slippery: it cannot be pinched, and the robot and its tools must never press on it harder than
  20 N. It sticks to the tray's floor until it is pushed harder than its hold; then it slides. How hard it sticks is
  not reported.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm).

Success is judged on the episode:

- **Gel on the glass:** at the end the gel lies flat on the glass: all of it on the glass, its underside within 2 mm of
  the glass, tilted less than 5°.
- **Gel not crushed:** the robot and its tools never press on the gel with more than 20 N (the median over any 0.1 s of
  the 30 Hz contact log, all their contacts on it summed).
- **Released and still:** for at least the last 1 s of the episode the gel is on the glass, nothing of the robot or its
  tool touches it, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the gel never touches the bench or the floor.

None of these conditions holds at the start (the gel is in its tray).

What differs from scene to scene: where the transilluminator and the tray stand, and how hard the gel sticks to the
tray (hidden: it is not reported in either mode).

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
