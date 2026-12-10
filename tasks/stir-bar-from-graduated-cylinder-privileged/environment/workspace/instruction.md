# Stir bar from a graduated cylinder

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the magnetic stir bar out of the graduated cylinder and put it on the tray.

The robot stands on a lab bench in a chemistry teaching lab (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A tall, narrow glass graduated cylinder on a blue hexagonal foot stands on the bench, held by a retort-stand clamp:
  it does not move. A white PTFE magnetic stir bar (a small rounded rod, slippery) lies on its bottom.
- A white tray with a low rim stands on the bench.
- A white tool-station cabinet with a black box on top (red rim stripes) stands next to the bench. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one
  of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Bar on the tray:** its centre is inside the tray's inner footprint and its lowest point at most 6 mm above the
  tray floor.
- **Glassware intact:** the robot and its tool never press on the cylinder with more than 25 N. The force is read from
  the contact log at 30 Hz, as the median over any 0.1 s window: a press that lasts counts, a single-step spike does not.
- **Released and still:** for at least the last 1 s of the episode the bar is on the tray, nothing of the robot or its
  tool touches it, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Never on the bench or the floor:** the bar never touches the bench or the floor.

None of these conditions holds at the start.

What differs from scene to scene: the cylinder's bore and depth and where it stands, the length of the stir bar and
its rotation, and where the tray stands.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.912), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange. A printed design must fit the printer's
  build volume (`printer.md`).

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
