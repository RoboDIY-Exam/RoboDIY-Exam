# Eject the SIM tray

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Eject the SIM tray from the phone in the service clamp, pull it out and put it in the parts dish.

The robot stands at an ESD workbench in an electronics service cell (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A phone (150 × 8.5 × 72 mm) stands on its long edge in a service clamp on the bench; it does not move. In its top
  edge sits the SIM tray: its face 16 × 3.6 mm, flush with the edge; the tray reaches 27 mm down into a pocket 0.5 mm
  wider on every side.
- 2 mm past one end of the tray is the eject hole: a mouth 6 × 5 mm and 1.2 mm deep over a 4 × 3 mm channel. 4 mm
  down the channel sits the eject button. Pushed in to a click, the latch lets the tray go and a spring pops it 4 mm
  out of the edge; pulled further, it slides out of its pocket freely. How far the button must go in before it clicks
  is not reported (it pushes back harder the deeper it goes, about 5 to 9 N at the click); a hard stop is 0.4 mm past
  the click.
- A blue parts dish (inside 70 × 50 mm, 14 mm deep) stands on the bench nearer the robot.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Ejected:** at some time the button has been pushed to the click.
- **Pulled out:** at some time the tray's top is 28 mm or more above the phone's edge (all of it out of its pocket).
- **In the dish:** at the end the tray lies in the parts dish: its centre within 33 mm (along x) and 23 mm (along y) of
  the dish's middle, its lowest corner at most 11 mm above the dish's floor.
- **Not forced:** the robot and its tool never push on the phone or on the eject button with more than 40 N (the
  median force over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode it lies so, nothing of the robot or its tool touches
  it, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).

None of these conditions holds at the start.

What differs from scene to scene: where the phone stands and how it is turned, where the dish stands, and how far the
button must go in before it clicks (0.8 to 1.6 mm). That depth is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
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
