# Cap off the bottle

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Get the crown cap off the bottle.

The robot stands at a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A glass bottle stands in a wooden holder on the counter in front of the robot (it does not move): a body 60 mm across,
  a neck 25 mm across, its mouth 230 mm above the counter.
- On the mouth, a crown cap: a steel disc 32 mm across with a skirt crimped round the mouth, which flares out at its
  lower edge (32.6 mm across), 6.5 mm below the cap's top. Its paint is glossy: friction coefficient about 0.15.
  6 mm below the flare a glass collar 40 mm across rings the neck, so under the cap's edge there is a slot 6 mm high.
- The crimp lets go when the cap is pulled up with a force above a value that is not reported (40 to 60 N). Turning
  or tilting the cap does not loosen it.
- A tool station (a cabinet with a black box on top) stands beside the counter. The robot starts with its stock fingers
  (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed
  and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 × 150 mm).

Success is judged on the episode:

- **Crimp let go:** at some time the cap has come up from its seat (moved 1.5 mm or tilted 5°).
- **Cap off:** at the end the cap's centre is 25 mm or more from the bottle's axis, or 20 mm or more below the mouth
  (anywhere off the bottle: on the counter, in the holder).
- **Released:** for at least the last 1 s of the episode it stays off, nothing of the robot or its tool touches it,
  and it moves no more than 2 mm.

None of these conditions holds at the start.

What differs from scene to scene: where the bottle stands (± 15 mm along x, ± 30 mm along y), and the pull at which
the crimp lets go (40 to 60 N). That force is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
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
