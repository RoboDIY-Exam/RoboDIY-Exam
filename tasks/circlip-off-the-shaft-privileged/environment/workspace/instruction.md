# Circlip off the shaft

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the retaining ring off the gear's shaft and put it in the parts dish.

The robot stands on a steel fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A small gearbox housing (120 × 100 × 50 mm) is bolted to the bench; it does not move. On its top a spur gear (64 mm
  across, 14 mm thick) sits on a shaft 20 mm across, whose end stands 5 mm above the ring. Neither moves.
- The gear is held by an external retaining ring (a circlip: spring steel, 1.2 mm thick, 25 mm across outside) that
  lies flat on the gear's face, in a groove round the shaft. Its two lugs stick out on one side, each with a 2 mm
  square hole; the holes are 6 mm apart and the lugs 1 mm apart. The ring comes out of its groove only when both lugs
  have been spread apart, each at least 0.7 mm (they can go 1.5 mm); squeezing, pinching or pulling it does not move
  it, and nothing fits under it. The lugs spring back: how hard is not reported.
- A steel parts dish (110 mm across inside, 22 mm deep) stands on the bench beside the gearbox.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **In the dish:** at the end the ring is off the shaft and lies in the parts dish: its centre within 40 mm of the
  dish's centre and at most 6 mm above the dish's floor.
- **Released and still:** for at least the last 1 s of the episode it stays there, nothing of the robot or its tool
  touches the ring or its lugs, and it moves less than 2 mm.

None of these conditions holds at the start.

What differs from scene to scene: where the gearbox and the dish stand, which way the ring's lugs point, and how hard
the lugs spring back (20 to 35 N at the spread that frees the ring). That force is hidden: it is not reported in
either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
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
