# Pry the back cover off the phone

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Pry the snap-on back cover off the phone and put it in the parts tray.

The robot stands at an ESD workbench in an electronics service cell (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- An orange silicone repair pad (200 × 110 × 3 mm) on the bench holds a phone face down in its pocket; the phone does
  not move. Its frame is 151 × 76 mm with rounded corners: a base 5 mm tall, a side wall 2 mm thick round the back cover
  (its top flush with the cover's top, a 0.5 mm seam between them), and inside, a rim 3 mm wide and 4 mm tall.
- The back cover (146 × 71 mm, 2.5 mm thick, 30 g, a smooth glass back) sits on the rim; a skirt 3 mm tall under it
  fits inside the rim. On its top, 45 mm from its middle toward one end, stands a camera island, a block 26 × 26 mm and
  6 mm tall. All round, the cover's edge overhangs the rim by 3 mm over a slot 4 mm tall (between the frame's base and
  the cover's underside). The slot can be reached only through the pry windows: five openings in each long side of the
  side wall, 16 mm wide, from 0.2 mm above the base to 0.8 mm above the cover's underside, centred 25 mm apart along the
  phone (at its middle, ±25 mm and ±50 mm).
- Snap clips on the rim hold the cover down, in pairs across the phone along its long sides. How many pairs, where
  along the phone and how strong each clip is are not reported. A clip lets go when it is pulled up hard enough; the
  others keep holding, and the cover hinges about them.
- A grey parts tray (inside 165 × 95 mm, 15 mm deep) stands on the bench.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 × 150 mm).

Success is judged on the episode:

- **In the tray:** at the end the cover's whole footprint (146 × 71 mm) lies inside the tray's inner rectangle, flat
  (tilted less than 6°), its lowest corner within −1 to +4 mm of the tray's floor.
- **Touches only the tray:** at the end it touches nothing else: not the robot or its tool, not the phone, not the
  bench.
- **Released and still:** for at least the last 1 s of the episode it lies so and is still (speed below 1 cm/s).
- **Not dropped:** it never touches the bench or the floor.

None of these conditions holds at the start.

What differs from scene to scene: where the phone lies and how it is turned, where the tray stands and how it is
turned, and the clips (3 or 4 pairs, where along the phone, and how strong each is). The clips are hidden: they are not
reported in either mode.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
