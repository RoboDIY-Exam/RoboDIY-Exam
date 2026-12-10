# Take the blue-rimmed plate from the packed rack

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the blue-rimmed plate out of the packed dish rack and stand it in a slot of the empty rack.

The robot stands on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A dish rack stands on the counter in front of the robot, packed with six side plates (180 mm across, 4 mm thick,
  0.3 kg) standing on edge in slots 12 mm apart along y, their faces toward ±y: 8 mm between neighbouring plates. The
  rack is 200 mm long (along x); its slots' floor is 10 mm above the counter; between the slots stand low ribs (20 mm)
  and, 60 mm either side of the middle, thin tines 90 mm tall. One plate, inside the row (never at its end), has a
  blue rim; the others have grey rims and do not move.
- The blue-rimmed plate sits snugly in its slot: it comes up only once the lift on it exceeds a small force. How snugly
  it sits is not reported.
- Beside it stands an empty rack of the same kind, with 4 slots 20 mm apart.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the counter. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).

Success is judged on the episode:

- **In the empty rack:** the blue-rimmed plate stands in a slot of the empty rack: its centre within 8 mm of the slot's
  middle across it (it may lean against the tines) and 40 mm of the rack's middle along it, its bottom within 6 mm of the slot's floor, tilted less than 12°.
- **Released and still:** for at least the last 1 s of the episode it stands so, nothing of the robot or its tool
  touches it, no vacuum holds it, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the plate never touches the floor.

None of these conditions holds at the start.

What differs from scene to scene: where both racks stand, which inner slot holds the blue-rimmed plate, and how snugly
it sits. The last is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the
  counter top (z = 0.80). Quaternions are (w, x, y, z).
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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
