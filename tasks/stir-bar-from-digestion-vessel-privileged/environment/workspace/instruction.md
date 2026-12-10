# Stir bar from a digestion vessel

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Unscrew the lid of the digestion vessel, take the PTFE stir bar out of the vessel's deep narrow bore and drop it into the
rinse beaker, then put the lid back and screw it down.

The robot stands on a bench in an analytical chemistry lab (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A black fixture plate on the bench carries a tall stainless digestion vessel with a deep, narrow PTFE-lined bore (with
  a small chamfer at its mouth). The vessel's raised rim forms a recess round its top face; in it sits a steel lid that
  closes the bore. The lid lies flush with the rim top, with very little side play, so nothing can get under its edge;
  lifted or lowered tilted, it binds in the recess. A paper label is stuck on the lid's top; a vacuum cup does not seal
  where its lip lies on paper.
- Two slotted cheese-head screws hold the lid down. Their heads sit just below the lid top, in two open slots at the
  lid's edge; each has a screwdriver slot across it. Each screw is either right-hand (it loosens counter-clockwise seen
  from above) or left-hand (it loosens clockwise), and nothing visible tells them apart. Both are screwed down to their
  seat: turned the tightening way, a screw does not move at all; turned the loosening way, it turns against a friction
  torque. The lid is free to lift only after both screws have been loosened by at least two full turns (720°); it is
  held again once it is seated and both screws are turned back to their seat. The screws stay in the vessel.
- A white PTFE magnetic stir bar (a small rounded rod, slippery) lies at the bottom of the bore.
- A glass rinse beaker stands on the bench.
- A light-grey tool-station cabinet with a black box on top (blue rim stripes) stands beside the robot; it is deep
  enough for long tools. The robot
  starts with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has
  one of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Stir bar in the rinse beaker:** its centre at least 3 mm inside the beaker's inner wall, between the beaker's floor
  and its rim.
- **Lid closed:** on its seat within 0.4 mm, its axis within 1 mm of the vessel's axis, tilted less than 1°, its slots
  lined up with the screws (yaw within 4°, modulo 180°).
- **Screws tight:** both turned back to within 30° of their seat after having been loosened (the lid held again).
- **Liner intact:** the robot and its tool never press on the vessel (bore, mouth, top, rim) with more than 25 N. The
  force is read from the contact log at 30 Hz, as the median over any 0.1 s window.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches the stir bar or the lid, no vacuum holds one, and both are still (speed below 1 cm/s, angular speed
  below 0.1 rad/s).
- **Nothing dropped:** neither the stir bar nor the lid ever touches the floor.

None of these conditions holds at the start.

What differs from scene to scene: where the vessel and the beaker stand, the bore's width and depth, the stir bar's
length and rotation, the lid's rotation and the orientation of the screw slots, the screws' friction torque, the spot
of the paper label, and each screw's thread hand. The friction torque, the label spot and the thread hands are hidden:
they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.872), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange; they open to 80 mm. A printed design
  must fit the printer's build volume (`printer.md`).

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
