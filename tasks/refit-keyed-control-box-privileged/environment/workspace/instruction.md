# Refit a control box

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Refit the control box: take the lid off, lift the old mounting plate off the 4 standoff pins and put it into the red
scrap tray, put the new mounting plate onto the pins, plug the green terminal connector into its socket between the
power supply and the contactor, then close the enclosure with the lid again.

The robot stands on an ESD assembly bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A light-grey steel enclosure stands on the bench, closed by its finned die-cast lid. The lid has a black bar handle on
  top and a locating skirt that drops inside the enclosure walls with little side play, so it lifts off and goes back
  on straight up and down. A rest area marked with yellow tape on the bench is free for it.
- Inside the enclosure: four standoffs with short pins, and on them the old mounting plate, a thin flat galvanised
  steel sheet with a hole over each pin, lying flush on the standoffs. Across the other end of the box stand a power
  supply and a contactor, nearly as tall as the box, with a narrow slot between them; at the bottom of the slot is a
  green socket.
- On the bench: the new mounting plate (the same kind, lying flat), the green terminal plug (a small ribbed block) and
  a red scrap tray.
- The plates carry a paper label on their top face, each at its own spot; a vacuum cup does not seal where its lip
  lies on paper.
  The socket is keyed: a rib inside it, on one of its two long walls, fits a groove down one side face of the plug, so
  the plug goes in only one way round; turned the other way, it stops on the rib a few millimetres deep. Which wall
  has the rib is not marked.
- A tool station (a black box with brush seals on a grey pedestal) stands next to the bench. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Lid taken off:** at some time the lid's centre is at least 100 mm from its seated position.
- **Old plate in the scrap tray:** its centre inside the tray's inner footprint, below the tray's wall top.
- **New plate on the pins:** every pin within 1.5 mm of a hole centre, the plate seated on the standoffs (within 1 mm
  of its seated height), tilted less than 3°.
- **Plug in the socket:** its lowest corner at least 8 mm below the socket mouth, its centre within 1 mm of the socket
  axis, tilted less than 3°.
- **Lid closed:** seated on the enclosure: its height within 2 mm, its centre within 3 mm of the enclosure's axis, its
  yaw within 3° of the enclosure's (modulo 180°).
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches a part, no vacuum holds one, and every part is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor or falls more than 50 mm below the bench top.

None of these conditions holds at the start.

What differs from scene to scene: where the enclosure, the new plate and the plug stand and how they are turned, small
differences in the plates' size and thickness, the height of the power supply and the contactor, the depth of the
socket and where it sits along the slot, the parts' friction and the lid's weight, the spot of each plate's paper
label, and which wall of the socket has the key rib. The label spots and the rib side are hidden: they are not reported
in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange; they open to 80 mm.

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
