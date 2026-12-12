# Knobless lid onto the pot

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Put the saucepan's lid, whose knob broke off, from the wet draining board onto the saucepan.

The robot stands on a riser plate on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A steel saucepan stands on the counter at (0.50, 0.14) ± 12 mm; it does not move. It is 200 mm across (194 mm
  inside) and 110 mm tall (its rim at z = 0.910); its long handle points away to the left (+y), level, its top 20 mm
  under the rim.
- To the robot's right a wet white draining board (300 x 260 mm, its top at z = 0.812) lies on the counter at
  (0.40, −0.22) ± 10 mm. On it lies the saucepan's lid: a thin aluminium lid 208 mm across and 220 g, its rim's
  underside flat. From its rim (2.5 mm thick) a low dome rises at 15° to a flat patch 44 mm across in its middle,
  24.5 mm above the rim's underside: the knob was there and snapped off flush. The film of water under its rim holds
  it to the board until it is pulled harder than the film holds; how hard is not reported.
- A tool station (a cabinet with brush seals, striped in orange) stands beside the counter. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A design can be a suction cup (see the printer's
  documentation): with the vacuum on it holds a part when its lip sits fully on a flat patch of it; how hard it holds
  grows with the lip's area.

Success is judged on the episode:

- **On the pot:** at the end the lid sits on the saucepan's rim: its underside within 1 mm of the rim, tilted at most
  1.5°, its middle within 3 mm of the saucepan's axis.
- **Never dropped:** the lid never touches the counter.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the lid,
  and it stays put (it moves at most 1 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the saucepan, the draining board and the lid on it are, and how hard the
water film holds the lid (hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is
  fixed to the hand: it turns with the wrist.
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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 300 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
