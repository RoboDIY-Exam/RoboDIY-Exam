# Swap the worn keycap

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Pull the worn keycap off the keyboard into the bin, then press the new keycap on in its place, its legend the right way round.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a mechanical keyboard lies on the bench; it does not move. Its case (112 mm along x, 300 mm
  along y, its top at z = 0.798) carries five rows of fifteen keys, 19.05 mm apart, the rows along y; it lies at
  (0.52, 0.02) ± 12 mm, turned ± 4°. Each keycap is 18 mm square at its foot, 14 mm square at its top and 8 mm tall:
  neighbouring keycaps stand 1 mm apart at their feet and 5 mm apart at their tops (z = 0.8105). Each keycap's legend
  is a small light mark in the front-left corner of its top (front = toward the robot, −x of the keyboard; left =
  toward +y of the keyboard).
- One key is worn: its keycap's top is shiny and lighter grey than the others. It is in one of the three middle rows,
  never in the first five nor the last four columns. Its keycap sits on its switch (its foot on the switch's housing,
  4.5 mm above the case's top) and the switch's stem holds it on until it is pulled straight up harder than that; how
  hard is not reported (between 2.5 and 4.5 N). The keycap weighs 5 g.
- Beside the keyboard, toward −y, the new keycap (the same, dark grey) stands top up on a blue pad 4 mm thick at
  (0.42, −0.20) ± 10 mm, turned up to 30° from the keyboard. Further along, a small bin (70 x 60 mm, 45 mm tall, open
  at the top) at (0.62, −0.20) ± 10 mm.
- The new keycap is on once it sits on the empty switch between its neighbours (its foot within 0.4 mm of the
  housing, turned as the keyboard within 3°) and is pressed down onto it harder than its press-on force for a moment
  (25 ms): it clicks onto the stem, which centres it, and stays. How hard that is is not reported (between 4 and 8
  N).
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). A design can be a suction cup (see the printer's documentation): with the vacuum on it holds a part when its
  lip sits fully on a flat patch of it; how hard it holds grows with the lip's area.

Success is judged on the episode:

- **Worn keycap in the bin:** at the end the worn keycap lies in the bin.
- **New keycap on:** at the end the new keycap has clicked on and sits on the switch as above: its middle within
  0.6 mm of the switch's axis, its foot within 0.4 mm of the housing, turned at most 3° from the keyboard (its legend
  front-left, as on the other keys).
- **Other keys spared:** the robot and its tool never push on the keyboard (its case or any other key) harder than
  15 N.
- **Released:** for at least the last 1 s of the episode nothing of the robot or its tool touches either keycap.
- **Nothing dropped:** neither keycap ever falls below the bench's top.

None of these conditions holds at the start.

What differs from scene to scene: where the keyboard lies and how it is turned, which key is worn, where the pad and
the bin stand and how the new keycap is turned on its pad, how hard the stem holds the worn keycap and how hard the new
keycap must be pressed on (these two are hidden: they are not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis, at most 75°. A flange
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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 500 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
