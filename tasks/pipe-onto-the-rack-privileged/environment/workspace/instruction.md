# Pipe onto the rack

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

With both arms, lift the steel pipe off its V-blocks and lay it in the rack's two saddles, keeping it level.

Two robot arms stand side by side on a steel fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real
contacts, gravity on), both facing +x: the right arm and, to its left (toward +y), the left arm. `use_arm right` or
`use_arm left` selects the arm that the following requests drive (the right arm at the start); the other arm keeps its
last pose and keeps holding whatever it holds. The two arms are real bodies: keep them out of each other's way.

- In front of the arms a steel pipe lies across them, along y: 100 mm across, 900 mm long, its middle at y = 0
  ± 10 mm. It rests in two V-blocks on the bench (each 110 mm along x, 40 mm along y, 50 mm tall, a 90° V 40 mm deep in
  its top) at x = 0.45 ± 10 mm and y = −0.36 and +0.36; resting in them, the pipe's axis is at z = 0.881.
- The pipe is heavy and one end is heavier than the other (a sand plug inside): how heavy it is (3.6 to 4.2 kg) and
  where its centre of mass lies (up to 80 mm either side of its middle) are not reported. One arm can carry 3 kg.
  The sand forbids tilting it more than 5°.
- Beyond it (toward +x) stands a pipe rack: two saddles of the same shape as the V-blocks, their tops at z = 1.050, on
  posts 40 mm square, at x = 0.62 ± 10 mm and y = −0.36 and +0.36. Resting in them, the pipe's axis is at z = 1.081.
- Each arm has its own tool station (a black box with brush seals on a grey pedestal) beyond its end of the bench.
  Both arms start with their stock fingers (T00), which open 80 mm. At its station an arm gets the stock fingers back
  (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`): the active arm goes to
  its own station. The prints of both arms count toward one limit; a design used on both arms is printed twice.

Success is judged on the episode:

- **In the saddles:** at the end the pipe lies in both saddles: its axis within 3 mm of its resting height (z = 1.081)
  and within 6 mm of the rack's x at both saddles, its middle within 30 mm of y = 0, tilted at most 1.5°.
- **Kept level:** the pipe never tilts more than 5° (its axis from level).
- **Never dropped:** the pipe never touches the bench.
- **Released and still:** for at least the last 1 s of the episode nothing of either arm or its tools touches the
  pipe, and it stays put (it moves at most 1 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the V-blocks and the rack stand (± 10 mm in x), where the pipe lies along y,
how heavy it is and which end is heavier (these two are hidden: they are not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the counter top is at z = 0.80; the right arm's base is at
  (0, −0.32, 0.812) and the left arm's at (0, +0.32, 0.812), each on a riser plate. Quaternions are (w, x, y, z).
- `observe` reports the active arm in its usual fields (joints, TCP, hand pose, jaw opening, tool, wrist force/torque)
  and both arms under `arms` (`right`, `left`); `arm` names the active one. In the contact names, the left arm's links
  and tools are `robot:L.<link>` and `tool:L.<tool>`. Each hand carries a wrist camera: `wrist` (right) and
  `wrist_left`.
- `move_hand` moves the working point (TCP) of the active arm's mounted tool: for the stock fingers the centre between
  the pads, for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's
  axis). The tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; at
  `yaw_deg = ψ` a finger tool's jaws close along world (−sin ψ, cos ψ, 0). Both arms face +x, so `move_hand` accepts a
  yaw within 170° of 0. `tilt_deg` (at most 75°) tilts the tool axis about the jaw axis: at yaw ψ, a positive tilt
  leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- Each hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  narrower than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit; stopped by something while opening, they push outward the same way.
- A station's box opening is 250 mm along world x and 150 mm along world y and the box is 270 mm deep; the hand enters
  it from above pointing down, its long axis along world x, with the jaws fully open. A tool that does not fit inside
  that opening with the jaws open, or that reaches more than about 240 mm below the wrist flange, touches the box.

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
