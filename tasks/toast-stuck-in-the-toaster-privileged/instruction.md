# Toast stuck in the toaster

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

A slice of toast is stuck in the toaster. Take it out and put it on the plate, lying flat.

The robot stands on a pedestal in the aisle of a kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1,
PhysX: real contacts, gravity on), facing +y: the wall counter and the wall. The counter top is at z = 0.920.

- On the counter: a two-slice toaster (stainless body, black top, two parallel slots, a lever on its +x end) and an
  empty white plate to its −x side. One slice of toast stands upright in one of the slots, its top edge below the rim of
  the slot; the slot is only a little wider than the slice. The toaster's lever does not work: the slice is stuck.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands to the robot's left (−x). The robot
  starts with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has
  one of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **On the plate:** at the end the toast touches only the plate and its centre is within 70 mm of the plate's centre.
- **Flat:** at the end the normal of its large faces is within 20° of vertical.
- **Released and still:** for at least the last 1 s of the episode it touches only the plate, nothing of the robot or
  its tool touches it, and it is still (speed below 1 cm/s).
- **Clean:** during the whole episode the toast touches nothing but the toaster, the plate, the robot and its tools
  (never the counter or the floor).
- **Toaster stays:** the toaster (it is plugged in) is never lifted more than 5 mm, tipped more than 5° or moved more
  than 20 mm.
- **Plate stays:** the plate is never moved more than 30 mm or tipped more than 5°.

None of the first three conditions holds at the start.

What differs from scene to scene: the toaster's place and turn, which slot holds the slice, the slot's width (5.0–5.8 mm
wider than the slice on each side) and depth (the slice's top 15–22 mm below the rim), the slice's size (108–116 mm
wide, 114–122 mm tall, 11–13 mm thick) and mass, and the plate's place.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (6.40, 11.83, 0.86), on its
  pedestal, and the robot faces +y. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). Because the robot faces +y, its wrist is mid-range at `yaw_deg` near 90: `move_hand` accepts a
  yaw within 170° of 90 (that is, any yaw except −100…−80).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange; they open to 80 mm. A finger tool's jaw
  drive pushes with up to its force limit in either direction (closing or opening).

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
