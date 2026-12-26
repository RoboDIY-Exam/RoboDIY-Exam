# Reattach the brake noodle

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Seat the bent cable guide in the swinging brake holder and leave it engaged after release.

The blue brake arms straddle a dark rim on a repair stand. The orange slotted holder hangs
from the right arm. The silver elbow has a narrow cylindrical tip and a wider shoulder.
The thin steel cable between the tip and left arm can slide through the left eye
until taut and can touch the slot edges. Stand location and holder angle vary. The spring preload is hidden.

- Insert the tip more than 3.5 mm past the inner bearing face. Keep the absolute shoulder gap
  below 0.25 mm, radial axis offset at the outer face below 0.82 mm and the angle between the
  guide and bore axes below 3 degrees.
- At entry into the continuous seated interval, jaw opening must be no more than 0.2 mm
  above the minimum over the preceding 0.15 s.
- Maintain that fit for at least 0.15 s in contact with the guide or holder, with at most
  0.2 mm total variation in jaw opening. Maintain the fit continuously through release.
- For the final 1 s, leave all five parts free of robot and tool contact. Both arms must have
  opened more than 2 degrees from vertical. Each part must move slower than 0.005 m/s and
  rotate slower than 0.1 rad/s, measured between consecutive 30 Hz poses. All parts must stay dynamic under gravity with the declared
  joints intact and no undeclared joints.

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
