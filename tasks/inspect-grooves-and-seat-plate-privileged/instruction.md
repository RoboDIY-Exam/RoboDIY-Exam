# Inspect grooves and seat plate

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Contact the marked sites on both groove floors, then lift the plate and seat it on both locating pins.

The metal plate starts between low guides on a blue nest. It has two parallel grooves, six orange
index marks beside each one and two through-holes near opposite corners. A green fixture on the other
side of the bench has two upright pins. Keep the marked side up. Both fixture positions change
between scenes. Opaque inspection paste hides the rigid floor of each groove. The two depths vary
independently and are never reported. The paste offers negligible resistance.

- Each orange tick points across the adjacent groove to a site on its centreline. Inspect at least
  11 of the 12 sites, with at least 5 in each row, before the first lift. A site needs 0.12 s of
  accumulated tool contact inside that groove within 4.5 mm in plan and 1 mm in height of its floor
  target. Only contacts whose normal load on the floor is 0.25 to 12 N per point and at least 90%
  of the contact force count. Each site counts at most once per physics step (240 Hz).
- During inspection the plate's bottom centre must stay within 3 mm horizontally and 1.5 mm vertically
  of the centre of the blue nest's supporting face. Lift that point at least 25 mm above the face.
- Keep sustained load on the plate and both fixtures at or below 60 N throughout. For each 30 Hz
  sample sum the peak robot or tool contact force for each pair with the plate or either fixture.
  The sustained load is the median over three consecutive samples.
- For the entire final second, each bottom bore centre must be within 1.2 mm horizontally of its
  pin axis, the plate's bottom centre within 3 mm vertically of the green supporting face and its
  upper face within 3 degrees of level, facing up. Let go completely, with no robot or tool contact
  or suction attachment. The plate must stay below 0.01 m/s and 0.1 rad/s throughout that second.

Positions are in metres in the world frame, z up. Angles for motion are degrees. Plate coordinates
start at the centre of its bottom face. The local x axis runs along the grooves, parallel to world
x at the start. Pin offsets are relative to the centre of the green supporting face.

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
