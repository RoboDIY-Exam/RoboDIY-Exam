# Fixture changeover: shim and dowel pin

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change over the fixture: put the ground shim into the slot of the locator block, and set the dowel pin into its hole in
the locating boss so that it sticks out 12 mm above the counterbore floor.

The robot stands on a fixture-setup bench in a tool room (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- An aluminium tooling plate on the bench carries the fixture; nothing on it moves except the two parts.
  - A black locator block has a narrow vertical slot, about as wide as the shim is thick plus a few tenths of a
    millimetre, running along world x. A spring-loaded pressure pad in one slot wall clamps a shim: a shim does not
    drop in by itself, it has to be pushed down to the slot floor.
  - A black locating boss has a wide counterbore in its top; at the floor of the counterbore is the dowel bore (with a
    small chamfer at its mouth) and, in its wall a little below the mouth, a spring-loaded pressure shoe that holds the
    pin, so the pin has to be pressed past it. The bore is deeper than the pin needs: nothing in it stops the pin at the
    right height.
  - Two blue stands: one holds the ground shim (a thin steel plate) upright in a slot, the other holds the dowel pin
    (a short steel pin with chamfered ends) upright in a hole.
- A grey tool-station cabinet with a black box on top (blue rim stripes) stands next to the bench. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one
  of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Shim seated:** its lowest point is within 0.6 mm above the slot floor (and no more than 1.0 mm below it), the
  whole shim lies inside the slot, and it is tilted less than 3°.
- **Pin set to height:** its top face is 12.0 ± 0.3 mm above the counterbore floor (the bore mouth), its axis within
  0.3 mm of the bore axis, and it is tilted less than 2°. Pressed deeper or left higher, it fails.
- **Released and still:** for at least the last 1 s of the episode both conditions above hold, nothing of the robot
  or its tool touches either part, and both are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Never dropped:** neither part ever touches the floor.

None of these conditions holds at the start.

What differs from scene to scene: where the locator block, the boss and the two stands stand on the plate, the shim's
rotation in its stand, the width of the slot (a little), the forces of the two springs, and the depth of the
counterbore. The slot width, the spring forces and the counterbore depth are hidden: they are not reported in either
mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.872), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange.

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
