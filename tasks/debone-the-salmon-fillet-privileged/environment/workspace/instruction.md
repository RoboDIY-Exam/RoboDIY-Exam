# Debone a salmon fillet

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Remove all three pin bones intact into the bowl and serve the unmarked salmon skin down on the platter.

The fillet lies on the green board, head toward −y. The board, blue bowl and white platter shift between scenes. Three springy patches sit in the rigid fillet. Each has a dark eye between two banks of flesh. Sites 1 to 3 run from head to tail.

Only the white tips stand upright. How much shows varies. Each bone has a short silver neck and a curved, buried root. Its length and resistance vary. When the silver neck clears at 2 mm of draw, the root turns 15–25° either steeper or flatter in the same vertical plane. The deeper leg stays within 65° of vertical. The sense and size of that bend are hidden at each site. As the root starts through the eye, a small draw shows its new course in the motion of the tip relative to the eye and in the two load pointers. Drag builds over the next 2 mm. Continuing on the neck's line can snap the root. A wet grip can slip and be taken again. Before the drag takes up, recoil below 1.85 mm reseats the neck on its first line.

### What counts

Expose the silver band on any bone with 2 mm of draw from its eye. All three bones must come free and lie entirely inside the bowl below the lip. Allow 0.5 mm of settling into the bowl floor. Any damage before then spoils the bowl stage. Plating sooner, even briefly, fails the task.

Plate skin down with all four corners of the silver skin inside the rim and within 2 mm of the platter surface. Keep every piece off the room floor throughout.

A bowl and plate arriving together pass the order check. For the last 1 s, keep the salmon plated and the bones in the bowl. Let all seven pieces rest under gravity with only their original tissue connections. Keep both arms and tools clear and detached. Keep every skin corner, every outer top corner of the banks and every point on each bone within 1 mm of where it began that second.

### Damage and warnings

Any damage fails the task, even if the pieces still look whole. Both arms count, including a parked arm. Draw, lift and damaging loads are judged over 0.1 s.

- More than 3.6 N across a shaft still in its guide snaps it. The net load includes friction the wrist may miss. The red dial lamp warns at 2 N. On a guarded `move_hand`, the first reading at or above this warning also stops the arm, even with a higher contact limit. The arm then holds for 0.25 s, and the load can still rise during that hold. The reply says `stopped_by: shaft`.
- A patch rising more than 2.4 mm from rest relative to the fillet tears it. A yellow border appears at 1.2 mm.
- More than 13 N down on either bank of a patch bruises it. The outside lamps on the blue dial warn at 7 N, left for −x and right for +x.
- More than 12 N pressing inward on the long outer sides of the fillet bruises the serving flesh. Add the inward pushes on both sides, including both jaws of a grip. The middle lamp on the blue dial warns at 5 N. This applies during pickup, carrying and release as well as extraction.

Both pointers read the same shaft, the one under the greatest sideways load. They measure in the plane perpendicular to it. Blue reads across the fillet toward +x and red along it toward +y. The wide mark is zero. Clockwise is positive. Each division is 0.5 N.

Hand and jaw replies give the current 0.1 s median flank pressure in `flank_pressure_N`, any `load_warnings` during the request and permanent `damage` so far. Pressure and lift warnings do not stop motion. A grip can bruise in a single closure while the wrist feels little. Even a guarded move can overshoot.

The readings allow 0.05 N or mm at an injury boundary and 0.05 mm at silver. Placement and stillness allow 0.1 mm of measurement error. A premature placement must be 0.1 mm inside the plating limits to count. Arm or tool contact counts above 0.005 N and floor contact above 0.5 N for the median of three readings.

### Controls and views

Both arms face +x. The left is on the +y side. Select `use_arm left` or `use_arm right` (initially right). The other arm holds its pose and grip. The arms share the print allowance. Mounting a design on both arms counts twice. Returning to stock costs no print.

Fixed cameras show the dials and the fillet from above, along and across the board. Hand cameras are `wrist` and `wrist_left`. Use metres, seconds and degrees, z up. At zero yaw the jaws close along y, at 90° along x. Quaternions are (w, x, y, z).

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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up, or at the first request
  after its simulated time is used up (`time_s` in `./robot observe`). The robot then holds still for 2 s, and the state
  it ends in is judged.

## Rules

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 780 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
