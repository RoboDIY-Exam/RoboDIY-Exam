# Dispense tablets from a blister pack

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Press the two marked placebo tablets whole into their matching cups and return the cups and press to their marks.

The blue and coral pockets match the cups and their nests. Either colour may go first.
Keep the silver middle pocket sealed. A whole tablet in the wrong cup spoils the order.

The strip lies foil down. It slides along the row of pockets. The die slides across
the row under a spring-loaded punch. The chute leads to the round landing mark.
The press and nests can be in different places each time.

### Reading the press

Each dome hides a tablet resting against a packing rib. The tablet can shift when
the dome buckles or the folded backing tightens. Its starting position, how far it
shifts, when the dome snaps and how much load creases or opens the foil all vary.

In the window camera, light contact reveals the tablet as a pale circle with a centre dot.
The black line marks the die centre. Each division is 1 mm.
The orange pointer reads total punch load in 1 N divisions from the left.
White marks a buckled dome, blue a taut backing and red a permanent crease.
Under light tension a violet band shows roughly where the crease will pull the tablet centre.
The chute shows the drop.

### Damage limits

Damage lasts for the rest of the job, even if the part looks whole. Loads count
over 0.1 s. A single spike can pass safely. Pressure can persist with the hand still. On the cups
and strip, loads from both jaws add up.

- Either ledge chips a tablet above 2 N. An amber lamp shows pressure on its side.
  A bar below it lights at half the limit. Both can light in one move.
  Pressure above 30 N on the tablet face splits it.
- The strip tears above 13 N of horizontal force from the hand and tool.
- A cup cracks above 16 N total force from the hand and tool. Its inner walls split
  above 4 N parallel to the cup floor. This includes contact inside the cup and
  the first 1 mm of rim from the inner edge.

The wrist reads the combined force on the hand and tool. You can also read the jaw opening.

### Delivery and finish

Line up a sealed marked pocket and its cup before opening the first foil. At each
opening the pocket centre must be within 2 mm of the punch along the strip, with its
cup on the landing mark. Collect each whole tablet there. The first filled cup must
be in its own nest when the second foil opens and when the second tablet arrives.

Use the bottom centre of each cup. Allow 6 mm horizontally from the centre of the
landing mark or 4 mm from the centre of a nest. At either mark, allow 2 mm in
height and 5° from upright.

Finish with both tablets fully inside their own cups in the matching nests. The silver
tablet must be within 3 mm of its seat in height and along the strip, and within
5 mm of the strip centreline. Return the strip to the white end mark and the punch
to its upper stop, each within 1 mm.

Keep this arrangement still for the last 1 s. Allow at most 10 mm/s of drift and
0.1 rad/s of rotation for each part. Keep the hand and tool clear of contact, with
vacuum off and all workpieces released. Leave every part in the scene under gravity,
free to move as its original joints allow. Do not add connections.

World z is up. Positions are in metres, forces in newtons and angles in degrees.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 720 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
