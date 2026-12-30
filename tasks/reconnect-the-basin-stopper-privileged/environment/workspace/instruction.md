# Reconnect the stopper of a washbasin

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Reconnect the dry basin stopper using the rod, nut, strap and clip inside the cabinet.

Pass the rod through the concealed tail eye. Its height and direction vary. Watch the cap and rod travel and feel the wrist load. An inward push above 14 N against the tail splits the eye. An upward cap pull above 10 N tears a caught eye.

Seat the ball within 0.7 mm of its socket before tightening the nut. The white pointer leaves zero as the hidden packing takes load. Each division is 1°. Keep it in green (1–5 divisions) from proof through release. Holding or turning beyond 8° past take-up cracks the washer and frees the ball.

Start proof with at least 4 mm of lift left below the keeper mark. Hold the rod within 0.8 mm of level at the strap while pulling the cap up at 3–4 N for at least 0.5 s. Rise from the unloaded height must stay within 1 mm. Losing the eye, unseating the ball or leaving green cancels proof. Retry a missed catch.

Pass the wire through a strap hole and both clip leaves. The hidden bend inside the fold varies. The top cabinet dial shows the height difference between the punched lips, in 0.2 mm divisions. On the wire, straighten the lips into green (within 0.3 mm of level), then let them spring back at least 0.5 mm to the free side and grip. Squeezing more than 0.5 mm past level into red permanently creases the fold.

End thrust above 3.5 N dishes either lip. A jam loads the wrist. At both closed stops, combined inward squeeze above 18 N bends the leaves. Opposing forces can cancel at the wrist. The squeeze gauge shows current and peak load, amber from 10 N. Use the median load or loaded travel over 0.1 s. Permanent damage fails the repair.

Use only the handle for the up–down–up test. Hold within 0.4 mm of each stop. Seat gap must be at most 0.5 mm both times up and 6–9 mm down. Repeat after a linkage touch, disconnection or hole change.

Release all parts for the final second. Keep the stopper closed, the linkage connected and the handle within 0.6 mm of the upper stop. The cap and handle may each move at most 0.25 mm.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
