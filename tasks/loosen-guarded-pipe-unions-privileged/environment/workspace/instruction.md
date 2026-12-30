# Loosen guarded pipe unions

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Loosen both pipe unions by one full turn each without overloading the manifold, then withdraw.

Two brass hex nuts of different sizes sit deep in blue guards on a steel bench. A pipe runs
through each and joins an overhead header. Red marks on the nuts show their rotation. Both
nuts start seated. Loosening turns a nut away from its stop without moving it along the pipe.
Do not try to remove the nuts. Looking down from above, positive rotation is counterclockwise.

The manifold position, guard height, starting angles, thread hands and resistance vary.
Neither the loosening direction nor resistance is marked. They vary independently for each
nut and must be inferred through contact.

Each nut must finish at least 360 degrees from its starting angle in its loosening direction.
Reverse motion subtracts from that turn. Either nut may go first. For each recorded frame take
the largest robot or tool contact force on a guard or pipe. The median in every three consecutive
frames at 30 Hz must be at most 150 N. During the last 1.0 s, neither the arm nor its tool may
touch the two nuts, guards or pipes. Both nuts must stay below 0.10 rad/s angular speed and
0.01 m/s linear speed throughout that second.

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
