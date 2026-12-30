# Unwind the mainspring of a clock

You operate two simulated Franka Panda arms in one live episode. You drive them and design their tools. Each arm has a station that prints and mounts your designs. There are no resets.

## The task

Let down the clock mainspring under restraint and prove that the arbor has run down.

The clock lies face down in its stand. The train holds the barrel. Turning the winding square anticlockwise winds the spring, viewed from above. A blue line on the wheel shows its turn. A sprung catch called the click holds the wheel against a tooth. Its tail is visible through the guard. The pale line on the tail shows its lift. The click is seated within 1.5° of closed. It is clear when it reaches the upper mark at 11.7°.

The stand position and square orientation vary. The initial wind and free rest angle are hidden. You can feel the pull at the square and watch the wheel. On the repaired square, a brass pilot guides the fit and steel flats carry the load. Their shoulder lies at a different depth on each movement. Its depth is hidden. Contact there gives an upward reaction at the wrist.

Treat the spring as loaded above 0.04 N·m. Under load, a tool on the square must bear against unwind from the instant the click clears until it seats. Whenever both tools are clear of the square under load, the click must stay seated. Breaking either rule, even for a moment, fails the job permanently.

First show that the tail rises off its seated mark under a pull of at most 4 N, while the square carries the spring load and the working tooth face is free. Then show at least 15° of net backward travel in one supported stroke with the click clear. Next, a full tooth must carry the spring load at least once with the click seated and both tools clear of the square.

After that transfer, prove rest. The wheel must move backwards under support with the click clear. With the click still clear and both tools clear of the square, the wheel must stay within a 3° arc during its first 2 seconds free. A fresh free interval allows another attempt.

Finish with the spring unloaded and the click seated. For the final 1 second, both tools must be clear of the square and tail. Neither arm nor tool may touch the movement, guard or stand. The arbor and click must each stay at or below 0.10 rad/s.

Material limits apply over 0.1 seconds. Each failure is permanent.

- Torque above 0.10 N·m in either direction shears the pin and the brass pilot falls away.
- Downward thrust above 18 N on the square’s upper end faces dents the pivot and the arbor binds. An amber light on the guard shows when thrust reaches 10 N.
- An upward pull above 9 N on the tail at its 16.8° stop sets the click spring.
- Tangential force above 8 N on the outermost 1 mm of a tooth breaks its thin brass lip.

Leave both parts on their original working hinges under gravity. Move them only by physical contact. Select either arm with `use_arm`. The other holds position. Distances are in metres and Z points up.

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
