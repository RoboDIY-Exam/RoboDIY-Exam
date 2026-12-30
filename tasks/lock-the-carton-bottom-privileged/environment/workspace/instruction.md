# Lock the bottom of a carton

## The task

Close the carton bottom, test it and pack the blue box. The frame holds the four walls. The flaps are visible from above and below. Sleeve and box positions vary.

Fold the slotted flap first, both diagonal dust flaps next and the T-shaped tongue last. Each fold must reach within 5° of flat. Passing through flat counts. If the tongue closes early, reopen the flaps and start again.

Release the bottom until both dust edges sag past the fold angle. Springback is hidden and varies between cartons. Watch the free edges. The lower edge needs direct support at the printed outline. If they hang level, either edge can take the support. Both edges must reach the outline within the fold angle together before either shoulder rises above its lip.

Each shoulder must overlap its lip by at least 2 mm and sit within 3 mm on the inside face. The outside may look closed with one shoulder loose. Lines on the end walls mark the closed level. Allow at most 1.5 mm of drop at either dot during testing and packing. At final rest the limit applies either way.

Test each dot in turn inside the empty sleeve. Press within 6 mm of the dot with one hand or tool. Hold 4–5 N downward for at least 0.5 s with the matching lip bearing the load. Both corners must be seated and level. Keep the box and the rest of the bottom free.

Both tests expire if either corner stays out of limits for more than half a second, including during packing. Its lamp remembers the fault. Amber means short overlap, blue means lost seat and red means excess drop. A press at the test force clears the lamp once that corner is back in place. After a fault, remove the box completely, repair the bottom and repeat both tests.

Set the 0.55 kg box fully inside, clear of the walls and within 5° of upright. Keep hands and tools off the bottom whenever it carries the box. If they touch it, remove the box completely before reloading. For the final 2 s, let go. The board alone must carry at least 4.8 N and clear the frame, bench and floor. Each box corner must stay within 1 mm of its final position. A disturbance restarts the hold.

A load above 9 N across a caught shoulder tears its neck. Above 8 N sideways at a dust edge pinned under the tongue, its score tears. Even straight up or down, a tool can drag a pinned edge sideways. Both ratings use the typical load over 0.1 s. Count the push from both jaws. A tear is permanent.

At 4.4 N of sideways load, a strip on the affected clamp shines bright pink. It stays dim pink after unloading. A guarded move with either arm also stops if the load at either cut exceeds your force setting. A hard impact can overshoot the stop.

Positions are in metres and angles in degrees. World z points up. Both arms face +x. At zero yaw the jaws close along y. Select an arm with `use_arm`. The other holds position.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 840 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
