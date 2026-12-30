# Calibrate a slip clutch

## The task

Set the take-up clutch to slip at 0.78–0.86 N·m. Green marks this band on the dial. The black pointer shows torque. The red needle holds the peak between resets.

Two openings in the blue guard expose the drum dogs. White lines mark the shaft and drum. The stand position and dog angles vary. The spring preload and lining friction are hidden. Their effect shows on the dial when the drum slips.

Each test stroke starts and ends with the bar unloaded, within 0.05 N·m of zero. Take-up is counter-clockwise from above. While you drive the loaded drum, its line must gain at least 5° on the shaft line. Keep the peg up and the tab fully in its detent throughout the stroke. Keep the ring at one setting. Allow 0.5° of play when comparing ring settings.

Measure the first peak with the tab fully raised and the ring at its original setting. Then test a setting beyond the original ring play, with the tab still raised. Clockwise adjustment increases torque. After each stroke unload the bar. For a fresh reading, reset the needle and let the peg return fully. Both the highest black reading and the red peak must be in band at the new setting. Leave the ring there as the tab seats in the nearest notch.

The last two completed strokes must both pass at that same locked notch. If the tab leaves its seat, prove the setting again with the tab raised before locking it. For the final second, keep each part below 0.01 m/s and 0.10 rad/s. Leave the bar unloaded, tab home and vacuum off. Keep the hand and tool clear. All eight moving parts must stay on their original joints under gravity.

**Service limits.** Use the median over any 0.1 s, including during a hold. The recorder resolves contact above 0.005 N and allows 0.01 N on load readings and 0.005 mm on travel. Loads from separate jaws add, even when the wrist feels little. Damage is permanent.

- More than **16 N** of downward tool load on the drum flattens the pack’s thrust washer and permanently reduces preload at that setting. Landing on a dog gives an upward push at the wrist. The gaps are visible through the guard. A light touch leaves the drum free for another approach.
- More than **13 N** tangentially chips an unsupported dog lip. Jaw spread can show a contact climbing the taper. The amber dial lamp lights at **7 N** on any lip.
- More than **11 N** sideways bends the steel tab while it bears on a notch wall. A pinch on the carrier or a push from the ring can load the tab. The blue dial lamp lights at **6 N** of side load. Both lamps hold their warnings until the needle resets.
- More than **15 N** total push on the lock carrier folds its brass ear. The lock can no longer switch detents. Spring resistance drops as a sound carrier snaps into place.
- A concealed shim sets the height of the upper lock detent. Lifting resistance falls as the carrier snaps up. Farther up, the keeper takes load and resistance rises sharply. More than **0.45 mm** of loaded upward travel past keeper contact strips it. The carrier then falls back. A short lift can be retried.
- The adjusting pockets have thin brass liners. A sideways wrist pull means the load is uneven. The violet dial lamp lights when any wall starts to flex and stays lit until the needle resets. The flex is elastic. More load can roll the edge into the cover and jam the ring. The liner strength varies between assemblies.
- The reset peg has two cam tracks. Each completed reset switches tracks when the peg returns. The hidden pickup depth depends on the track, cam indexing and held peak. Even equal peaks can have different pickups. At pickup the spring stiffens and the dial window turns yellow. The window turns white and the wrist feels a second spring as the return pawl arms. The needle drops when the peg returns. White stays visible until the next press. A short press can be retried. Further pressure can permanently set the fork and disable the reset. Its elastic travel varies between gauges.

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
