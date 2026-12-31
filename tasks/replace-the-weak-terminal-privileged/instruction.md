# Replace the weak terminal

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Diagnose and replace the weak contact in the four-way harness connector.

Four identical socket mouths face a guided steel blade. Each terminal has two spring leaves, a lance under a slit and a crimp tail. The orange lock snaps between flush and service. The spare rests in its blue nest beside the red scrap tray. Fixture positions vary. Blade drag reveals the hidden weak cavity and leaf pressure. Home and lock-stop tolerances are 0.5 mm.

1. **Test the originals.** With the lock flush, test each seated terminal. Pass the 12 mm witness line and lightly touch its internal blade stop. Each stop, including the spare’s, has a different hidden setback. Watch carriage travel (`blade_depth_mm`) and wrist resistance. The draw gauge arms (`draw_ready`) when tip contact exceeds 0.005 N. Draw back against both leaves through the 11–8 mm band. Either arm shows `draw_count` and the last `draw_N`. A sound contact reads 4–6 N and the weak one reads 1–2 N. Draws can be repeated.
2. **Remove the weak terminal.** After all four tests qualify, open the lock to service. Feel spring resistance at the lance’s hidden unloaded height. The slit rim can also load the wrist. Press the weak lance down at least 0.22 mm with at least 1 N while pulling directly on its crimp tail to start withdrawal (at least 0.1 mm). The shoulder clears after 1.5 mm. It can catch again if pressure eases or the lock closes before clearance, or upon returning home. Retry if needed. Leave the terminal resting wholly inside the tray and the three sound originals latched throughout.
3. **Prove the spare.** Enter from the rear with the lock open, within 1 mm laterally and 1.5 mm vertically. The shoulder clicks when the spare reaches home within 6° of seated orientation. Retry a missed entry. At service, the spare must stay seated under a 5–7 N rearward crimp pull for at least 0.3 s.
4. **Close and retest.** Close the lock flush. Repeat the full blade test on the replacement for a sound reading. For the final 1 s, keep the blade clear of the front face, the lock flush, all four terminals seated and the scrap resting in its tray. Leave hands and tools clear of contact and attachments, vacuum off and workpieces still (under 0.01 m/s and 0.1 rad/s). Keep workpieces off the room floor, movable under gravity, using only the supplied mechanisms.

**Any permanent damage fails the repair.** Damage and proof use the sliding 0.1 s median on each part, sampled at 30 Hz with 0.05 N load allowance. Loads from both hands count. Moving one arm can load a part held by the other.

- Above 2.5 N axial blade thrust on the internal stop, its stamped tab folds flat. The wrist also feels leaf drag before the tip bottoms.
- Each crimp waist has a hidden width. Look between its collars or feel where the jaws stop following their command. Either arm shows the highest waist squeeze as `barrel_squeeze_N`. Above 9 N across a waist, both jaws combined, it buckles.
- Pressing a loaded lance more than 0.75 mm below its unloaded height relative to its terminal flattens it and loses retention.
- More than 5 N on the eye along the slide into either end stop tears that wall. Wrist load rises as the slide stops.
- More than 6 N across the blade against the connector or housing spreads the nearest mouth. Vertical load counts.
- More than 12 N rearward on an engaged tail folds its shoulder. Either arm displays `engaged_tail_N`. A guarded move senses it but can overshoot.

Select a hand with `use_arm()`. The other holds position. A design printed for both arms costs two prints.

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
