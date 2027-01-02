# Mount a tensile test coupon

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Mount the coupon, fit the extensometer and proof-test the grip.

Switch with `use_arm left` or `use_arm right`. The idle hand holds position. Printing one design for both arms costs two prints.

A red dot moving against its own brass jaw scale shows tab slip. The gauge has two spring clips with red opening ears. White indices show the knives against the white waist lines.

Viewed from above, counterclockwise closes the red lever or advances the gold feed. Closing withdraws the tray. The green wheel trims the wedge seats. Tab friction, sideways play and wedge lead vary. Their effects show at the dots and bend meter. Above 10 N a second pad takes load. Its offset and trim response are hidden. Either can change sign.

### Read the instruments

In the `meters` view, readings increase toward +x. From +y to −y the rows show lever twist (1° per tick), tension (1 N per tick), in-plane bend, face bend (both 0.001 N·m per tick) and extension (0.1 mm per tick). Tension starts at the first long mark. The other scales read from centre.

Damage is permanent. Limits apply over 0.1 s, in either direction, throughout the episode.

- The lever scale shows amber at 2.5° of twist. Above 5° the coupling cracks.
- Both bend pointers turn amber at 0.009 N·m. The profile view shows unequal tab heights. Face bend above 0.022 N·m cracks the leaf coating. The witness limit in step 5 applies even at pickup. In-plane bend above 0.075 N·m cracks the laminate.
- A blue follower tracks the red extension index. An amber strip below the scale lights at 0.040 mm of lag. Above 0.070 mm the hairspring takes a permanent set.
- For each clip blade, add all pushes from the coupon. Above 16 N the knife chips the waist. Separately add all hand and tool pushes on that blade, including the ear and hook. Both jaws count. Above 18 N the ear folds. Neither sum includes the stand. Opposing pushes can cancel at the wrist. Watch jaw opening and the gauge view. A guard can overshoot. An indicator can cross amber during one move.

### Qualify the grip

1. Seat both tabs before the grips close. At entry the tray must be within 1 mm of the top and each face at least 13 mm off axis. Keep each tab centre within 5 mm sideways and 4 mm vertically of its seat as closure begins. From entry onward, keep every dot within 2 mm of band centre.
2. Close all four faces on the tabs and lower the tray at least 12 mm. Each waist line must lie at least 15 mm inboard of its jaw centre. Each face must bear within 0.2 mm of the tab side and within 4 mm of its centre height. Keep gripped tabs and fitted clips within 8° of upright.
3. Establish preload at 8–12 N with in-plane bend within 0.025 N·m. Keep the knives clear of the coupon. Only the feed may be touched during this reading. Repeat it if the seat is lost or preload is lost before the clips take hold.
4. Fit and release the gauge at preload. Keep each knife within 0.8 mm of its line. Blade faces must meet the waist sides to the same tolerance as the grips. Blade centres may sit at most 1 mm below mid-height. Each hook tip must reach inside the waist edge and underneath it, with 0.2 mm allowance at the underside. Zero is within 0.3 mm of centre.
5. Start directly from a released zero within the preload bend limit. Only the feed may be touched at zero and throughout the cycle. Hold 38–42 N at 0.4–0.9 mm extension for one continuous second. Through proof and return, stay between preload minimum and proof maximum. Keep the seat, clips and knife alignment. The proof bend band is ±0.040 N·m. **The witness cracks above 0.018 N·m of in-plane bend at any stage, including proof and return.** Limit each dot’s drift to 0.5 mm from its last released zero.
6. Return to preload and finish at zero. Hold for one continuous second with both hands and tools clear and all parts still. Loss of zero, feed contact or motion restarts this hold. Returning to preload before proof, leaving it after the final hold starts or breaking a proof condition spoils the cycle. Unload to 5 N or less before qualifying again.

Keep parts off the floor. Move them by contact. All parts must remain free under gravity with only the supplied joints. Use metres, seconds and degrees, with world z up and quaternions in w, x, y, z order.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
