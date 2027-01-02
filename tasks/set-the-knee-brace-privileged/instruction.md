# Set the stops of a knee brace

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Fit the blue extension stop to 20° and the orange flexion stop to 80°. Prove the brace under load. There is no patient.

The upper upright is clamped. The lower upright swings under a clear guard. Its orange index reads against the long scale. The yellow drive rib can flex. Angles increase counterclockwise from above. Green marks the two settings. The clear guard and windows are solid even where a depth camera sees through them.

The jig position varies. Its spring pulls toward one end. The direction and strength are hidden. You can feel the pull change through the swing. Each coloured needle shows the torque on one stop, in 0.05 N·m divisions clockwise from zero. The needle can lag when the load changes quickly. A stop is loaded above 0.01 N·m.

The blue dog starts at the low end of the toothed track and the orange dog at the high end. Each has a rocking pull ear. Each outer pointer has play that varies in amount and direction. The inner flag shows where the dog sits. Each dog has a low keeper and a higher clip. Their heights are hidden and vary independently. At a lift limit, the flag stops rising and the wrist feels resistance. The lamp on each torque dial glows amber when its guide bears about half its limit. It stays lit for one second after the load eases.

1. Move the sector between the dogs so both are unloaded.
2. Seat both dogs, in either order. Each flag must be within 5° of its mark, with its white band hidden and the dog within 0.4 mm of full depth. You can lift and reseat a dog if it misses.
3. Latch the common cover within 0.5° of flat. Its shoes can shift a partly seated dog. Visit extension, flexion and extension again. At each visit the upright must be within 2° of its mark. Hold each of the first two stops at 0.30–0.40 N·m for 0.4 seconds continuously. On the return, load the extension stop again.
4. Keep the cover latched and both dogs seated through the test and to the end. The cover springs open again when lifted far enough. If it opens or either dog leaves its seat, repeat the three visits with the cover latched. The upright may settle freely.

For the final second, keep both arms and tools clear of the brace and jig, with all grips and suction released. Any arm link or tool may exert at most 0.005 N on any one part of the brace or jig. Each moving part must settle to at most 0.01 m/s and 0.10 rad/s. All eleven moving parts must remain free under gravity on their original joints alone.

Damage is permanent. These limits apply to the typical load over 0.1 s, including during release and settling. Both jaws count in a squeeze. They can load a part while the wrist reads little and the measured jaw opening lags behind its command.

- The yellow rib buckles above 5.5 N. A rocking bar splits above 14 N of arm or tool load. Pulling up on a loaded stop above 10 N tears its ear.
- A push above 9 N against the keeper breaks its lugs. An upward pull above 9 N against the clip pulls it out. More than 2.5 N against a guide ridge breaks its tongue. Load in any direction counts, including during a straight vertical lift.
- A sideways push from a hand, track, cover or sector above 9 N chips a locking corner with less than 2 mm of engagement. The yellow line marks shallow engagement. A downward push from the cover above 14 N flattens a tip raised at least 2.5 mm.
- A push above 10 N anywhere on the cover cracks its hinge lugs, even if the cover is still or pushed sideways. The open cover is visible from the side, and a push against it can be felt at the wrist. The orange catch snaps above 2.5 N on the patch or its backing.

Both arms face +x. Select one with `use_arm right` or `use_arm left`. The right starts active. The other holds its command. Units are metres, seconds, degrees and newtons, with world z up. Quaternions are (w, x, y, z). At zero yaw the jaws close along y. Positive yaw turns counterclockwise. At zero yaw, positive tilt leans toward +x.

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
