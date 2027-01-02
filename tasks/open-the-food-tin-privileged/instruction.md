# Open the food tin

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the tin on the bench opener. Leave the loose lid face up in the blue scrap tray.

The recessed handwheel turns the chuck one for one. A brake holds it between turns. Rim height, seam thickness, brake drag and piercing force vary. The wrist feels the combined load on the hand. In the `scales` view, the white bar reads the cutter spring and the green bar reads the depth shoe spring. Each spring force can differ from the contact force at the tin, especially as the head moves.

**The cut.** Make the first puncture within 1.5° of the red start mark. At 18–22 N on the cutter spring, the cutter pierces, its load drops and a 3° black arc appears. Rolling from a cut edge with at least 7 N on that spring extends the cut either way. Bright metal is still joined. Cut all 360° and park the head within 0.5° of its upper stop. With the bridge gone and the head parked, lift the lid until its underside centre rises at least 9 mm above its seat.

**Damage is permanent.** The sustained load or bend over any 0.1 s counts. A lone spike does no damage.

- **Wheel collar.** The short blue bar shows net push on the wheel. Pushes from separate tools, robot links and both jaws add up. Amber lights at 4.4 N. Above **8 N** in any direction, even at rest, the collar cracks and red stays lit.
- **Cut edge.** Too much cutter contact force curls the edge while rolling. Rolling means at least 0.2° of travel in that time, including reversals. The limit varies with the tin. The lamp above the white bar turns amber at 55% of the contact force limit, even at rest. Red records a curl.
- **Seam and bridge.** The shoe lamp turns amber at 19 N of spring force. The seam buckles above **36 N** of contact force between shoe and tin. The red bar reads upward tension in uncut metal. Amber warns at 4 N and the bridge tears above **8 N**. Each segment above zero is 1 N on the blue, white and green bars and 0.25 N on the red bar.
- **Keeper and guide.** A bronze keeper overlaps the lid. Its position and reach vary. Its lamp beside the white bar warns at 1° of upward bend. Above **4°** from rest the keeper takes a permanent set. The opposite spring guide has hidden clearance. Its amber lamp below the bars lights at 0.15 mm of outward travel. Above **0.90 mm** the guide bends permanently and red stays lit.
- **Weighing pan.** The empty slope, support point and spring stiffness vary. Three dials show the heights of the red-orange, blue and green spots in millimetres above a common level. An off-centre load changes the readings. Excess bend from the empty slope permanently sets the springs, even under the lid's own weight. The lowest amber lamp warns at 55% of the tray's hidden limit. Red records permanent set.

Wheel, cut-edge and pan warnings stay visible for 0.4 s after load eases.

**Finish.** For the last second, leave the lid released and supported by the pan, wholly inside the tray walls and within 10° of level. Its underside centre must be within 2 mm vertically of the pan face. Keep the head parked, both hands and tools clear of the work and bench, vacuum off on both arms and all parts still. Throughout the job keep the centre of the tin seat within 1 mm of its starting position. Keep all moving parts off the floor.

Both arms face +x. The right starts active. Switch with `use_arm`. The other arm holds position. Each arm has a station. Copies count separately against the shared print allowance. Fixture positions and wheel indexing vary. Use metres, seconds and degrees, z up. Positive turns run counterclockwise from above. Rim angles start at the mark and increase as metal passes the cutter on a positive turn. Quaternions use (w, x, y, z). The bench is at z = 0.80 m. Views are `overview`, `head`, `drive`, `rim`, `scales`, `tray`, `wrist` and `wrist_left`.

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
