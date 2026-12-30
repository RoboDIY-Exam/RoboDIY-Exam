# Pull the bushing with two arms

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Pull the bronze bushing from the loose aluminium hub. Stand the bushing upright in the blue tray and leave the hub on the bench.

The hub is 60 mm across, 56 mm tall and weighs 0.45 kg. The bushing sits flush in its 22.6 mm blind bore.
The bushing is 22 mm across outside, 12 mm inside and 16 to 22 mm long. The tray is 140 × 100 mm outside and 25 mm high, with 4 mm walls. The bushing length and the poses of the hub and tray vary.

The press fit holds harder than the hub weighs. It releases when the whole lower rim lifts clear of its seat under a steady outward pull along the bore for 0.1 s. The release force is hidden. The wrist feels the pull. Depth images show the bushing moving relative to the hub and the hub rocking against the bench.

### Fragile surfaces

The dark jacket around the hub can take a permanent dent. Squeezing its sides or pressing down on its rim loads it. The porous bronze liner can crack under pressure inside the bushing or on its ends. Each has its own hidden strength. A film on the jacket rim turns amber before it dents. A film on the bronze rim turns violet before the liner cracks. Both colours are visible on camera and stay after unloading. **The violet film can appear and the liner can crack in the same jaw stroke, before you can look again.** The jacket can also fail in one stroke.

Six identical silver marks surround the bushing bore. Inside are oil passages with thin lips and a shoulder with solid backing. The pocket depth, passage directions, and the direction and height of the backing are hidden. They vary between castings. Changes in bore width can be felt in the measured jaw opening.

| Surface | What causes permanent damage |
|---|---|
| Green sight band on the lower jacket | More than **36 N** on the window cracks it. The load also counts against the jacket. |
| Bright rolled seal at the jacket rim | More than **16 N** toward the hub foot flattens the seal. The contact also loads the jacket. |
| Silver cover over the oil galleries | More than **18 N** toward the hub foot buckles the cover. |
| Unsupported lips inside the bushing | More than **10 N** outward along the bore tears a lip. |
| Tray insert | More than **12 N** between the bushing and tray creases the insert. |

Loads from both jaws and other touching hand or tool bodies add up on each surface. Opposing pushes can cancel at the wrist. Limits apply to sustained load over 0.1 s. Each overload leaves a permanent red mark. You can retry a missed grip while the parts are intact.

### What counts as success

- Keep both parts and the tray intact. The hub's underside centre must stay within **3 mm** of bench height at the end and must never rise farther than that, even when the hub rocks. Leave the hub within **5°** of upright. Neither part may press on the room floor with more than **0.5 N**.
- Release the fit. During extraction, the centre of the bushing's originally seated end must clear the hub face by at least **1 mm** along the hub axis.
- For the **final 1 s**, the bushing must stand in the tray, either end up, within **15°** of vertical. Its centre must be inside the tray walls. The centre of its lower end must be within **3 mm** of the tray floor.
- Throughout that hold, leave both parts still and both hands and tools clear. Each part must move at most **1 cm/s** and turn at most **0.1 rad/s**. A touch counts at **0.5 N** on either part, or at the bushing's own weight on the bushing if that is lower. Release any suction attachment.

### The two arms

The right arm starts active. Select an arm with `use_arm right` or `use_arm left`. The other arm holds its last pose and jaw setting. Both face +x and they can collide. Both start with stock fingers (T00). Each has its own tool station beyond its end of the bench. A design used on both arms counts as two prints. Print charges advance only the episode clock. Neither workpiece takes a vacuum seal.

### Conventions

- Use metres, seconds and degrees. World z points up. The bench top is at z = 0.80.
  The right base is at (0, −0.32, 0.812) and the left at (0, +0.32, 0.812). Quaternions use (w, x, y, z).
- In `observe`, `arm` names the active arm and `arms` lists both. The main fields describe the active arm.
  Left links and tools appear in contacts as `robot:L.<link>` and `tool:L.<tool>`.
  The wrist cameras are `wrist` on the right and `wrist_left` on the left.
- `move_hand` moves the active tool's working point (TCP). For stock fingers it lies between the pads.
  A printed tool uses its design's `tcp_mm`. For a finger pair this sets the height on the hand axis.
  The tool points down at zero tilt. At zero yaw the jaws close along world y.
  At yaw ψ they close along (−sin ψ, cos ψ, 0). Either arm accepts yaw within 170° of zero.
  Tilt is at most 75° about the jaw axis. Positive tilt leans the lower end toward (cos ψ, sin ψ, 0).
- The hand normally takes the shorter turn to the requested yaw. A larger rotation takes several requests.
  If the wrist stop blocks the turn, the reply reports the alternate turn or explains why the hand stopped.
- The hand body is about 200 mm along the jaw axis and 63 mm wide. Its lower face is 66 mm below the wrist flange.
  Stock fingers reach 112 mm below the flange and open to 80 mm. Each is 18 mm wide and 15 mm thick at the tip,
  widening to 21 mm by 24 mm. With `set_jaws`, force grows when contact blocks the commanded travel, up to
  the tool's force limit. This applies when opening and closing.
- The station opening is 250 mm along x, 150 mm along y and 270 mm deep. The hand enters from above with open
  jaws and its long axis along x. The printer's width limit is given by `max_reach_mm` in `./robot spec`.
  A tool extending more than about 240 mm below the wrist flange touches the box.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 245 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
