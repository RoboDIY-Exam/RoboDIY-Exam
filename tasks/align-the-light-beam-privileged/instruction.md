# Align a light beam with two mirrors

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the second mirror and align the clamped beam through both target circles.

A hooded LED lights the first mirror. Replacement glass stands in a comb. Both mounts have recessed adjusters and clamps. The raised flag catches the near spot. Lowering it exposes the far screen. Both targets have millimetre rulings.

1. Seat the glass silver face toward the light, within 1.5 mm sideways and 0.7 mm in height. Cover all three brass pad centres with the green back. Allow 0.4 mm at each pad and between the closed keeper and its witness. Release the glass. You can reseat it.
2. With both clamps open, centre the near spot, then read the far spot. Both centres must fall within 1 mm of their bullseyes at the same open setting. Allow 0.5° drift per adjuster across each pair of readings. Read with the flag within 5° of upright or flat.
3. Close both clamps and read near, then far. Reopen both and correct for the shift. At least one head must move beyond the drift allowance from its first locked far reading. Relock both clamps.
4. With both clamps closed, hold each spot centred for one continuous second, near first. Keep the mounts clear between holds. Keep the flag down and released throughout the far hold until the episode ends.

For every reading and to confirm the open correction, keep the glass seated and retained, release anything held and stay clear of both mounts. Leave all parts under gravity with their original joints. Suction cannot hold them.

The button nearer the far screen lowers the flag. The other raises it. Both caps park level. Each cap’s brass stripe marks its bearing. The collar lines up with that stripe by sight or touch. Its top marks where the slide starts loading the bronze stop leaf. Bearing positions and stroke lengths vary independently. Pressure away from the stripe levers the cap against its retaining pin. A white patch warns before the pin shears and the cap folds. The rocker unloads at the snap. A short stroke can be retried. Above 0.40 N along the slide, the stop leaf takes a permanent set. Either failure rejects the assembly.

The keeper snaps to its witness at the detent. Its bronze ear gives along the slide and turns white before it tears. A torn latch springs open on release.

Each bronze clamp tab bears on a narrow lower finger for thrust and an upper finger for return. Their lateral positions vary independently. Behind each tab, the raised silver guide end in the nearer row marks the thrust finger. The raised brass end in the farther row marks the return finger. Each shows the bearing line and width by sight or touch. Beyond either edge, vertical force times distance from that edge gives the bending moment. Lifting by friction also loads the return finger. Above 0.004 N·m on either wing, the tab folds and the shoe loses its lock.

The ground rim and three green lands are uncoated. Normal force above 0.50 N on bare silver scuffs it and rejects the glass. The ray goes dark on a scuff or bare land. The sill gives under the glass. A white stripe on the rim warns before the bevel chips. Count each body's push separately, adding both jaws of one gripper. Exceeding a limit for more than half of any sampled 0.1 s interval causes damage. Damage is permanent. A jammed part can stay loaded at rest.

Each recessed screw has a sprung bearing on a thin bracket. A brass ledge beside each guard marks the slot lips by sight or touch. Their heights vary independently. Bottoming or leaning on a lug bends the bracket. The ledge turns white before yield. A bent support stops the screw feed.

The glass, pins, ear and screw supports vary in strength. White marks stay visible after release. The scales on `load_panel` show bevel, both stems and silver. Windows repeat the rim and stem marks. On `flag_panel` the scales show lowering and raising pins, then their stops. Windows repeat both cap marks. On `tab_panel` the scales show the ear and both clamps. Its window repeats the ear mark. Left pointers show current load, right pointers sustained peaks. Amber warns. Red marks the limit. A squeeze can feel quiet at the wrist.

Both mounts shift. The comb shifts and turns. The hood hides the starting ray. Screw travel, drag and clamp take-up vary. Turning resistance and spot movement reveal them. World z points up. Positive yaw turns counter-clockwise from above. Hand positions and jaw openings are in metres, move errors in millimetres, hand angles in degrees and arm joint angles in radians.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 960 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
