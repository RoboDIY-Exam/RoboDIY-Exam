# Sample prep with two arms

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Unscrew the orange cap on the sample tube. Take the white magnetic stir bar out of the graduated cylinder and lower it onto the glass insert inside the tube. Screw the cap back on and leave the tube upright in its rack.

The blue rack holds five closely spaced tubes. Only the clear tube with the orange cap is hollow. Its rack hole keeps it upright but lets it spin. A green cap tray stands between the rack and the tall glass cylinder. The cylinder is clamped to a stand. The slippery bar lies at the bottom.

### The tube and cap

A slack sensor wire runs under the rack from the base of the clear tube. More than **150°** of tube rotation either way from its starting angle tears the wire. Count full turns. The red stripe is on the tube label and turns with the tube. The white tick on the rack stays fixed. A jaw can hide the stripe. The wire gives no warning pull before it tears.

All thread angles are turns of the cap *relative to the tube*. The thread hand and friction are hidden. At the factory stop there is a little play in the tightening direction. In the loosening direction the cap turns against resistance. It releases after **540°**. It stays at the same height as it unscrews. The tabs under the skirt can still catch under the amber thread lead if they miss its exits.

Lifting the cap bottom **5 mm** above the shoulder frees the entry collar. Its three gaps shift together to a new angle. Both their starting position and the shift are hidden. The gaps are visible on the open neck. A cap whose tabs rest on the lead sits high. A missed entry can be tried again. More than **12°** of tightening while the tabs bear on the raised lead permanently strips the thread start. Backing off reduces this angle. Unloading the tabs or dropping into a gap clears it.

To engage again, the cap must sit on the shoulder with its axis within **1.5 mm** of the tube axis, its bottom within the same distance of the shoulder, and its tilt within **4°**. A **20°** tightening turn in that position catches the thread.

The cap has a foam-backed face liner. First contact and the amount its backing can settle are hidden. After contact, some thread travel beds the backing and the rest compresses the facing. At a fixed angle the backing can keep settling, taking pressure off the facing. This bedding is permanent. Backing off relieves the remaining compression.

The window is dark when unloaded, yellow on contact and green from **6°** of facing compression. Resistance rises with the colour changes and eases as the backing settles. The seal must still be green after settling. On an intact liner, green that holds for **3 s** at a fixed angle confirms this. More than **24°** of facing compression splits the liner permanently, even if it later relaxes.

### Handling limits

The load ratings apply over **0.1 s**. The net pushes from both jaws, arms and tools add together. A squeeze counts even with the hand held still. Damage is permanent.

- The thin cap skirt creases above **26 N** when unsupported. A squeeze shows in the gap between the commanded and measured jaw openings. The neck supports a centred cap within the centring tolerance above while its bottom is within **6 mm** of the shoulder.
- The white jacket on the bar splits above **18 N**. Jaw opening and wrist force show when something resists the hand.
- The pale glass insert sits at a hidden depth. Its face is visible through the open neck and bears weight on contact. More than **20 N** on it from the bar, arms and tools combined cracks it. So does a landing after an unsupported fall of more than **12 mm**, measured at the bar's centre.
- The graduated cylinder, including its foot, breaks above **25 N** from the arms and tools.

### At the finish

The bar must rest on the insert. Its centre must be between the inner floor and shoulder and at least **0.5 mm** inside the bore wall. The cap must have come off its thread and caught again. The liner must hold a seal and all parts must be intact. Dark marks show damage to the wire, skirt, thread start, liner, bar or insert.

Keep the tube axis within **1.5 mm** of the centre of its original hole, the bottom within **2 mm** of its starting height, and the tilt within **3°**. The cap, tube and bar must never touch the floor.

Leave the parts in their finished positions and still for the final **1 s**. Both arms and all tools must be clear of the cap, tube, bar, insert and thread lead. Release every vacuum hold. Keep the parts as rigid bodies under gravity. Only the built-in task mechanisms and the robot's vacuum attachment may join a part.

### The cell

The fixtures can stand in different places. The capped tube's hole and starting angle, the cylinder bore and depth, and the bar's length and orientation can change. Neither mode reports the hidden properties. In privileged mode the cap fixture also reports the visible window colour as `clear`, `touch` or `sealed`.

Both arms face +x. The left arm is on the +y side. The right arm starts active. Select one with `use_arm right` or `use_arm left`. The other stays in place and keeps its grip. Each arm starts with stock fingers and uses its own station. Printing the same design on both arms counts as two prints.

Positions are in metres, time in seconds and hand angles in degrees. World z points up. Quaternions use (w, x, y, z). The bench top is at z = 0.80. The arm bases are at (0, −0.32, 0.812) on the right and (0, +0.32, 0.812) on the left.

`observe` reports the active arm and lists both arms under `arms`. The wrist cameras are `wrist` and `wrist_left`. `move_hand` moves the working point of the mounted tool. At zero yaw its jaws close along world y. At yaw ψ the closing direction is (−sin ψ, cos ψ, 0). Positive tilt leans the tool toward (cos ψ, sin ψ, 0). Yaw reaches 170° either way and tilt reaches 75°. The hand normally takes the shorter turn. The reply reports when a wrist stop changes or prevents it.

The stock fingers open to 80 mm. Finger jaws are position driven. When something blocks closure, force increases with the difference between actual and commanded opening up to the tool's force limit. Each station opening is 250 mm along world x and 150 mm along y. It is 340 mm deep. The hand enters pointing down with its long axis along x and its jaws fully open.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1200 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
