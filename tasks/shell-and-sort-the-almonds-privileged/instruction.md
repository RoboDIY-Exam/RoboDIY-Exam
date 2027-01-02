# Shell and sort almonds

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Recover two whole brown-skinned kernels for the confectioner’s ivory dish. Put all four empty shell halves in either wing of the blue bowl.

One almond rests low on two rails. Its pale seam faces up and its stem points toward the fixed brass anvil at −x. The second almond is hidden in the covered hopper at +y. The nuts vary in size, order and sideways position. The narrower nut can roll. The cracker position and wheel resistance also vary. Viewed from above, one anticlockwise turn advances the screw **1.5 mm**.

**Damage is permanent** and may leave no visible mark. An isolated spike is tolerated. A load or bend above its limit for two thirds of any **0.1 s** can cause damage, even with a dip in between. A steady squeeze counts. Each jaw’s net push counts. Add the pushes from both jaws, hands and tools on each part. Opposing pushes can cancel at the wrist while the jaw opening lags behind its command. Even in a slow move, a trapped part can overload before a force guard stops the arm.

**Protect both kernels throughout**, even in the hopper. A combined push above **15 N** from shell walls and end faces splits a kernel. A direct push above **6 N** from hands and tools punctures its skin. The amber lamp on the fixed anvil lights at **8 N** of wall and end-face load on either kernel or end compression on an unseated nut. It goes dark when the load falls. The lamp can light and a kernel split in the same move, even with the shell closed.

**Seating and cracking.** Each nut must sit seam up, centred between the anvils with both shoulders in the upper seats. The seats hold once both ends bear. Until then a slipped nut can be reseated. From presentation until the first crack, a total push above **14 N** from hands and tools across both halves buckles the shoulders.

The cracking load and the end that opens first are hidden. The wheel gives when end pressure cracks the shell. A pale gap remains at the open end when unloaded. Until the remaining bridge parts, advancing more than **0.25 mm** past that first crack with end load above **2 N** drives a rib into the kernel. Backing off does not reset the crack position.

Below that load, outward pressure on either or both upper lips at the open end can peel the bridge. The breaking moment and the springback of the wood vary. One lip clings to the skin and feels stiffer. An outward moment above **0.014 N·m** on that lip tears the lining.

**Guides and feed.** Both halves must leave their guides. From bridge release until the first half runs off its rail, a difference above **9 mm** in their outward distances from the screw axis bends the connecting spring.

With both guides clear and the screw at the red open mark or farther back, **3 mm** of downward plunger travel releases the second almond. An early light press can be retried. The red paddle’s support position and stiffness vary and are hidden. The top visibly tilts under load. Tilt beyond **4°** from level bends the flexure. A total hand and tool load above **6.8 N** bends the feed spring. Both limits apply throughout, including accidental hand contact.

**Deadline.** The first kernel and both of its shell halves must be in their dishes when the second nut first seats against both anvils. Missing this deadline spoils the order. Both nuts must be cracked, peeled and clear of the guides by the finish.

**Finish.** For the entire last **1 s**, leave the screw at least **3 mm** clear of the empty cradle. Keep both hands and tools free of contact and attachments. All six pieces must rest inside their dishes, between the walls and below the rims. Judge each kernel by its centre and each half by the centre of the original almond. Settled pieces move at most **1 cm/s** and turn at most **0.5 rad/s**.

Work by contact. Keep all ten moving parts free to respond to gravity. Leave the cracker’s guides and joints in place. No extra joints, suction attachments or direct pose changes.

Use metres, seconds and degrees, with world z up and quaternions in (w, x, y, z) order. Both arms face +x. At zero yaw the jaws close along y. Use `use_arm("right")` (initially selected, base at −y) or `use_arm("left")` (+y). The other arm holds its last command. Each has its own station and wrist camera. The print allowance is shared.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 780 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
