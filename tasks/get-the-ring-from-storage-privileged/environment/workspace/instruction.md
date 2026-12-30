# The ring in the cash box: pot, key, lock and lid

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Put the cash-box ring in the pink jewellery dish. Leave the inner tray on the blue mat and each herb pot on its own saucer. Keep every part off the room floor throughout.

### What you can see and feel

One of the three pots covers the key. Each pot has three beads around its side. The widest is a carrying collar. The other two are thin clay. The difference shows in the side profile and can be felt at contact. The pots vary in size and weight. The wrist feels the weight when a pot bears down on the tool. Never tip a pot past 30°, even briefly.

The lock is recessed. Its opening direction, resistance and release angle are hidden. A line shows how far the cylinder has turned. The wrist feels resistance. When the cylinder first reaches its release angle in the opening direction, the cam frees the lid and a green flag appears. At that instant the centre of the key bow’s underside must be within 5 mm of the lock axis and within 18 mm above or below the seat. The key may stay in the lock.

The hinged lid has a magnetic catch. Three marks at its notch identify pockets beneath the folded metal edge. Only the deepest pocket has a backing shoe. Its position and the pocket depths are hidden under the fold. The wrist feels the back of each pocket, and the distance travelled shows how far it admitted the tool. Even at the backed pocket, the leading lip is thin.

Each side of the tray has an ear held by a spring bolt. The bolts can open in different directions and travel different distances. Each eye shows its bolt moving. The wrist feels the spring and the increasing resistance at the buffer. A tongue can clear its ear and still spring back. Both bolts must be parked when the centre of the tray’s underside first reaches the top of the front block. A parked bolt stays open on its own.

Under the tray, velvet holds the ring in a slot. The pull of the velvet and the strength of the lid catch vary. The wrist feels each give way. The ring can still be in the slot after the velvet lets go. Its band is visible. The layout varies between scenes.

### Damage

Each strain mark turns amber at 55% of its limit and clears when the load comes off. Red means permanent damage. The limits apply to loads sustained over about 0.1 s. A single command can pass the warning and damage the part before it ends. Opposing jaw forces add at the part. They can cancel at the wrist while the jaws stay wider than commanded.

| Part | What breaks |
|---|---|
| Pot wall, lip and decorative beads | Direct robot or tool load above 22 N cracks the clay. A mark shows on the top edge. The foot bears separately. |
| Carrying collar | Direct robot or tool load above 48 N splits it. Its mark is on the opposite top edge. |
| Key blade | Torque above 0.36 N·m between blade and cylinder twists the blade. Its mark is beside the flag. |
| Lid hem | Direct robot or tool load above 4 N on the unsupported folded lip creases it. The mark is above the notch. |
| Bolt buffer | Compression above 6 mm crushes it. The front mark on the guide shows the strain. |
| Tray ear | A bolt pressing on its ear above 16 N creases the metal. The rear mark on the guide shows the strain. |
| Ring | Direct robot or tool load above 12 N chips the enamel. The mark is on the band. |

### Finish

- Centre the ring within 40 mm of the dish centre. Its lowest point must be from 1 mm below to 10 mm above the dish floor.
- Leave the lid open at least 95° or closed to within 3°.
- Centre the tray within 40 mm of the mat centre. Its underside must be within 3 mm of the mat top and its tilt at most 3°.
- Centre each pot within 15 mm of its own saucer centre. Its foot must be within 3 mm of the saucer floor and its tilt at most 5°.

Allow 0.25 mm for settling on the seating, lift and placement measurements, and 0.1° on pot, tray and lid angles.

Hold these placements with both bolts parked for the last 1 s. Release any suction hold and keep the whole robot and tool clear of all movable parts, including the key and cylinder. Every part must settle below 10 mm/s of motion and 0.10 rad/s of rotation throughout the hold. For robot, tool or room-floor contact, a sustained push counts at 0.07 N on the ring, 0.25 N on the key and 0.5 N on any other movable part.

### Progress credit

The milestones count in order. They are a pot lifted, key exposed, key seated, lock released, lid open, both bolts parked, tray on mat, ring in dish, pots back and job complete. The handling and finish rules decide success.

A pot lift counts at 20 mm. The key counts as exposed when its pot rises more than 30 mm or shifts sideways more than 70 mm, or the key itself moves sideways more than 20 mm. For seating, the centre of the bow’s underside must lie within 2 mm of the lock axis, from 10 mm below to 4 mm above the seat. The lid milestone uses the open angle given above. Covered parts appear in the privileged view as they are uncovered.

### Robot and tools

Positions use metres, times use seconds and angles use degrees. World z points up. The robot base is at (0, 0, 0.812) on the dresser. Quaternions are ordered (w, x, y, z). The tool station has a 250 × 150 mm opening.

`move_hand` moves the working point of the mounted tool. For the stock fingers this is the centre between the pads. For a printed design it is the specified TCP. At zero tilt the tool points down. At zero yaw the jaws close along world y, and at 90° they close along world x. The tool’s x axis runs across the fingers. Tilt rotates the tool about the jaw axis. Yaw follows the shorter turn unless the wrist limit intervenes. The reply reports a detour or a refused move.

The stock fingers open to 80 mm. Their tips are 18 mm wide and 15 mm thick and reach 112 mm below the flange. The hand body is about 200 by 63 mm. Its lower face is 66 mm below the flange. A finger drive pushes with about 3 N per side for each millimetre between the commanded and actual opening, up to its force limit.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
