# Robot vacuum service: brush guard, roller, hair ring and front wheel

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the vacuum. Remove the ring of hair from the brush roller and the pebble from the front wheel socket. Put both in the red bin. Return the roller, wheel and brush guard to working order.

The vacuum lies upside down on a table. Beside it are a wooden roller stand, a blue mat and the tool station. The vacuum, stand and mat can shift between jobs. The vacuum and stand can also turn slightly. The parts do not hold a suction seal.

### Brush guard

Two blue buttons sit in slots in the orange guard. The buttons look alike, but their springs and release strokes are hidden. Either side can release first. When one catch clears, that edge rises and can stay up while the other edge is still held. The whole guard springs up level when both catches are clear together. With the buttons released, the catches can engage again when the guard returns flat.

Either button can take up to **60 N** of push. For this limit, use the lower of the button load and the total force at the wrist. Once a button bottoms out, a downward push above **26 N** on that button splits its guide. Both jaws count together. The button stops moving, the wrist load rises and an amber mark appears on the loaded slider.

With one edge still held, rocking the guard beyond **3.8°** tears the retaining lip. A pale strain line appears on the rib as the guard tilts. Each mark appears at 55% of its damage limit and fades when the load eases. A mark can come and go during one move. Even on a guarded move, the force can overshoot the `--stop` setting and damage a part before the arm stops.

### Brush roller

The green bristles run between two white collars in a narrow bed. Keep the total push on the bristles within **15 N**, including pressure from both jaws. The roller has a round shaft at one end and a square end in a fixed drive socket at the other. A brown ring of hair grips the shaft. Its holding force is hidden. Under load the ring can cant and stick, or come loose and slide.

When the hair comes off, the shaft unwinds. The socket angle and the new angle of the square are hidden. A mismatch stops the square at the mouth and raises the force along the bed. If that push exceeds **12 N** while the square is out of line, the socket rounds off.

### Front wheel

The wheel unit sits flush in its socket. A steel bridge is visible between the grey wheels. The pebble lies in the well underneath. Its position varies. The wheel snap yields under load and lets go. Its holding force is hidden. Uneven edge heights and torque at the wrist show when the wheel leans. While the unit is snapped in, even a momentary tilt beyond **2.5°** breaks a hook immediately. The same brief tilt breaks a hook on return if the unit meets the socket under more than **10 N** of downward push.

### Completion

The guard and wheel both press home against springs of unknown strength. Their resistance can be felt at the wrist. Each clicks and stays down when seated. Either fits after a half turn.

- Both guard catches must hold. The guard must be within 0.8 mm of its seated height, within 2 mm of centre and within 1.5° of level.
- The roller's square end must sit 5 to 10 mm inside the drive. Its axis must be within 1.5 mm of the centreline and within 2° of the drive axis.
- The wheel must click in. Its top must be within 0.8 mm of flush, its centre within 3 mm of place and its tilt within 2° of level.
- The centre of each piece of debris must be inside the bin, between its floor and 30 mm above it.

Leave those conditions in place for the final **1 s**, with every part released, clear of the hand and tool, and still (at most 10 mm/s of movement and 0.1 rad/s of rotation). Leave all eight movable parts under gravity. Only the vacuum cleaner's built-in mechanisms may join parts. Leave suction detached.

Force limits and tilt at the retained guard lip are judged over 0.1 s. A part bearing more than **0.5 N** against the room floor counts as dropped. Parts may rest on the table. Excessive button or bristle load, a damaged part or a drop rules out full success. Completed service stages still count.

For stage credit, a removed guard, roller or wheel must move 50 mm up or sideways from its seat. Either job may come first. On the brush side, credit runs from guard off to roller out, hair in bin, roller back in and guard back on. On the wheel side it runs from wheel out to pebble in bin to wheel back in. A stage can count as soon as its prerequisite is met.

### Robot and tool coordinates

Use metres, seconds and degrees. World z points up, x forward from the robot and y to its left. The robot base is at (0, 0, 0.812) on the table riser. Quaternions are (w, x, y, z).

`move_hand` moves the mounted tool's working point (TCP). For the stock fingers this is the centre between the pads. For a printed tool it comes from `tcp_mm`. At zero yaw the jaws close along world y. At 90° they close along world x. Tilt is about the jaw axis. The wrist takes the shorter available turn and reports a joint stop or a change of route.

The stock fingers open to 80 mm. The jaws are position-driven, so the difference between the commanded and actual opening tells you when something is resisting them. The tool station has a 250 × 150 mm opening.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
