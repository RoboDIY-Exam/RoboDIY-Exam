# Thaw the frozen cells: dewar, cryo tube, warm medium and dish

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Move the red-lidded tube from the dewar to the empty well in the thaw block. Open the tube in that well. Return the stopper to the dewar. Stand the middle flask from the water bath on the cork mat. Lay the glass lid beside the petri dish. You can do the jobs in any order the parts allow.

### At the bench

**Dewar.** A heavy blue stopper sits flush in the collar. Its silver dust shutter covers two steel shoulders that carry the stopper. Their direction, the stopper's weight and the seal strength are hidden. Wrist load and movement of the blue cap show when the shoulders bear weight. The shutter can catch while the cap stays put. Once the seal releases, the stopper sits loose. For removal credit, its top must rise at least **60 mm** above the collar. Returning it after removal earns the closing stage.

The shutter springs back until it yields. Above **3.6 mm** of rise its spring bends permanently. Above **14°** of twist in either direction its locating tang kinks. Both limits are relative to the blue cap. Near half the rise limit, an amber band appears in the side view. Near half the twist limit, the white index reaches an amber dot in the top view.

**Tube and thaw block.** Frost holds the red-lidded tube among the blue lids. The free well is among the white lids in the thaw block. The tube settles snugly into the well. Its red lid has a hinge and a latch tab. The frost and latch strengths are hidden. Release shows in the wrist load and in the movement of the tube or lid. The latch opens only once.

**Water bath.** The cover exposes the middle flask's neck. Opaque water hides the guide and keeper on its foot. The direction and distance to the guide exit vary. The neck moves with the foot and stops when the guide blocks it. The foot can be caught again while it is still in the guide. A separate clamp resists lift even at the exit. The wrist feels the hidden clamp strength as the flask comes free.

The keeper bends permanently if the captured foot rises more than **1.8 mm** above the bath floor. The wrist feels a downward pull, and the orange neck band rises against a fixed white line in the `bath_sight` view. A sideways push above **18 N** between the flask and guide bends the guide and can jam the foot. The band movement and side load at the wrist give warning near half the respective limits. Keep the flask within **20°** of upright throughout.

**Petri dish.** Condensation holds the glass lid on the dish rim. Two clips retain the ears on its transport band. Seal strength, slot direction and distance to the openings are hidden. A white patch on the glass shows lid movement. The seal can release while either clip still holds. The dish is loose on its silicone mat. Keep the lowest edge of its base within **2 mm** of the mat throughout.

A push above **18 N** between the glass and dish cracks the lid. This can happen even after the seal releases. Each clip snaps if the lid loads it above **4.5 N**. In the `dish_carrier` view, the centre lamp on the front of the panel shows rim pressure. Its small green light becomes a wide amber bar under load. The outer lamps each show one clip's load. The lamps work even when the wrist feels little force. Each goes amber just above half its damage limit and returns to green when the load eases. Red means permanent damage. Cracked glass shows a hairline. A broken clip falls clear.

**Nearby parts.** Leave the fixed tubes and outer flasks in place. Keep the total push from the robot and its tool on these neighbours within **15 N**. Both jaws count even when they squeeze the same neighbour and their forces cancel at the wrist. Overload limits apply to strain or pressure sustained over about **0.1 s**.

**Bench and floor.** Only the glass lid may touch the bare bench. No part may touch the floor. Even a brief touch counts. The same touch limits apply when the robot and tool must be clear at the end. A touch starts at a combined push of **0.5 N** on the stopper and shutter together, on the flask, or on the dish. It starts at **0.3 N** on the tube and snap lid together, and at **0.2 N** on the glass lid.

### Before finishing

- Seat the stopper within **4 mm** of the dewar axis. Its top must be within **2 mm** of collar height and its tilt at most **2°**.
- Seat the tube within **2 mm** of the empty well's axis and within **2 mm** of seated height, with at most **5°** of tilt. It must also be in that position when the latch releases. Leave the lid open past **90°**.
- Stand the flask within **25 mm** of the cork mat's centre. Its base must be within **1 mm** of the mat top and its tilt at most **3°**.
- Lay the glass lid on the bench with its centre at least **95 mm** from the dish centre and its lowest point at most **3 mm** above the bench. Leave the dish within **15 mm** of its starting position on the mat, tilted at most **5°**.
- Hold these positions for the final **1 s**. Keep the robot and tool clear of the parts and release all attachments, including suction. Each part must stay within **1 mm** of where it began the hold.
- All seven moving parts, including the shutter and both lids, must stay present and intact throughout. At the end they must respond freely to gravity with only the fixture's own mechanisms connected.

The striped tool cabinet is fixed. The other stations, the slot and tab directions, the tube positions and the empty well can vary.

### Robot coordinates

Distances in robot commands are in metres and angles are in degrees. World z points up. The bench top is at z = 0.80 and the robot base is at (0, 0, 0.812). Quaternions use (w, x, y, z).

`move_hand` moves the working point of the mounted tool. For stock fingers this is the centre between the pads. For a print it is the design's `tcp_mm`. The tool points down by default. At zero yaw the jaws close along world y and the tool's x axis points along world x. Yaw rotates those axes about world z. Tilt turns about the jaw axis. The hand normally takes the shorter turn to a requested yaw. The reply reports a wrist stop or a change of route. A jaw blocked while opening or closing exerts force. The observed opening tells you where it stopped. The stock hand's dimensions are in the tool inventory. The station opening is 250 × 150 mm.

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
