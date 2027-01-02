# Time a sewing machine hook

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Reset the rotary hook timing and clearance after a needle strike, then prove the repair by hand.

The needle plate and bobbin case are out. The gold hook point
passes behind the needle at the scarf, the flat on its back (+y). It moves toward +x as it
crosses the needle centreline. The folded heel sits farther back in the service window.

From above, the rear handwheel runs counterclockwise. Two red lines bracket its index.
The fixed red line marks top dead centre. The blue shaft mark turns twice per wheel turn.
Hidden gear play can delay it on reversal.

The recessed stud on the right loosens counterclockwise. Blue marks its starting position.
Both dials have 10° divisions. The stud releases a split bush. The loose hook can turn and
slide along the shaft. Tightening can shift both timing and clearance.

Stand position, starting angles and gap vary. The wrist load, moving marks and gauges
reveal hidden drag, bush movement, release angle and spring response.
The first release centres the spring seat. Returning to the old stud mark can then crack
the hub. Thrust rises sharply when the spring flattens.

### Reading the head

The bar ruler has 1 mm divisions, a red index and a blue low-point pointer.
The front panel reads from top to bottom.

- Scarf clearance including needle deflection, 0.1 mm per division, then clamp thrust,
  5 N per division. Both start at zero on the left. Green marks the working bands.
- Stud travel near release, 1° per division. The pointer moves left as the stud loosens.
  Blue means zero thrust. Yellow marks 2° beyond zero. Red marks the travel limit.
- Peak loads, left to right, for needle and point, then wheel support and heel.
  The vertical gauge shows peak external stud load. Yellow marks half the damage limit,
  red the limit. Each pointer holds its peak up to red. One move can carry it past yellow to red.

### What must pass

1. Pass bottom going forward. The setting is **2.0 ± 0.3 mm** above bottom in the first
   half of the upstroke, between 180° and 270° from top. Reversal means backing up more
   than **0.25°** from the furthest forward wheel position. After reversal, pass bottom
   forward again before setting.
2. Open the bush (thrust below **0.8 N**). At the setting, the loose point must be
   on its upper arc behind the needle, within **0.5 mm** of centre in x, with
   **0.4–0.9 mm** clearance. One loose alignment suffices.
3. With the bush locked at **25–35 N**, the point must cross the centreline going forward
   on its upper arc behind the needle, at the same setting and clearance.
   A working pass is one below mid-stroke (less than 16 mm of rise).
4. From that crossing, advance the wheel at least **720°** with at least two more good
   crossings. Until parked, every working pass must be good and the bush must stay
   locked in band. Reversal or any needle contact cancels the proof. The robot and tool
   must stay clear of the bar, hook, slide, shaft and stud. After any breach, the proof
   restarts at the next good crossing.
5. Park within **5°** of top for the final **1 s**. Keep the robot and tool clear of
   the whole machine, including the housing.
   Leave nothing attached and switch vacuum off. The wheel, stud, shaft, slide, hook, bar
   and needle must stay below **0.01 m/s** and **0.1 rad/s**.

### Permanent damage

Contact readings average force over short, equal intervals. Damage is permanent if most
readings in any **0.1 s** exceed a limit. A guarded move can overshoot its force setting
before the hand stops. You can retry missed engagements.

- Wheel push above **6 N** bends the bearing support.
- Stud push or squeeze above **18 N** bends the guide or crushes the head.
- More than **4°** past zero thrust bends the retaining tongue. Clamp thrust above
  **60 N** cracks the zinc hub.
- Above **4 N** the heel buckles. Horizontal load above **4 N** bends the needle.
  Above **7 N** the ground point chips.

For wheel and stud push, add the magnitude of each contact pair's net normal force.
Opposite pushes from different pairs still add. With jaws fitted, all stud contacts also
count toward squeeze along the closing axis. Add both sides. The higher of push and squeeze
counts. Loads on separate faces of the heel, point and needle add up. A squeeze can
show in jaw opening even when the wrist feels little.

Keep the machine intact under gravity with its original joints enabled. Move it only by
contact. Robot requests use metres and degrees. World z is up.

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
