# Adjust the flat beater of a stand mixer

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Fit the replacement beater and set its clearance to the fitted bowl.

With the unplugged mixer head raised, fit the slotted hub to its pin. Released in its pocket, it must hang no more than 3 mm above its starting height.

The bayonet’s entry depth and cam profile are hidden. The pin line appears at the lip. Past the mouth the cross-slot can climb, run level or descend. The visor shows which side is loaded as the pin turns. The white visor bar lights at 1 mm of lift against the retainer. More than 2 mm ejects it. Pulling down on the bridge before the drop pocket bends it. Pink warns at 0.6 mm of deflection and more than 1.2 mm tears it. Both warnings hold until their side unloads. Green shows the pin has reached the pocket.

An off-centre lift can twist the ear against the lip even at fixed yaw. The wrist feels side load. A blue light warns at 0.15 N·m about the shaft and stays on until release. Above 0.30 N·m the ear breaks. A broken ear, torn bridge or ejected retainer drops the beater.

Latch the head within 1° of horizontal. Survey all four brass marks. For surveys and readings, hold within 6° of the mark for 0.1 s. Mixer placement varies. Bowl height, tilt and the tightest mark are hidden. Sight the toe through the cutout.

With the head latched, amber shows direct toe pressure of at least 1 N on the bowl. Red signals a turn under load. More than 6° farther forward permanently fails the job. To clear red, raise the head and turn the screw at least 3° counter-clockwise from its setting at red, viewed from above.

After the fourth mark, raise the head and adjust the recessed screw at least 3° from its setting there. Its slot angle is hidden. The slot feels deeper than the lips. A total push above 10 N on the lip tops folds the crown and the screw slips. Above 12 N against the bowl, the toe enamel chips, even through a trapped blade. All damage is permanent. Use the 0.1 s median for damage limits, bowl pressure and gauge push.

Relatch the head. Start and end each stroke with the blade outside the swept circle. Keep the wheel on its mark throughout. At each reading, keep the hand or tool touching the blade or its tab. Rest the blade flat on the bowl, heel to measuring end. Keep the toe within 5 mm of the blade’s centreline.

At each mark the toe must be over the 1.4 mm blade, with the stripe at or past the toe. At the tightest mark the 2.0 mm blade must stop against the toe. Its stripe must stay short throughout. Read under a 1–3 N push, with the peak in that range. The sprung tab shows the push. A missed reading can be repeated.

After the readings, turn the latched wheel by hand at least 360° net in either direction. Keep that travel through the finish. Opening the latch or letting a leaf enter the sweep or touch the toe restarts the turn. Repeat the readings if the head rises or the screw shifts more than 3° from the checked setting.

For the final 1 s, keep the arm and tool clear of mixer and gauges. Leave the head latched and the beater hanging clear of the bowl. Neither hub nor toe may move more than 1 mm. Handle parts only with the robot. Leave them free to move under gravity with only their original fixture joints.

API distances are metres and angles are degrees. Quaternions use (w, x, y, z). World z points up. At zero yaw the jaws close along world y and tool x points along world x. The TCP is the tool’s working point.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 960 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
