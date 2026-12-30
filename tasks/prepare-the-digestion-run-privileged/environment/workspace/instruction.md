# Digestion run: stir bar, sample tube and sealed lid

You operate a Franka Panda arm in a live episode. You design its tools and the station prints and mounts them. Each request acts on the same bench. There are no resets.

## The task

Prepare the digestion vessel for the next run. Follow the work order below. Leave the vessel sealed, with the clean stir bar on its floor and the open sample tube hanging above it.

**Open the lid.** The steel lid sits flush in a recess. It can bind if it tilts. Part of its face is paper. Each captive screw has a hidden thread hand. The screws share a friction setting. The wrist feels resistance and the camera shows whether a head turns. The clamp releases when both screws have backed out 720°.

The screws bear on two spring shoes. Unequal shoe travel can crack the ceramic seal during opening or closing. Hidden cams change the rate of travel during a turn. In the `seal_scale` view, the blue and pink pointers match the marks by the screws. The scale has 0.05 mm divisions. The gap between the pointers shows how much the seal is bending. The wide flag shows its condition.

**Exchange the stir bars.** Once the clamp releases, the centre of the used brown bar must rise above the lid seat or pass outside the vessel. Put it in the blue wash tray. Its centre must be between floor and rim and at least 2 mm inside the walls. Then put the clean white bar from the grey tray into the bore. Its centre must be inside the bore, between the floor and 5 mm above it.

The clean bar has a thin glass jacket. Its width and breaking load vary. Opposing jaws can crack it while the wrist reads zero. The measured jaw opening can differ from the command when the glass resists. A strain band shows the load. A lamp beside the seal scale repeats the band.

**Remove the sample tube and cap.** The white rack holds six recessed caps. Only the quartz tube with the orange cap is removable. A spring retainer holds its three collar ears. The flange hides the exit windows and the clearance under the spring. The window angles, widths and spring clearance vary between wells. The wrist feels the spring load. The pointer in the `rack_scale` view shows retainer travel in 0.5 mm divisions. Too much travel bends the retainer permanently.

The tube foot must move at least 30 mm sideways from the well centre before the cap comes free. The grey stand has a socket. The cap has a hidden thread hand and a narrow bleed port at a hidden angle. Tightening loads a thin sealing lip. Pressure also loads the lip as the last thread lets go. The cap releases after 150° in the opening direction relative to the tube. At release the remaining pressure must be below the lip's breaking load, or the lip tears immediately.

In the `cap_gauge` view, the yellow pointer reads chamber pressure in 10 kPa divisions. The pink pointer reads lip load on a pressure scale with 2 kPa divisions. A blue lamp shows gas flowing through the port. Put the loose cap in the green tray. Its centre must be inside the walls and its lowest point within 4 mm of the floor.

**Hang the open tube.** A bronze guide and a blue keeper sit above the seat. Each has three windows. Their angles, the seat depth and the hand of the keeper ramps vary. The open mouth shows the seat. The side pointers in the `holder_scale` view show which part is carrying load. A level collar can rest on an edge and look seated.

All three ears must lie fully under the flat keeper face, clear of the ramps and windows. Confirm capture before the lid goes back. The keeper pointer must reach its green mark (0.22 mm) under load from the collar, with the arm and tool clear of the keeper. Losing that engagement cancels the proof. The collar must finish within 1 mm of seat height and within 2 mm of the vessel axis. Tube tilt at the seat must be within 3°.

**During handling.** Keep the open tube within 15° of upright. With the cap on or off, while the foot is inside the vessel its downward speed must average at most 5 cm/s over any 0.1 s. At all times the tube may push on the vessel with up to 25 N. The same limit applies separately to the arm and tool together. Count the vessel walls inside and out and both spring lands. The lid, screws and black fixture plate are separate. Add the net pushes from each contacting body, including each jaw.

The force and damage limits apply to sustained loads. A load is sustained at a given level if it reaches or exceeds that level for most of any 0.1 s interval. Short peaks on either side of a dip count together. The same rule covers shoe strain, spring travel and lip load before the cap comes free. Amber warns at 55% of the installed damage rating and clears on unloading. The seal, glass, rack retainer and cap lip each have a hidden rating. Red on any indicator means permanent damage. The bronze guide bends at 2.2 mm of sustained travel in either direction and the blue keeper at 1.8 mm.

**Close the lid.** Bring the lid within 0.4 mm of seat height and 1 mm of the vessel axis. Keep tilt within 1°. Align the slots with the screws within 6° in either half-turn orientation. Each screw must gain at least 360° of tightening with the lid seated. Removing the lid cancels that progress. Finish with both screws within 30° of their stops and the clamp engaged.

**Release and finish.** For the last 1 s keep the bars, cap, tube and lid in their stated places, free of arm or tool contact and suction. For the capture proof and final release, a push of 0.04 N counts as contact. These parts and both screws must be still, below 1 cm/s linear speed and 0.1 rad/s angular speed. A drop fails the run. A drop means a workpiece pushes on the room floor with more than 0.5 N, or a bar or lid centre, tube foot or cap base reaches more than 20 mm below the bench. Workpieces move under gravity. Only the built-in mechanisms and tool suction may hold them by a joint.

**Motion and coordinates.** The fixtures, bore size, bar poses and part orientations vary. Check clearance for the whole arm. A wrist guard can overshoot or stop short of the target. An arm link can strike the vessel with little load at the wrist. The planner pauses before a detour around the base or a change of arm posture. A guarded stop reports the actual hand position. Repeating the same pending request accepts the detour.

Use metres, seconds and degrees. World z points up. The base is at (0, 0, 0.872) m. Quaternions are (w, x, y, z). The tool centre point (TCP) is between the stock pads or at the design's `tcp_mm`. The tool normally points down. `./robot spec` lists the stock hand dimensions. At zero yaw the jaws close along world y. A flange tool turns with the wrist. A wrist stop can force a longer turn or a refusal. Hand speed can peak at 1.5 times the requested average.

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
