# Drill jig changeover: bushing, shim, clamp and pin

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change over the drill jig on the grey plate. The five milestones count in order. Open the clamp, scrap the worn bushing in the red bin, seat and prove the replacement, close the clamp on the replacement and shim, and hand over the finished jig with the pin set. Milestones can coincide. The shim can be ready early.

The plate is fixed. The fixtures, stands and bin can shift between jigs. Bushing length, pocket depths and starting angles vary. Spring forces and slot width are hidden. Marks and lights show the state of the jig. You can feel resistance at the wrist. None of the four workpieces holds vacuum.

### Draw clamp

The recessed hex bolt in the yellow-tagged pocket starts seated. Head marks show through a side window. Thread hand and friction are hidden. The head can stall under torque at the seat. Opening travel of **360°** releases the bushing and shim pad. The clamp locks again within **30°** of the original seat. Finish in that band. Full turns count.

### Bushings and keeper

The dark worn bushing sits in the guide well. Two ears hold it under a spring keeper. Ivory marks show the ear line. A brush hides two opposite passages for the ears and one pair of rigid backing buttons among five pairs of mounting points. Their positions vary. The ears have less vertical play under the buttons. The unbacked lands give under upward load and spring back when unloaded.

The worn bushing's centre must finish inside the bin walls, above the inner floor and at least **4 mm** below the rim.

The brass-coloured replacement starts in the blue ring. Spring shoes resist entry. A bushing caught on an edge can look seated. Seat it ears up. Its base centre must be within **0.3 mm** of shoulder height and **0.5 mm** of the bore axis. Allow at most **1.5°** of tilt.

White on the rim comes on at **0.25 N** combined upward load from the bushings on the buttons. Blue confirms proof. With the clamp open, the replacement alone must bear upward on the buttons at **6.5 N or more for 0.1 s**. Its ear line must be within **12°** of the button centres and at least **28°** from the nearest passage centre. Its base must stay within **8 mm** above the shoulder. Leaving either angle range or rising too high cancels proof.

### Shim and pin

The ground shim stands in the slotted stand. It belongs in the slot along world x in the black locator block. The pad can resist the shim while it is still clear of the floor. White on the block starts at **1 N** on the floor strip. All four bottom corners must be inside the slot. The lowest must be within **0.6 mm** of the floor. Allow at most **3°** of tilt.

At the last closure both the shim and replacement must be seated and blue must be on. You can reopen after a premature closure.

The pin sits flush with its stand. A spring shoe holds it in the low boss. A felt wiper covers the counterbore. Under it, a guide cartridge is shifted along world x relative to the rim. Both the shift and the floor depth are hidden. A light touch can find the floor, the opening beneath it and the side walls. A pin pushed on the rim centre can catch the thin ceramic lip. Set the centre of the top face **12.0 ± 0.3 mm** above that floor. Keep the pin centre within **0.3 mm** of the guide axis and tilt within **2°**. Either end of the pin or shim may face up.

### Permanent damage

The strain lights turn amber at **55%** of each rating. The insert and whole keeper ratings vary within the ranges below. Their exact values are hidden. The lands and whole keeper share a light. Amber can clear as the load falls. Red means permanent rejection, even if the parts still fit.

| Part | What breaks it |
|---|---|
| Bolt insert | Within 1° of the seat, torque above the 4.8–6.4 N·m rating cracks the insert. Count the hand and tool together about the bolt axis. |
| Unbacked lands | More than 5 N along the bore in either direction bends the lands. |
| Whole keeper | The assembly bends above its 18–25 N rating across the lands and buttons. |
| Pin guide lip | More than 12 N on the ceramic face chips its edge. The light is on the low boss. |
| Shim floor strip | More than 18 N on the strip sets its flexures permanently. |

The gauges use the middle of three consecutive **30 Hz** readings (**0.1 s**). For each bushing, count the size of its axial push on the lands and on the buttons separately. Add these loads for the whole keeper. For the strip and the ceramic face, add the net push from each body touching that surface. Both jaws count, as does force transmitted through the shim or pin.

Friction can hide keeper load at the wrist. The hand's force guard also feels the bore shoes. It can stop while the keeper is green. A single motion can still take a light through amber to red. An undamaged engagement can be tried again.

### Handover

Keep all four parts under gravity. Only the jig's own mechanisms may secure them. A drop is final if a part presses on the room floor with more than **0.5 N over 0.1 s** (two of three consecutive readings) or reaches **50 mm below the bench**. Measure height at the underside centre of a bushing and the centre of the shim or pin.

For the final **1 s**, keep the clamp closed, blue lit and all four parts in their required places, moving below **0.01 m/s** and **0.10 rad/s**. Leave vacuum off and nothing attached to the robot. The arm and tool must be completely clear of the parts and bolt, even if opposing forces would cancel.

### Conventions

- Units: metres, seconds, degrees. World z points up. The robot base is at (0, 0, 0.872) on a riser above the bench at z = 0.860.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The tool
  axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange
  tool's x axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit; stopped by something while opening, they push outward the same way.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1200 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
