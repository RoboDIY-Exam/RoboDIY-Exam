# Set and prove the guarded DIP switches

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Commission the loose stepper drive on the ESD bench. Set its six address switches to the pattern on its label. Park the blue shutter and leave the drive with a passing two-pole test. The aluminium housing measures 118 × 76 × 34 mm. Its starting position, angle and address vary. The drive must stay off the floor.

The shutter covers the red switch bank. Its push-to-release catch has a keeper and a spring-loaded follower. It can be left- or right-handed. The two faces feel different at the wrist. The release stroke is hidden. A green lamp at the shutter end shows when the catch clicks. The shutter has a detent that holds it open.

**Handle the guard gently.** While the catch is engaged, pulling the shutter more than **0.95 mm** outward from centre tears the keeper. Until the follower clears, pressing more than **0.30 mm** inward past the click buckles it. The guide can crack on any inward stroke. Its limit varies from **2.7 to 3.2 mm** from centre. At the shutter end, the outer amber lamp warns of catch strain and the inner one of guide strain.

**Set the address with the guard open.** The label shows one square per switch. The long white mark on the bank identifies ON. The six short marks number the switches. Each knob travels 4 mm. The windows are 3.0 by 10.4 mm on 6 mm centres. Knob depth and detent strength vary. One worn pawl can catch on a shelf. Its knob looks nearly seated there, but the electrical contact still holds its old setting. A green lamp by the bank shows when the pawl is free of the shelf. Pushing more than **0.40 mm** forward past the shelf while caught splits the pawl. Its amber lamp warns of strain. All six contacts must match the label together, each knob within **0.8 mm** of the indicated end.

Each knob is rated for **20 N** in any direction. Pushes from the arm and tool on one knob add up, including pushes from both jaws. A wedged tool can keep pressing even when the knob stands still. The amber lamp by the green terminals lights at **11 N** on any knob. It clears when all six fall below that level. The red lamp beside it stays on if a knob breaks. A broken knob rejects the drive even if the electrical test passes.

**Park the guard and test both rows.** The run interlock closes within **0.8 mm** of the shutter's original centre. Each header row has one working plunger and two short leaves. All six caps look alike and give on springs of varying stiffness. Each short leaf meets a concealed shoulder at its own depth. Its resistance then rises sharply with further movement. Another **0.45 to 0.55 mm** past that shoulder, depending on the assembly, permanently bends the leaf. Each working plunger has its own hidden make depth. Its row pilot lights when its contact makes. More than **0.90 mm** beyond that point buckles its spring. Each well has its own strain lamps.

Each amber strain lamp lights at **55%** of its part's travel limit and clears on unloading. A red strain lamp means permanent damage and disables proof. You can try an undamaged part again.

**Damage can happen before a move returns.** Holding a part beyond its load or travel rating can break it. Two brief peaks above that part's rating within **0.1 s** can also be enough. A single move can pass through amber before you see it.

With the guard parked and the address seated, both row pilots must light together for **0.5 s**. The separate green lamp by the label records the pass. Losing the address or moving the guard out of park clears it.

**Leave the drive released and still for the final 1 s.** The pass lamp must stay on, both row pilots off, the guard parked and all six knobs seated. Leave vacuum off, with nothing attached. Keep the arm and tool clear of the whole assembly. A push above **0.5 N** between two bodies counts as a touch, including between the drive and floor. Keep the drive's centre within **10 mm** horizontally of its start and its tilt within **3°** of upright throughout that second. Its speed must stay below **1 cm/s** and its turning speed below **0.1 rad/s**.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis, at most 75°. A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- A guarded move that starts with the tool pressing on the drive can also feel the drive pushing on the bench.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
