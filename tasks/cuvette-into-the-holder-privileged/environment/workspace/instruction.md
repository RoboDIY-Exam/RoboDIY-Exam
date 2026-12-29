# Run a spectrometer measurement

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Exchange the quartz blank for the blue sample, seal the sample and run the method on the red card. Work in the order below. The instrument and rack can move between setups. The sample's starting well and the direction of its clear faces also vary.

Handle both cells gently. Neither may touch the room floor. The downward speed limit is 5 cm/s for the blank anywhere and for the sample once its base enters the holder. This is the speed of the cell. The hand can reach 1.5 times its commanded speed. Keep the sample within 12° of upright throughout the job, including after sealing.

1. **Open the lid.** The lid has a sliding socket and a spring rail. In either direction the same mounted tool must touch both while the rail is depressed at least 2 mm. Both end stops and the point where you can resume a slide have 2 mm of play. If the pawl catches, it can be engaged again. Returning to the shut stop resets a missed engagement. Keep the lid open through filter selection.

2. **Park the blank.** The blank sits below the port face. Lifting releases its retaining spring at a hidden load. The blank rises and wrist load drops when it comes free. A combined push above 20 N from the jaws breaks it, including loads during lifting and sideways contact. Opposing pushes can cancel at the wrist. The measured jaw opening lags the command under load. A yellow bar on the red card lights at 11 N and goes dark when the load eases. Leave the blank free in any originally empty rack well, within 2 mm of centre and 1 mm of its floor, tilted at most 4°.

3. **Seat the sample.** The quartz cell is 12.5 mm square and 45 mm tall. Its walls are 1.25 mm thick and its mouth is 10 mm square. The rack wells are 13.6 mm square and 15 mm deep. The holder is 14 mm square. Its floor depth is hidden. Travel stops and wrist load rises at the floor. Seat the base within 1 mm of the floor and 2 mm of the holder axis, with at most 3° of tilt. The two clear faces are the windows. Their normal must be within 10° of the orange beam arrows, either way round.

4. **Seal the cell.** A fragile glass vent rises from one corner of the rim. The corner varies. It shows in the rim view and touches first. A push above 3 N from any one body chips the vent. The PTFE stopper has a notch in its collar. Align the notch to the vent within 8°. A collar resting high signals a poor fit. The stopper must sit within 1.5 mm of centre and 4° of upright, with the collar within 1 mm of the rim. The seating load is hidden. A click and at least 2 mm of collar travel along the post mark the seal. A transmitted load above 30 N cracks the quartz, even after the click.

5. **Set the filter.** The red card gives the required number. The slot exposes the metal drive rims of the filter cassettes. Inside each rim is a thin glass window. The shroud hides the working height, which varies between pockets and setups. Inside the rim, the glass yields slightly on its spring mount and the wrist feels upward resistance. The metal rim can take the indexing load. More than 3 N combined contact load on any one window chips it permanently. Both jaws count. A yellow strip beside the wheel display warns at 1.65 N and clears on release. Spring resistance varies and eases as each detent catches. Leave the display on the card number, within 3° of its detent.

6. **Latch the lid and start.** At the shut stop the pawl clicks when the rail returns within 1 mm of rest. The three shrouded wells hide two working switches and a calibration leaf. Their locations and the two operating heights vary. The front panel repeats the layout. Each working switch lights its own amber pilot when it closes. With the assembly in place, both must stay closed together for 2 seconds to light green. Losing either contact or the alignment restarts the hold.

   Red warns before damage in each well and clears on unloading. More than 4 N permanently bends the calibration leaf. More than 0.45 mm of travel under load past either switch's amber light creases its diaphragm. A push above 15 N damages any cartridge. Both jaws count together on a cartridge.

Damage is permanent and fails inspection even if green lights. Leave all parts in place with the robot and tool clear of them for the final 1 second. Keep every part still, below 1 cm/s and 0.1 rad/s. Handle the parts through contact under gravity. Only the built-in instrument mechanisms may be used to constrain them. No part accepts a vacuum seal.


Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to the
  tool's force limit; stopped by something while opening, they push outward the same way.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 660 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
