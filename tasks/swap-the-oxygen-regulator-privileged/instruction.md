# Oxygen cylinder: regulator, seal and index pins

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Exchange the faulty regulator and outlet seal on the isolated green cylinder. Leave the matching replacement secured by the yoke. Progress counts in the order below.

**Open the yoke.** The bar over the old regulator pivots on a captive bolt. Its hex head sits in a narrow guard. The thread hand, friction and starting angle are hidden. Marks in the window show head motion. The wrist feels resistance. Back the bolt out at least 720° and swing the bar at least 65° clear.

Throughout the job, keep guard load at or below 150 N. This covers the rim, walls, floor and guard washer. Count the pushes from both jaws and the arm together, up to the net force felt at the wrist. A blue-green mark on the rim stays visible once the load reaches 55% of the limit. Load and handling limits apply over 0.1 s.

**Retire the old regulator.** Its foot sits on two index pins. Keep the foot within 4° of upright until it rises 16 mm. Leave the regulator upright in the red tray. The shoulder footprint belongs inside all four walls, with the foot within 12 mm of the tray floor.

**Exchange the seal.** Leave the old ring in the dark scrap bin, with its centre inside the walls. It may lean against a wall with its centre up to 1 mm above the rim. The clean green ring starts in the blue-rimmed parts tray. Seat it in the outlet groove, either face up. Centre it within 0.5 mm, with its bottom within 0.4 mm of the groove floor and its tilt within 2°. Limit axial load from the arm, tool or regulator on its upper face to 24 N throughout.

**Remove the matching spare’s shoe.** The rack has an inspection opening beneath each foot. Hole patterns differ. Each orange shoe has a recessed stud and two catches. The first catch clicks at a hidden load. The shoe jumps but the keeper may still hold it. Its exit side and position are hidden. The rack view shows the stud’s sideways travel and the wrist feels resistance at a slot end.

Keep both protectors intact. More than 4 mm of stretch against the keeper tears it. More than 1.2 mm of bending against a slot end cracks the stud root. A white band on the shoe warns of stretch and a pale stripe on the stud warns of bending. They appear at 55% of their respective limits and fade on unloading while intact. A missed release can be tried again. Lay the free shoe flat in the blue waste bin. Judge the heel and stud rim in the plane where the shoe met the foot. The outline may overhang a wall by up to 1 mm or sit up to 6 mm above the bin rim.

Keep both catches on the unused spare engaged throughout. Its foot must stay within 3 mm of its starting position and within 3° of upright. A blue-green flag on either stand shows when its capped foot reaches 55% of either limit. A light brush against a shoe can rock the regulator.

**Fit the replacement.** Seat the matching foot on both pins. Each hole entrance must be within 0.8 mm of its pin. The foot must bear on and cover the new seal. Keep its centre within 4 mm of the outlet centre, its height within 0.5 mm of the seat and its tilt within 1.5°.

**Secure the yoke.** With the foot fitted and the bolt still at least 360° open, return the bar to within 10° of its original position. The brass thread can catch in the opening direction under light axial pressure, from 0.1 to 30 N. The head drops at the start and the wrist load eases. A missed start comes round again. More than 60° of tightening from the furthest open position without a start, or more than 2.5° of tilt while catching, crosses the thread.

A crossed thread stalls the head. The wrist feels the reaction. An amber mark on the guard shows 55% of the strip limit. More than 2.0 N·m of tightening against the jam strips the thread permanently. Backing off 12° frees an unforced jam. From the first fit of the replacement, keep bolt torque at or below 5 N·m.

The clamp needs the bar within 2° of its original position and the bolt within 15° of its seat. The head marks show elastic twist as the washer takes load. With the foot seated, hold 1.9–3.3 N·m on the washer for at least 0.30 s. Exceeding the upper limit crushes it permanently. Reopening the clamp beyond its seating limits releases the preload.

**Leave the station clear.** Release everything, switch off vacuum and withdraw. For the final second, keep all parts in their required positions, clear of arm and tool. Settled parts move at most 10 mm/s and turn at most 0.10 rad/s, including the captive bolt. Keep all workpieces off the floor throughout. A sustained floor load above 0.5 N counts as a drop. Earlier handling violations and permanent damage still fail the job.

Fixture positions, pin pattern, spare assignment, guard depth and head orientation vary. World Z is up. Lengths are in metres unless marked. Positive angles run counter-clockwise viewed from above.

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
