# Breakfast tray: toast, tea, egg and juice

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Serve breakfast. Put the infuser in the blue drip bowl and secure the lid on the teapot. Put the toast on the plate, the brown egg in the egg cup and the teaspoon on the tray. Open the juice bottle and leave its cap in the grey bin. You may work in any order the parts allow.

**Teapot.** Steam holds the lid down. Its fluted bridge sits inside a raised guard. Three feet under the lid fit through gaps in a spring-steel band. The gaps are hidden and their positions vary. A level lid can sit on top of a ledge. Even a flush lid can be loose. A cork lid rest stands beside the pot.

The wrist feels the feet load the band. In the `rim_detail` camera, a blue pointer shows the height and twist of the whole band. Amber marks warn at 55% of each limit. The band bends permanently above 18 N upward or 15 N downward. Its spring kinks if the band twists more than 5° either way from neutral. An intact lid fitting can be tried again.

**Infuser.** Wet leaves hold the mesh basket. A folded metal shoe underneath also catches on a stud. Its release direction and travel are hidden and vary between pots. The leaves can let go in any direction. The basket may still catch even when it rises a little. Gold marks on its rim show movement in the `basket_detail` camera. A strain indicator around the pot shoulder lights amber at 5 N of bearing load and stays lit briefly after unloading. The wrist may feel less. A guarded move with the basket held also senses contact at the stud. A push above 9 N between the stud and basket in any direction tears the shoe permanently.

**Toast and egg.** Wires hold the toast in its slot. Its bowed faces hide the width below the crust. A squeeze above 14 N splits it permanently. The brown egg has a wet shell. It cracks permanently above its own hidden strength. The jaw opening shows when either food bears a squeeze that the wrist can miss. Count the pushes from the robot and tool together, including both jaws. The food, shoe and band limits use the sustained load or twist over 0.1 s.

**Bottle and carafe.** A crimp holds the red crown cap on the juice bottle. The steam, leaves, wires and crimp have unknown holding forces. Resistance changes and the parts move when these holds give way. The teaspoon is inside a full glass carafe. Tilting the carafe more than 10° spills the water permanently. Leave it within 30 mm of its starting point across the counter.

The kitchen layout and the starting positions of the loose items vary. The printer stays fixed. Use the cameras, wrist and jaw readings to see how the parts sit and when they take load.

**Where to leave everything**

- Stand the intact basket outside the pot, within 35 mm of the bowl centre. Its bottom may be at most 5 mm above the bowl floor and its tilt at most 15°.
- After the lid has been off, all three feet must be fully under the ledges. With the feet in place, the lid must carry the band at least 0.5 mm upward from the pointer’s white line. If a foot slips out, the seating needs checking again. Leave the lid centred within 4 mm of the pot axis, its underside within 1 mm of rim height and its tilt at most 1.5°.
- Rest the intact slice outside the toaster, touching the plate. Its centre must be within 50 mm of the plate centre and its lowest point at most 3 mm above the plate floor.
- Stand the brown egg within 10 mm of the cup axis. Its underside must be within 6 mm of seat height and its tilt at most 30°.
- Leave the loose cap within 50 mm of the bin centre along each horizontal axis. Its centre may sit from 2 mm below the bin floor to 45 mm above it.
- Leave the spoon outside the carafe. Its centre of mass must be within 140 mm of the tray centre along x and 210 mm along y, at most 25 mm above the tray floor.

**Drops and release.** Keep all six loose items off the counter and floor throughout. For drops and release, a touch counts from 0.1 N between a pair of bodies. Robot and tool contacts with the egg also count together. Picking up a dropped item cannot undo the drop.

For the last 1 s, leave everything in place. Release all attachments and keep the robot and tool clear of the six items, the band and the carafe. Each must stay within 2 mm of where it began that second. Leave these parts free under gravity. Only the built-in holds and band spring may join them to the scene.

**Robot frame.** Positions are in metres, time in seconds and angles in degrees. World z points up. The robot base is at (0, 0, 0.812). Quaternions use (w, x, y, z). `move_hand` moves the mounted tool's working point. The tool points down at zero tilt. At zero yaw, the jaws close along world y. Tilt is about the jaw axis. A turn follows the shorter path unless it reaches a wrist stop. The reply reports a changed path or a refused move.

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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
