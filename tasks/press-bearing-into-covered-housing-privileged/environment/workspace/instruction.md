# Bearing housing service: cover off, bearing in, cover on

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the grey bearing housing, press the new 6204 bearing into its bore and refit the steel cover. The housing is bolted to the bench. The cover sits almost flush with the rim. An uneven gap shows where its lip may catch. The paper label on the cover can interrupt a vacuum seal.

Two captive slotted screws hold the cover. Both start at their seats. A thin stamped cap surrounds each slot mouth. Below it, narrower steel flanks transmit torque. A thin closure seals the bottom of the hollow screw. The working depth varies independently on the two heads. Depth images show the step into the drive, and a light axial touch locates its floor. Each thread has a hidden hand and running torque. The camera shows whether the head turns. There is play in the slot and a little movement even at the seat. The wrist can read almost zero before a turn that strips the insert. Wrist torque is available between moves. The contact guard responds to force.

The bearing lies just below the rim of the blue tray. Its shields and open bore prevent a vacuum seal. Either face can lead into the housing. Two pairs of scallops on the outer ring look alike from above but have different depths. The brass oil tube stands above the shoulder and can catch the ring where a scallop is too shallow. A thin sleeve lines the bearing bore. Recessed bronze lands mark its backed spans. The tube, the deep scallops and the backing each have their own hidden direction. Colour, depth and steps felt at contact distinguish them.

Spring shoes press against the outer ring as the bearing enters the housing. The press resistance and shoulder depth vary. The wrist feels the change in load as the lower face reaches the washer on the shoulder. The housing, tray, slots and paper label can also be in different positions.

### Service limits

Damage is permanent. A missed engagement or a caught edge can be retried while the parts are intact. Loads and angles for damage and floor contact are measured at 30 Hz. A limit counts if most readings in any 0.1 s are above it, even with a dip in between. Contact loads are net pushes. Loads from both jaws add, even when the jaws have stopped moving.

- The **seal carrier** buckles if one screw leads the other by more than 360° during removal or refitting. Only travel between the seat and the release point counts.
- A **brass insert** strips above 2.4 N·m of turning torque from the robot about that screw's axis, in either direction.
- On either screw, the **stamped cap** rolls over above 0.30 N·m of torque applied to the cap about the screw axis. The **slot floor** dishes above 22 N of downward push from the robot on that closure.
- The **cover lip** cuts if the free cover tilts past 3° while the housing pushes up on it with more than 12 N and the robot holds it by vacuum or pushes down on it with more than 0.5 N.
- The **oil tube** crushes above 30 N of downward load, including load through the bearing.
- The **bore sleeve** creases above 6 N of combined radial load on the unsupported spans of its straight wall.
- The **bearing races** dent above 40 N along the bearing axis at radii under 16 mm. This includes friction in the bore and load through a cover held by vacuum or touched by the robot at 0.5 N or more.
- The **wave washer** flattens above 75 N of downward load on the washer itself.

A floor load above 0.5 N on either part counts as a drop. At all times keep the bearing centre strictly above the level 20 mm below the bench top.

### Assembly and finish

The following stages must occur in order.

1. Free the cover. Both screws must be at least 720° out from their seats at the same time, each in its own loosening direction.
2. Remove the cover and bring the bearing into the bore. The centre of its lower face must pass below the mouth with the bearing centre within 1 mm of the bore axis.
3. Seat the bearing with its lower face centre within 0.3 mm of the shoulder, its centre within 0.5 mm of the bore axis and its tilt within 0.5°.
4. Refit the cover with its underside within 0.4 mm of its seat and its centre within 1 mm of the housing axis. Keep its tilt within 1° and its slots within 5.5° of the screws. Either half-turn alignment fits.
5. Return both screws to within 30° of their seats so the clamp holds again.

Assembly distances and angles are judged to the nearest 0.1 mm or 0.1°. Leave both parts assembled for the final 1 s, moving below 0.01 m/s and rotating below 0.10 rad/s. Release suction and keep each hand or tool contact on either part below 0.5 N throughout that second. Both parts must stay free to move under gravity, subject only to the assembly joints and the robot's vacuum attachment.

### Robot and frames

Lengths are in metres, time in seconds and angles in degrees unless marked otherwise. World z points up. The bench top is at z = 0.860 m. The base sits on a riser at (0, 0, 0.872) m. Quaternions use (w, x, y, z).

`move_hand` moves the tool centre point (TCP). This is the centre between the stock pads or the `tcp_mm` of a printed design. The tool points down unless tilted. At zero yaw the jaws close along world y. At yaw ψ a flange tool's x axis points along (cos ψ, sin ψ, 0). Moves take the shorter turn to the requested yaw. The reply reports when a wrist stop requires a different path or prevents a move.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
