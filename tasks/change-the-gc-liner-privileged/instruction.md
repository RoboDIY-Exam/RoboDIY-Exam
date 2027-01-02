# Gas chromatograph inlet: septum, ring nut and glass liner

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the cooled inlet of the gas chromatograph. Replace the grey rubber septum and the brown glass liner.
Leave the inlet closed and holding carrier-gas pressure.

The inlet opens through a well in the steel deck. From the top down you can see a steel hex cap, a septum in
a brass collar, a round brass ring nut with two slots, and the glass in a narrow bore. One slot and the glass
rim have white marks. A gold line on the thread sleeve moves beside a fixed mark. Part positions, starting
angles and the length of glass showing above the bore vary.

The blue replacement liner stands between the red and yellow spares in the white rack. The white replacement
septum is in the blue dish. There is a green mat for the nuts, a yellow waste bin and a glass beaker.

### Read the panel

In the `service_panel` camera, the top scale shows gas pressure. The next scale shows strain in the loaded
rubber, ferrule, thread or rim. Three amber flags below it warn of strain in the old rubber (left), the replacement septum under the cap
(centre) and the bound brown glass (right). They stay lit for two seconds after the load subsides.

The bottom three scales show the loads on either service liner. On the first, amber warns that the jaws
are straining the glass wall. The squeeze that cracks it varies by batch. The scale counts opposing horizontal
pushes from both jaws. The wrist can read very little even when the glass is close to breaking. The last two
scales show sideways and downward loads including friction. Stay within **15 N sideways and 80 N downward**
throughout the job.

On every load and strain scale, white shows the current reading. Blue marks the highest reading during the last
command that advanced time. Amber starts at **55%**. Permanent damage pins the main strain pointer in red.
A shorter white pointer then shows live strain. A grip or turn can carry a part through amber to failure in one
command. A stalled jaw can still exert force.

### Complete these five stages in order

1. **Open the inlet.** Both nuts must be off their threads and clear of the well together. The centre of each
   nut's underside must reach deck level or be at least 40 mm from the well axis. Leave the old septum's centre
   inside the bin, between floor and rim. The collar must be clean.

   Both nuts open counter-clockwise viewed from above. The torque needed to start them varies. The cap holds the
   ring against turning. The nuts stay at seat height until their threads release, at 540° for the cap and between
   540° and 675° for the ring on first removal.

   The old rubber has a bonded crescent and a sticky centre. Its strength and loose edge are hidden. Resistance
   and strain change with direction. The edge yields when it peels. Stretch or upward pull can tear the crescent.
   Closing the jaws can shift and tear the disc even with the wrist still. Sideways motion can tear the centre
   after the edge is free. Either tear leaves permanent residue.

2. **Collect the brown liner.** A baked graphite ferrule holds the glass under a lip with a hidden opening. The
   rim mark shows rotation. Strain rises when the glass winds against a flank or lifts against the lip. Either
   load can crack it. The mark on the sleeve can shift as the ferrule moves.

   Leave the glass intact in the beaker. At final release its lower end must be inside, at most **15 mm** above
   the floor. This is also the maximum free drop into the beaker, including a fall that starts outside. The drop is measured at the lower end, once the centre is over the beaker. Leave
   the middle and the lower end inside the walls, with the middle at or below the rim.

3. **Seat the blue liner.** The bore seal resists sliding. Its grip and the depth of the bottom seat vary.
   Contact with the seat resists further travel. The blue band belongs at the top. Leave the lower end within
   **0.5 mm** of seal height and **0.6 mm** of the bore axis, with at most **1°** of tilt. When the seat supports
   the rim, a push of **8 N sideways or 24 N downward** chips it permanently.

4. **Refit the white septum and both nuts.** The white disc has a dark slit on both faces. Two blue sectors
   on the collar show where the ends of the slit have backing. Their bearing changes as the ring turns.
   Each end must point into a sector (within 12° of its middle). An unsupported lip can split under cap
   compression. The disc can be repositioned while intact. Either face can be uppermost. Its underside must be
   within 0.4 mm of the seat floor, its centre within 2.3 mm of the ring axis and its tilt at most 3°.
   Finish with both nuts on thread within 0.5 mm of seat height and the ring within 20° of its stop.

   The ring's thread start moves with the sleeve. The marked slot must align with the start within **7°**.
   A false start leaves the ring perched high. A small drop marks engagement. **10° of loaded clockwise travel**
   on the wrong crest permanently rolls the brass. An undamaged thread can catch again. The cap catches only
   when the ring is on thread.

   The cap can look seated while the slit in the white rubber still leaks. Too little compression leaves a gap.
   Too much bows the slit open. Resistance rises at take-up. The facing stores twist in either direction and relaxes with time.
   The centre flag and strain scale warn before the facing tears, a lip splits or the rubber cores under compression.
   Take-up and the loads that damage the disc vary. All three failures are permanent.

5. **Leave the inlet holding pressure.** Touching the refitted cap with the ring tight charges the tester.
   It isolates when contact ends. A leaking inlet can read full during charging. Finish in the hidden compression
   range that seals the slit. Isolated pressure must stay at or above **95% for at least 6 s** through the end.

### Handling and finish

Force limits apply over 0.1 s. Two high readings within that time are enough. Keep the blue liner's free speed at or below 0.4 m/s. Keep each spare within
2 mm of its starting position. Limit combined arm and tool push on each spare, and the laboratory floor's push on any
workpiece, to 0.5 N.

Keep the final placements for the last **1 s**. The installed parts must move no faster than 0.01 m/s and
0.1 rad/s. Keep the arm and tool clear of all eight parts, with vacuum off and nothing attached. All parts
must remain free to move under gravity except for their fixture joints.

The tool station is the black box on the white cabinet. Its opening is 250 × 150 mm. The arm starts with stock
fingers (T00).

### Robot conventions

Use metres, seconds and degrees. World z points up. The bench top is at z = 0.80 and the robot base at (0, 0, 0.812).
Quaternion order is (w, x, y, z).

`move_hand` moves the tool centre point (TCP). For stock fingers this is midway between the pads. A printed tool uses
its `tcp_mm`. For a finger pair the point lies on the hand axis at that height. The tool points down unless tilted.
At zero yaw the jaws close along world y. At 90° they close along world x. A flange tool turns with the wrist.
At yaw ψ its x axis points along (cos ψ, sin ψ, 0).

The hand normally takes the shorter turn to `yaw_deg`. A large rotation takes several requests. At a wrist stop
the hand may turn the other way and report a `note`, or stay put and give a `reason`.

The hand body is about 200 mm along the jaw axis and 63 mm wide. Its underside is 66 mm below the wrist flange.
The stock fingers reach 112 mm below the flange and open to 80 mm. They are 18 mm wide and 15 mm thick at the tips,
21 mm wide and 24 mm thick farther up. Each finger has its own drive. If blocked while closing or opening with
`set_jaws`, each finger pushes about 6 N per millimetre short of its target, up to the tool's force limit.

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
