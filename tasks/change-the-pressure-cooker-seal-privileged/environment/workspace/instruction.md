# Pressure cooker lid: sieve cap, blocked vent and sealing ring

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Clear the blocked vent and change the sealing ring on the pressure cooker lid. The pea goes in the drip tray and the worn ring goes in the bin. Return the lid to service with its new ring, clamp plate, nut and sieve cap in place.

The lid sits upside down in a stand. Inside its steel rim, a perforated sieve cap covers the brass vent. A thin red safety valve stands beside a blue clamp plate. The plate overlaps the dark worn ring. Its hex nut stays captive inside a steel collar. The white replacement ring has a notch and can go in either face up. The layout and starting angles vary. The parts cannot hold vacuum.

### What counts as a repair

**Cap and vent.** The clip resists an upward pull. The brass inlet underneath is off-centre. A flap below it opens to one side. Between lids, the inlet position and the opening side of the flap vary independently by quarter turns. The camera shows the exposed inlet. The flap gives under load on its opening side. The pea's depth and wedging force are hidden. When it comes free it falls through the vent. Its centre must lie inside the drip tray below the rim.

**Plate and nut.** The nut has a right-hand thread. How far it must turn to come free and how much torque it takes are hidden. At release the resistance falls and the plate comes free. On refit the stud hole must be within 1 mm of the stud, the plate within 0.5 mm of seated height and its tilt within 1°. After 20° of clockwise travel in this position the thread catches and holds the plate at its current angle. Its final angle must be within 10° of its original yaw. The nut must have come off the thread and finish back on it, within 30° of its seat. The flats show the turn. Wrist torque rises when the nut reaches the spring washer.

**Seal.** The worn ring sticks in its groove. Its centre must end inside the bin, between floor and rim. The new ring belongs within 0.8 mm of the lid axis, with its notch within 3° of the brass pin. To count as laid in, its underside must be no higher than 3 mm above the groove floor. It rests on springs. To snap home, the arm or its tool must touch the upper face in each of six fixed 60° sectors around the lid within 1/30 s, with all six places down at seat height in that interval. At the seat, the underside is within 0.5 mm of the floor all round. This is also the allowance below the floor during placement. An unseated ring springs back. A ring lifted out can be seated again.

**Cap refit.** The cap must have been unclipped. On return it floats on the clip until it clicks down level. A missed engagement can be tried again. The clicked cap must finish within 2 mm of the vent centre and within 0.4 mm of seated height. The clip's holding and click forces, the worn ring's sticking force and the new ring's spring loads vary. Watch for movement or springback and feel the change in wrist load.

### Damage limits

The force limits below apply throughout the episode, including after the ring snaps. Loads are read every 1/30 s. Each force reading uses the net push between a pair of bodies averaged over that time. Pushes from separate bodies and both jaws add. High readings count if they cover most of any 0.1 s, even with a brief dip between them. Both washer angles use the same timing. The wrist feels the combined force and moment. A squeeze can register as a difference between the commanded and measured jaw openings even with little wrist force.

- Sideways force from the arm or tool anywhere on the cap dents the skirt above **14 N**. The same load on the plate collar makes it oval above **17 N**. Sideways is measured in the plane of each part.
- Vertical force from the arm or tool buckles the inlet lip above **12 N** and bends the spindle above **8 N** anywhere on the flap. The lip sinks and the spindle kinks.
- The whole vent tube and boss have a **60 N** limit. The new ring has a **200 N** overall limit. For each, the smaller of the direct arm and tool load and the wrist force counts. Direct arm and tool loads above **45 N** tear the worn ring.
- More than **4 N** sideways bends the red valve. More than **25 N** in any one of the new ring's six equal sectors tears its notch. These sectors start at the notch and turn with the ring. For both limits, count contact from the arm, its tool or any other workpiece, even one resting in place.
- During insertion the new ring can tear immediately if a loaded spot goes more than **1.5 mm** deeper than the opposite spot while that side is still raised. Depth starts at the unloaded springs. The side view shows the two edges against the groove.
- On refit the nut must compress the washer by at least **1°** clockwise past first contact. More than **12°** crushes it permanently. An intact washer springs back when unloaded.

Damage is permanent. A floor strike also fails the repair if any part, including the captive nut, pushes on the floor with more than **0.5 N** over 1/30 s. Keep the parts dynamic under gravity with only their fixture and part joints.

### Finishing and progress

For the last **1 s**, the fitted parts must stay seated and both discarded items must stay in their destinations. The cap, plate and new ring must be still, moving at less than 1 cm/s and turning at less than 0.1 rad/s. Switch vacuum off and leave nothing attached. Keep the arm and tool clear of the cap, flap, plate, nut, both rings and pea. Even a light touch counts.

Progress counts in this order. First the unclipped cap must clear the vent by 25 mm sideways, then the pea must be in the tray. Next the released plate's stud hole must clear the stud by 60 mm sideways. The remaining stages are worn ring in bin, new ring laid in, ring snapped flat, plate and nut refitted, then cap clicked on. The final progress stage requires all eight in order and a successful repair. Service stages still count after damage. Repair success itself depends on the final assembly, disposal, prior cap and nut release, and the safety limits.

### Robot conventions

Positions use metres. Time uses seconds and angles use degrees. World z points up. The robot base is at (0, 0, 0.812). Quaternions use (w, x, y, z).

`move_hand` moves the tool's working point (TCP). For stock fingers this is the midpoint between the pads. A printed design sets it with `tcp_mm`. The tool points down at zero tilt. At zero yaw the jaws close along world y. At yaw ψ a flange tool's x axis points along (cos ψ, sin ψ, 0). The tool turns with the wrist. A yaw move normally takes the shorter arc. At a wrist stop the reply identifies an alternate turn or explains why the hand stayed still.

The hand body is about 200 mm long along the jaw axis and 63 mm wide. Its lower face is 66 mm below the flange. The stock fingers reach 112 mm below the flange and open to 80 mm. Each tip is 18 mm wide and 15 mm thick. Farther up each finger is 21 mm wide and 24 mm thick.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
