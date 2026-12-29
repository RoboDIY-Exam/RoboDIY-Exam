# Infusion set-up: bottle cap, spike, vent and clamp

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Prepare the infusion on the ward trolley. The green-banded bottle needs the drip set locked into its marked port, the air vent open and the roller clamp closed. Put the removed bottle cap and spike sleeve in the yellow waste bin. Leave the other two bottles closed.

### The parts and their limits

A force limit is exceeded if the load is above it for most of any **0.1 s**. An isolated spike can pass. Use the net push between touching parts. For a squeeze, add the loads from both jaws.

**Bottles.** Each glass neck has a smooth blue cap disc that sits flush on a metal crimp. The seal takes load at the rim. The disc can bind against the crimp. Seal strength varies. A free disc moves independently of the neck. Keep the load on the marked bottle at or below **150 N**. This includes contact from the set, robot and tool, plus rubber drag while the tool loads the spike vertically. Keep each robot or tool contact on a neighbouring bottle or disc at or below **1 N**. For both bottle limits, the counted load is capped at the net force felt at the wrist.

**Drip set.** Two wet, slippery wings rest on a plate between the white walls of the stand. A blue sleeve hangs below the plate and hides the length of the sterile spike. While the stand supports the set, the sleeve resists a pull along the spike until its fit releases. The resistance varies. A pale band appears on the thin sleeve at **12 N** of transverse squeeze. It clears when the load eases. Above **20 N** the wall splits permanently, even after removal. Opposed jaw loads can cancel at the wrist. The measured jaw opening and the band show when the wall is taking load. The clear chamber and its head can withstand **6 N** of combined robot and tool contact. The vent lever carries its own load. Only side pressure on the recess walls in excess of the downward pressure on the lever counts against the chamber.

**Locking port.** A ring on the rubber stopper marks the port. The spike ends in a flat blade. Two lips under the opaque face form a slit whose direction is hidden and varies independently of the flange below. Across the slit, the blade stops high and load rises at the wrist. Along it, a light touch goes deeper. Compare the travel at different angles with the blade lifted clear between touches. Both corners must pass **1.6 mm below the lip face** for the lips to spread. Commit to insertion at that angle. The rubber grips the barrel once the tip is **5 mm below the stopper top**. The lips close again if the tip clears the stopper by more than **0.5 mm**. The port rim pales at **10 N** of downward blade load on the lips. Above **22 N** the blade tears the septum. The rim turns brown and the seal is permanently lost.

Under the rubber, two opposed slots in a retaining flange admit the spike lugs. The slot angle is hidden and varies between bottles. The rubber grips the spike more lightly as the narrower shank enters. Collar travel and resistance at the wrist are the signs of what is happening below the surface.

The collar's stress band shows the vertical load at the flange. The wrist feels the load on the whole hand. The band pales at **16.5 N down** or **9.9 N up** and clears when the load eases. A turn can load the flange even at a fixed hand height. Above **30 N** in compression the lug faces fold. Above **18 N** in tension their roots tear. A brown band marks permanent damage.

**Vent and clamp.** A red lever sits in a recess on top of the chamber. Its latch resistance varies. The stop is at **30°**. Whenever the lever is **28° open or farther**, a downward load above **20 N** cracks the hinge. The white roller in the blue clamp slides toward the red mark with varying resistance. The tube pinches shut at a hidden point before the mark. There the roller stops and the wrist load rises. Starting **0.25 mm before the pinch point**, a forward push above **42 N** shears the axle. A split sleeve, cracked hinge or sheared axle stays broken and shows a dark fracture.

**Sterility and drops.** Only the marked bottle and the protective sleeve may touch the spike. Keep all three discs, the sleeve, the set and its vent lever off the trolley and floor. For both rules, a touch counts above **0.05 N**. The trolley directly under the bin floor is allowed to support the discarded disc and sleeve inside the bin.

### How to leave the trolley

- Seat the spike in the marked port. Leave the underside of the collar within **1.5 mm** of the top of the crimp and the set within **3°** of upright. Both lug tips must be fully under the flange. The flange must have carried a light, sustained upward load while the set was held. If either tip loses cover, the lock must bear that load again.
- Leave the vent lever open by at least **25°** and the roller within **1.5 mm** of the tube's pinch point.
- The marked disc must be free and the sleeve clear of the spike. Leave the centre of each within **45 mm** of the bin centre in each horizontal direction and between **2 mm below** and **60 mm above** its floor. Keep the two neighbouring discs within **1 mm** of their starting positions.
- For the final **1 s**, keep all these conditions true. The robot and tool must be clear of every movable part, with any suction hold released. Each part must stay within **2 mm** of where it started that second. All seven moving parts must remain subject to gravity with only their built-in fittings.

You may do the jobs in any order the parts allow. Partial progress follows the disc, sleeve, spike, vent and clamp, in that order. Work done earlier counts when its turn comes.

The bottle holder, stand, clamp and bin change position between scenes. The marked bottle, its height, the location of the port and the roller's starting position also vary. The tool station is fixed.

Positions use metres, angles use degrees and world z points up. Quaternions are ordered w, x, y, z. A hand move places the mounted tool's working point. With zero yaw the jaws close along world y. Tilt is about the jaw axis.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
