# Fit the cylinder barrel

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Refit the cylinder barrel over the ringed piston and prove a full return stroke.

Two split rings sit between the guide studs. The finned barrel rests skirt down on the blue
cradle. Each flange hole fits a stud. Stand and cradle positions and starting gap angles vary.

Each ring has three sprung arcs. They turn together but move in and out independently. Orange
marks show how far they project beyond the piston. Each groove hides a locating pin. You feel
its unknown spring load as resistance. A covered pin gives a sharp stop. A registered gap
lets the ring close further. It can turn as pressure changes.

The lever moves the piston. The lower stripe marks rest. The upper stripe marks first contact
with the spring button. Its hidden setting varies. Resistance rises at contact. The travel stop
is beyond the safe range.

**Allow clearance for both arms and their tools.** A wrist limit can send the hand the long way
round. The reply comes after the turn. Small aim corrections against stiff parts can build force.

The force guard watches the active arm. It cannot measure individual fin or pin loads. The other
arm can shift under load. A push can exceed the setting before the arm stops. A tracking-lag
stop means the hand fell behind its target. Even a zero reading then can follow damaging contact.

### Permanent damage

Damage can be invisible and counts even during tool changes and release. Judge damage
and proof by normal contact loads over **0.1 s**. Two brief peaks within that time can be enough.
Other contacts on the piston can count as pin load too. The wrist can miss opposing jaw
forces or a push between parts. Jaws that stay wider than commanded warn of a squeeze.

- Above **15 N** of radial load against either pin, its ring cracks.
- Above **18 N** down from the skirt on either ring, the groove lip burrs. Uneven entry warns of a snag.
- Above **7 N** along the barrel axis on the thin top fin and upper rim combined, the fin bends.
  Add pushes from either face, from both arms and their tools. Direct pressure shows at the wrist.
- Above **18 N** sideways on the hollow orange grip, its walls buckle. Count both horizontal axes
  and both jaws.
- Above **6 N** total on the button, its spring takes a permanent set.

### Work order

1. **Register both gaps.** Check each exposed ring separately. Its gap must be within **4°** of its
   pin and its split arc at most **0.75 mm** out. The other split arc must be beyond the compression
   limit of **0.9 mm**. Both gaps must then line up together.
2. **Compress both exposed rings.** Bring all six arcs within the compression limit together. Start entry
   with both rings still compressed, both holes over the studs and the skirt mouth above the upper
   ring. Keep each ring compressed until the mouth reaches its top edge. From then on allow at
   most **1.5 mm** extension on that ring.
3. **Transfer and seat.** Keep both gaps aligned and the barrel within **8°** of upright. Keep the
   skirt centre within **1.5 mm** of the piston axis and each hole centre within **2.9 mm** of its stud.
   The upper ring must clear the taper before the mouth passes the lower ring's centre. Both must
   enter fully. Loss of alignment or compression means restarting entry. Seat all four flange
   corners within **0.5 mm** of the base.
4. **Prove the stroke.** Keep the assembly aligned and seated under at least **0.25 N** downward
   pressure on the barrel. Use a hand or tool to lift the lever from rest until both rings clear
   the ports and the lever presses the button with at least **1.2 N**. Return below the ports to
   rest. Travel at least **10 mm** each way. Loss of the seat cancels proof. If the hold slips
   during the stroke, repeat it from rest.

Rest means within **0.5 mm** of the lower mark. For the last full second keep the piston at rest,
both rings captured and aligned, and the flange seated. Leave every moving part still and
clear of both arms and tools. Residual contact up to **0.005 N** per pair counts as clear.
Settling motion up to **0.01 m/s** and **0.1 rad/s** per part counts as still.

Floor contact or a skirt centre more than **2 mm** below the bench top scraps the barrel.
Use only physical contact. No suction, direct placement, extra joints or changes to gravity or dynamics.

Select `use_arm left` or `use_arm right`. The right starts active. The other holds its setting.
One design on both arms costs two prints. Positions use metres, z up. Viewed from above,
angles run counterclockwise from +x. The left arm is on +y.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1080 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
