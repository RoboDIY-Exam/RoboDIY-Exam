# Muffin tray from the oven

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Park the spring keeper and draw the hot pan onto the open oven door. The pan must rest on the door by the time the first muffin base peels. Leave it there with all six muffins out of their wells and standing upright on the wire cooling rack.

The oven opens towards the robot (−x). Its position and the starting depth of the pan vary. The oven is 340 mm deep, 460 mm wide and 250 mm tall on 15 mm feet. The cavity is 380 mm wide and 180 mm tall. The oven rack is 85 mm above the counter. The door extends 250 mm and sits 2 mm below the rack. The loaded pan weighs 1.4 kg. It measures 200 × 280 mm, with the sheet 32 mm above its underside and an 18 × 30 mm handle slot.

### Loads and warnings

Direct load is the sum of the net pushes from the arm and tool on a part. Both jaws count even when their forces cancel at the wrist.

**A force guard cannot cap the load.** It reacts after contact. Against a stiff part the force can rise far above the setting before the arm stops. The guard can also pick up forces between a held part and its support.

Strain marks glow amber at **55%** of their limits. They stay amber for **2 s** after the strain eases. Amber alone does no harm. One move can take a mark through amber to red. Red means permanent damage and fails the job.

Loads, twist and slip are read 30 times a second, and a single high reading does not count. Every limit and every position on this page is checked with a small tolerance in your favour.

### Keeper and pan

The silver keeper slides against a spring. It yields one way and binds the other. The direction and travel limits are hidden. You can see the slide move and feel its resistance at the wrist. From centre it parks after **12–18 mm** on the yielding side. On the binding side it bends past its limit of **8–11 mm**. Until it parks, an intact slide springs back when unloaded. Its mark sits between the two ears.

Baked-on grease adds a hidden drag that you can feel at the wrist. The wide strip on the rim shows direct load on the pan. Above **25 N** the rim bends.

Either end of the front lip of the handle slot may be reinforced. One eye has a raised rivet and the other is empty. The small mark beside the slot shows bending strain. The lip creases above **0.120 N·m**. The bending moment is the outward force on the inner lip times the distance along the lip to the reinforced end of the opening.

### Muffins and liners

Each paper liner has its own hidden play, peel direction, peel angle and tear limit. The crown score turns with the muffin. The ochre hem can rise even while the base sticks. Its freedom to rise changes as the paper tightens.

Once the pan clears the oven, each muffin has **2–15°** of free turn either way from its starting angle relative to the pan. Beyond that play, a fold tightens. On one side the fold binds and tears the crust past its limit of **4.5–7°**. On the other side the base peels after **7–21°**. Both angles start where the play ends.

**A peeled base can still be caught.** The wet overlap at the foot rides in a flute. It can run either way, independently of the peel direction. One way lets the hem rise farther. The other draws it down and winds the paper tight. You can see the change in height against the pan in the `liner_close` camera. Check that the foot has come free.

The foot clears when the overlap allows **8 mm** of rise and the foot lifts that far from its seat. Until then, turning too far from the peel angle in the binding direction splits the foot. Its strength is hidden and varies between liners. The stripe across the crown turns amber before either the fold tears or the foot splits. Twist damages the paper only under direct pressure from the arm or tool, however light.

Each crown has its own width and hidden dent load. A hard squeeze leaves a permanent dent. In the camera, a broad patch beside the score turns amber well before the crust gives. Jaw travel falls short of the command as pressure builds.

The narrow streak shows upward slip of a pad against the skin. More than **8 mm** strips the skin. Slip counts while the muffin is still in its well under at least **4 N** of direct load. A pause preserves slip. Sliding back cancels only the distance retraced. Losing pad contact or falling below that load clears the rest.

### Safety and inspection

A touch counts from **0.5 N** for burns, drops and final clearance. A bare arm or stock finger touching the hot pan causes a burn. A pan or muffin touching the counter or floor counts as a drop. Either fails the job even after recovery.

- On the door, the pan’s back edge must clear the oven front by at least **5 mm**. Its front edge must not overhang the door.
- On the wires, each muffin’s foot centre must be at least **32 mm** inside every rack edge.
- In both placements, the underside must be within **3 mm** of its support and tilt less than **5°**.

For the final **1 s**, all seven pieces must rest on their supports in those positions. Each must move below **1 cm/s** and turn below **0.1 rad/s**. Leave them released with the arm and tool clear and vacuum off. Nothing here holds suction.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the
  bench top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with `yaw_deg =
  90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's width),
  point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is fixed to
  the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit; stopped by something while opening, they push outward the same way.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
