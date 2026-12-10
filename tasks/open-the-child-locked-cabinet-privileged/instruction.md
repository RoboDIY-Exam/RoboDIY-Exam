# Open the child-locked cabinet

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the cabinet door past its child-safety latch, at least 60 degrees.

The robot stands on a wooden desk in a home office (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A white cabinet (300 mm deep, 340 mm wide, 300 mm tall; panels 16 mm thick) is fixed on the desk, its front toward
  the robot. Its door (336 × 296 × 18 mm) covers the front; it is hinged on the robot's left and has a round knob
  (30 mm across, 48 mm out from the door) 40 mm from its free edge and 70 mm below its top. It turns stiffly on its
  hinge and stays where it is left.
- The door stands open a crack: it stopped at the cabinet's child-safety latch, 1.2° open (7.5 mm at its free edge).
  The latch's release tab (20 mm along the door, 8 mm deep, orange) is on the door's inside, 22 mm from its free edge,
  its top 26 mm below the cabinet's top: it can only be reached from above, down the crack between the door and the
  front edge of the cabinet's top panel (about 7 mm wide there). The tab goes down against a spring (2 N at the start,
  stiffer the further it goes; it stops 8 mm down). Pressed far enough, it lets the latch's hook go; how far is not
  reported. If the tab comes back up while the door is still within 0.3° of the crack (1.5° open or less), the hook
  catches the door again; further open, the hook is past the strike and the door swings free.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the desk. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Past the latch:** at some time the door has been 2.2° open (1° past the crack) with the latch let go.
- **Door open:** at the end the door stands at least 60° open.
- **Tab not forced:** the force of the robot and its tool on the latch tab, as a median over any 0.1 s, never exceeds
  15 N.
- **Released and still:** for at least the last 1 s of the episode the door stands at least 60° open and still
  (angular speed below 0.1 rad/s), and nothing of the robot or its tool touches the door or the tab.

None of these conditions holds at the start.

What differs from scene to scene: where the cabinet stands and how it is turned (a few degrees), how far the tab must
be pressed (3 to 6 mm) and how stiff its spring is (1.0 to 1.5 N per mm). The last two are hidden: they are not
reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the desk
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  narrower than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit.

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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up. The robot then holds
  still for 2 s, and the state it ends in is judged.

## Rules

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
