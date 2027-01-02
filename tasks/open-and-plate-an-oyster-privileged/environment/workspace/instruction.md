# Open and plate an oyster

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Serve the oyster loose and intact in its cupped lower shell, with the lid in the shell bin.

The dry oyster rests in a wooden block beside a dark bin. The serving plate has a blue-edged nest.
The block and plate positions vary. Initially +x runs from bill to hinge, +y points toward the left
arm and +z points up. The right arm starts active. Select either arm with `use_arm`. The other holds.

The muscle attaches to both shells. Each scar has its own hidden location and resistance. The pale
band and white edges become visible through the open shell. A cut runs toward the hinge within
1 mm of the lining. You can feel the resistance sideways at the wrist. A partly cut edge springs
back, but the cut can resume. The lower scar has a hidden end. When its last fibres part, the
edge jumps forward and the resistance drops.

**Work in order.** A seated cup rests on its support with less than 10° of tilt. Measure from the
centre of its base to the centre of the seat, including height. Allow 3 mm on the block and 6 mm in the nest.

1. Open a gap of at least 5 mm at the bill tip with the cup seated on the block.
2. Cut the full 5 mm upper scar. As the cut advances, keep the cup seated on the block and a hand or tool
   touching the lid itself. Loss of either support spoils the oyster. Before the hinge releases, the bill
   must open at least 1 mm farther than when the cut finished. On this lift the meat may rise at most
   0.5 mm above its resting height. The hinge peels past 100°. Leave the lid resting against the bin with
   the centre of its inner face inside.
3. Cut the full lower scar. With the cup seated on the block, slide the meat at least 3 mm from its
   starting point along the cup floor in one continuous push. Contact on one face must span at least 3 mm.
4. Seat the cup in the nest. For the last 1 s, leave the meat resting in the cup and the lid in the bin.
   Both shells, both white edges and the meat must be still and clear of both arms and tools.

**Damage is permanent.** These limits apply throughout, including peeling and transport. A load
sustained for 0.1 s can cause damage. Two brief peaks within that time can be enough. A break may leave no visible mark.

- Either thin bill lip chips above 2 N of spreading force. The wrist feels a growing reaction as the lip takes the load.
- Above 8 N of opening tension while upper fibres remain, the meat tears. It rises as the pull grows.
- Either amber flake chips above 1.8 N of tool load. It resists without sliding.
- Beyond the lower cut, a further push toward the hinge loads the thin pocket. Resistance builds again.
  The pocket chips above 1.8 N.
- The long walls split above 12 N of squeeze across the cup, both sides added together. A sideways push on one wall counts
  too, and so does lifting a cup that is still caught. The jaws stop
  closing even when the forces balance at the wrist.
- An inward tool load above 7 N bruises the meat. Opposing jaw loads add.
- Keep the centre of the meat’s underside inside the bowl and below the rim. More than 7 mm from the cup
  centre toward either end tears the dark fringe. The gap at that end narrows.

Keep all parts free to move under gravity. Use only the built-in joints. Suction attachments are forbidden.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 840 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
