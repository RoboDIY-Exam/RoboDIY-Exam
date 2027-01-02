# Clear a jammed ice dispenser

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Free the trapped crescent into the waste dish, then dispense the reserve piece into the cup and reset the bin.

The frosted crescent is trapped between the dark paddle and the orange spring-loaded stripper. Its hidden tail can catch on either side of the lip. Side windows show its ends. The two sides of its waist have thawed unevenly. The reserve waits in the clear hopper on the green slide. Neither piece holds vacuum.

Forward on the orange manual drive is counterclockwise from above. Drive play varies. The white pointer shows the paddle angle. The red needle shows the stripper load, which differs from bin to bin. The slide has a spring catch of unknown strength and a staggered fork around the pointer tooth. The fork gaps vary. Their edges show in the key camera. A blocked tooth resists motion and the slide can spring back.

**Work order**

1. Unload the stripper with the crescent still down in the well. Unloaded means the needle is within 0.5 mm of the white stripe. Lift the whole crescent past the lip through the open well with the stripper unloaded. Let it settle in the red dish.
2. Turn the empty paddle forward to blue. Opening the slide or taking the reserve out of its hopper before this first index spoils the run. Blue means within 4° of the mark. At either end the slide must be within 1 mm of its stop.
3. Open fully at blue. The whole reserve must sit in the pocket below the blade with the slide open. Close at blue with the ice still seated. If the slide reopens before the drop, the ice must be seated and the slide closed at blue again.
4. With the slide shut, turn forward so the paddle sweeps the ice down the chute into the blue cup. The insert varies. The fall shows in the outlet camera. The yellow drive tab has a fixed red stop.

**Permanent damage**

The crescent and the handle have hidden strengths. Hand or tool pressure anywhere on the crescent can crack the waist. Both jaws count even when the wrist reads zero. An off-centre push twists the web under the green handle. Either side can split. The web's position varies. The ivory rib follows it.

At 55% of the breaking load the blue ice tips turn milky or the dark handle caps turn white. The waist and handle cameras show the marks. They linger for 2 s after the load eases. A single move can break either part before the next look, even with a wrist guard. Damage lasts after the colour fades.

A part can break in less than 0.1 s. One short push can keep the load above its limit long enough. Two brief overloads close together can also do it. A centred push can split the handle too. A stationary hand can still press hard enough to break a part.

- Ice pushing the stripper outward above 16 N splits its root. Yellow shows halfway through its safe travel.
- The trapped tail breaks if the crescent pushes upward with more than 9 N anywhere on the lip.
- Ice pushing the slide toward open above 12 N chips its closing edge.
- Paddle pressure against the slide above 1 N breaks the fork, even sideways.
- Hub pressure against the red stop above 6 N shears the tab.

A hit above 0.5 N on the room floor counts as a drop, even if the ice bounces or is picked up. The dish and cup bottoms are safe.

**Leave the bin ready.** For the last 1 s, keep the paddle at blue, the slide shut and the stripper unloaded. Each piece must rest against its own container with its centre inside the walls, at or above the bottom and below the rim. Leave all parts still, the hand and tool clear, nothing attached and vacuum off. Move both pieces, the paddle, hub, slide and stripper through physical contact. Keep gravity and the bin's built-in joints. Do not add joints or set part poses directly.

Positions are in metres, time in seconds and angles in degrees. World z is up. Quaternions are (w, x, y, z). The TCP is the working point between the stock pads or the point specified in a design. At zero tilt the tool points down. At zero yaw the jaws move along world y and tool x points along world x. At 90° yaw the jaws move along world x. A flange tool turns with the wrist.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 720 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
