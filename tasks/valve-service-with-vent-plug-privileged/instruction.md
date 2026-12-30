# Valve service: vent plug, gasket and cover

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the gasket in the blue vacuum-line valve. Open the vent, release the bonnet, put the black gasket in the red scrap bin and seat the green replacement. Refit and latch the bonnet, tighten its screws, then close the vent. These stages count in order. The valve, tray and bin can be in different places on the bench.

### Vent

A hex plug sits on a washer in a narrow pocket. The inspection slot gives a view of the head. The vent opens at 360° from its original seat. The plug and each bonnet screw have a hidden thread hand. The head marks show rotation. At the seat the wrist feels resistance to further tightening. Fastener friction varies, as do the pocket and groove depths. The wrist feels the turning load, and depth images show the surfaces.

A bronze collar beneath the plug takes downward thrust. **Lifting a tool that is still wedged against the head can push the plug down and dish the collar.** Twisting or pulling while jammed can also damage the pocket. Side load at the wrist and a hand that falls short of its target are signs of binding. The rim, slot and pocket wall together can take 150 N of direct push from the robot and tool. The washer and pocket floor are separate bearing surfaces.

The collar and the aluminium gasket seat each have their own hidden rating between 16.8 and 31.2 N. Above its rating the collar dishes or the seat dents. The seat takes direct pressure from the robot or tool anywhere on its surface. Each part has a round indicator that rises with pressure. At 55% of the installed rating its cap jumps and exposes an orange band. It holds the peak for 8 s. The vent rim light shows whether the collar is under warning load now. Other contacts can mask a part's load at the wrist. All material damage in this job is permanent.

### Bonnet

The steel bonnet sits flush in a recess and can bind if tilted. The vacuum and screw clamp releases with the vent open and both captive screws at least 720° loose. The first 300° of travel on each screw unloads a spring. If the two sides differ by more than the spring's rating during that travel, its retainer kinks. The installed rating is between 73.5° and 136.5°.

When the bonnet is back within 5 mm of its seat in both height and radius, the flange can take load again. Each screw draws down from two turns loose to its seat. The flange bends if the difference in take-up exceeds its rating. Its rating is between 115.5° and 214.5°. The two ratings are hidden. Each has a separate indicator whose cap rises and exposes a white band at 55% of its rating.

Two bronze bolts also retain the rim. Each has a spring-centred slide under a hood. The working direction and the opening and return strokes vary. The nose shows whether the bolt latched. A short stroke can spring back. A missed latch can be tried again. With the clamp released, both bolts must latch fully open together. On reassembly both must latch home and the slides must centre. Allow 1 mm of play at the required stops and centres.

Pushing against a slide stop loads the catch leaf. A retreat can also load it if the tool is still caught under the hood. The wrist feels resistance while the slide barely moves. Each leaf bends above its own hidden rating between 15 and 25 N. Its amber flag rises at 55% of that load and stays up for 8 s after the load subsides.

Two visible rivets mark the ends of a backing strap under the bonnet facing. A loaded lift more than 7 mm from the strap centre peels the facing. The strap position varies. The paper label prevents a vacuum seal on the paper.

### Gaskets and final fit

The black gasket lies below the seat face. Its centre must finish inside the scrap bin and below the rim. The seat has a removal cut and blind cuts. Their positions vary. Their floors are visible or can be felt with the bonnet off.

The green gasket sits on pins in the grey tray. Its hollow band creases above 16 N of squeeze from both jaws combined. The jaw opening shows when the band takes load. Seat the ring within 0.4 mm of the groove axis and floor, tilted no more than 1.5° from flat. Either face can be up.

The ring has a pale moulded tab. Of three similar keyways, only one clears it fully. The tab and keyway positions vary independently. At the final hold the tab must point within 8° of that keyway's centreline. Outside this angle, a tab trapped between bonnet and seat is cut above 2 N of bonnet pressure. The ring can be repositioned before it is trapped.

Refit the bonnet within 0.4 mm of seat height and 1 mm of the valve axis. Allow 1° of tilt and 5° of rotation from slot alignment. A half turn also aligns the slots. Both screws and the vent plug must finish within 30° of their original seats, with the clamp engaged.

For the final 1 s, keep the completed repair in place with the bonnet and replacement gasket still. Release attachments, switch off vacuum and keep the hand and tool clear of both gaskets, the bonnet, the vent plug, the slides and the bolts. The bonnet and both gaskets must stay off the floor throughout service. Keep them under gravity and use only the provided mechanisms and normal tool attachments.

### Coordinates and tools

Distances are in metres, time in seconds and angles in degrees. World z points up. The robot base is at (0, 0, 0.812), 12 mm above the bench. Quaternions are (w, x, y, z).

`move_hand` moves the working point. For the stock fingers this is between the pads. A printed design sets it with `tcp_mm`. The tool points down unless tilted. At zero yaw the jaws close along world y. At yaw ψ a flange tool's x axis points along (cos ψ, sin ψ, 0). The tool turns with the wrist. The hand takes the shorter turn if it can. The reply reports a change of direction or a wrist stop.

The hand is about 200 mm along the jaw axis and 63 mm wide. Its lower face is 66 mm below the flange. The stock fingers reach 112 mm below the flange and open to 80 mm. Each tip is 18 mm wide and 15 mm thick, increasing to 21 mm and 24 mm farther up.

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

90 minutes of wall-clock time from the start of your session.
