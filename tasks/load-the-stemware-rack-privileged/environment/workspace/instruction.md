# Load a stemware rack

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Load both glasses bowl down, roll the rack home and prove the spray bar clears them. The blue wine glass belongs in the rear saddle (farther along +x). The amber flute belongs in front. Both start inverted in the drainer.

Each saddle has two padded wires and a gold comb. A red tab locks at three tilts and can catch between settings. Rack position, drainer position, saddle spacing and marked inclinations vary. The hidden spring preloads show in the loaded saddle heights. At a tab stop the white stripe stalls relative to the comb.

The ribbed feet cannot hold suction. Their outlines and the jaw opening at first contact show their size. Two opposite white arcs mark the full-thickness edge of each foot. A dark line joins their centres. The edge between the arcs is ground thin. Their directions vary independently and turn with each glass.

The rack rises over a crest. Its spring clip sits under the rails at a different position on each rack. Pressure rises at the wrist when the slide reaches the clip. The clip springs back when unloaded.

The hub has a handed ratchet. The white cap in the hood window rises as the catch rides a sloping tooth. In the other direction the hub takes up a little play, then stops against an upright face. The tooth slopes, cap motion and wrist resistance show which way this hub runs. Forcing the stop shears the catch.

**Handle with care**

Damage is permanent. An overload counts when it lasts for most of a 0.1 s interval. Two brief peaks can be enough. The wrist guard can overshoot, and it cannot feel jaws that press against each other. Either saddle can damage either glass.

- A rim chips above 12 N on one padded wire. A stem breaks above 9 N sideways at a comb slot. A foot cracks above 6 N against the bar or hub.
- Squeezing a foot can chip the whole bead or its thinner ground sections. Both jaws count together in the foot plane. Strength varies by glass. A stalled jaw can still increase the squeeze while the wrist reads near zero. The bead light turns amber well before either edge chips.
- An engaged tab tongue shears above 4 N sideways. Its keeper tears above 8 N pulling outward under a rung near the travel stop.
- The rail clip splits under excess pressure from the slide. Its strength varies by rack. The rail light turns amber while the clip can still spring back.
- The hub catch shears above 2.4 N against the ratchet wheel.

In the wash camera the lights on the +x wall show rim, stem, foot against bar, bead, tab, rail clip and hub catch, in order of increasing y. Amber means early strain and stays visible for 5 s after unloading. The last four lights stay red after damage. A fast move can pass through amber before you see it.

**What counts**

Stages count in order and may coincide. A stage registers when the hand and tool are clear of moving parts, with nothing attached. You may touch fixed surfaces throughout and the rotor until the final hold.

1. **Seat both glasses.** Each rim rests across its own pads. They must bear at least 0.15 N in total, even if one carries all the weight. In the saddle plane, the rim centre must be within 4 mm of the pivot. The entire rim must be within 1 mm of that plane. At the comb, the stem must be behind both tips and within 5 mm of the slot centre.
2. **Lock both combs.** Keep the glasses seated. Each tab must sit in a valley with its stripe within 0.7 mm of its mark, counting lift and sideways offset together. Leave at least 3 mm between the glasses along x, including bowls and feet. Neither foot may project above the underside of the bar. Before home, allow for the remaining rise to the 3 mm wash rails.
3. **Roll the rack home.** Keep the glasses seated, locked and clear. Finish within 1.5 mm of the home stop and 2–4 mm above the loading rails.
4. **Prove clearance.** Turn the bar through 360° in its free direction. Retracing an arc adds nothing. A brush between rotor and glass, a lost setting, an attachment or prohibited contact cancels the turn. You can pull the rack out, make a correction and turn again.

Release the rotor. Keep the completed turn and all settings for the final 1 s. Every moving part must stay within 1 mm and 1° of its pose at the start of that second.

Gravity stays on. Only the appliance joints constrain the moving parts. Commands use metres, seconds and degrees. World z points up. Quaternions are (w, x, y, z). At zero yaw the jaws move along y and the tool's x axis points along +x. Positive yaw turns that axis toward +y. Tilt is about the jaw axis.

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
