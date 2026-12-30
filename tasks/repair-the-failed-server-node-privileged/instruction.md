# Server node repair: cable, cover, memory and jumper

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Repair the server node on the ESD bench. The node, fixtures and parts can be in different places. Complete these jobs in order.

1. **Unplug the blue cable.** The four ports face −y. Only the straight part of each cable is solid. While the latch on top of the blue plug is pressed down with at least 3 N, only the jack’s grip resists withdrawal. Its strength is hidden and can be felt at the wrist. Bring the plug at least 16 mm out along the port axis.
2. **Remove the cover.** It comes free when the plug is clear and both captive screws are at least one full turn (360°) out. Each crossed screw head has two pairs of slots. Either can feel seated. The working pair, thread hand and friction are hidden. Wrist torque, the spindle index and movement of the bezel show what takes the load. The index can spring back at its seat. The paper label changes position between benches and is visible on camera. Move the cover’s centre at least 100 mm sideways from its seat.
3. **Release the failed memory stick.** Find the red mark. Both white levers on its slot must open together. Their spring resistance and release angle are hidden. You can feel the resistance and see the tabs move. The stick pops up when it is free. The ejectors then swing out onto their open stops. The lengthwise position of the keyed contact carrier inside the rails is hidden and varies between nodes. The seated red stick shows its registration in the memory camera. Removing the stick exposes the pale indexing web.
4. **Bin the failed stick.** Leave its centre inside the red bin and below its rim.
5. **Latch the replacement.** The green-marked stick starts in the blue stand. It fits either way round when the notch in its lower edge clears the indexing web. For the catches to engage, centre the notch within 1.1 mm of the web along the slot. A stick resting on the web stands proud. Further pressure raises the wrist load while the levers stay open. The slot’s resistance is hidden and can be felt at the wrist. Both levers snap shut when the stick sits squarely home. Leave the midpoint of its lower edge within 1 mm of seated height and the stick within 3° of upright.
6. **Move the yellow jumper from pins 1–2 to pins 2–3.** Pin 1 is nearest the ports. The cap’s grip is hidden. You can feel it release. Lift the lower face at least 6.5 mm above the header base. Either end face can rest on the base. Leave its centre within 0.5 mm of the midpoint between the target pins horizontally and within 0.5 mm of the base in height. Align the long axis within 10° of the pin row, with at most 5° of tilt.
7. **Secure the cover.** Leave its centre within 2 mm horizontally and 0.8 mm vertically of its original seat. It may face either way, within 2° of that alignment and 1° of level. Both screws must be back within 30° of their seats along the threads and the cover must be held again.
8. **Reconnect the blue cable.** The latch clicks when the plug is squarely home with the latch free. Leave it latched in its original port within 1.5 mm of its starting position along the port axis.

**Protect the parts.** Damage uses the median of three successive readings at 30 Hz (0.1 s). Force readings use the net contact load averaged over each sample. Damage limits allow 0.05 N or 0.05° for measurement precision. Crossing any of them permanently fails the repair.

- Each screw has two strain windows in its close-up camera. The window toward −x shows twist in the bezel tabs. The other shows twist in the insert. Each turns amber at 6.6° in either direction and clears when unloaded. Above 12°, the tabs tear or the insert strips and its window stays red. An off-centre straight press can twist the bezel even at fixed wrist yaw.
- The plug can pivot on the jack edge. Load on the jack floor, including the wall just below the ports, can exceed the wrist reading. The lamp in the ports camera remembers the highest warning. It turns amber at 27.5 N. A guarded hand move stops on that live jack load even if its hand-force setting is higher. The reply names a jack stop and gives its load. A quick impact can overshoot before the arm unloads. Above 50 N the jack fails and the lamp stays red.
- The tool load limit on either memory lever is 40 N throughout. At or beyond 30° open, a sustained tool load above 8 N fractures its moulded stop. Pressure from both jaws on one lever adds. The stick popping up signals release even if the tool can still travel.
- A sustained load above 7 N from the replacement on the indexing web crushes it. Three windows beside the memory bank show strain. From +y to −y they monitor the +y ejector stop, the −y stop and the web. They turn amber at 4.4 N on an open stop or 3.85 N on the web, clear when unloaded and stay red after failure. A broken stop folds past its normal travel and prevents latching. A crushed web can let the stick drop. Even a later snap leaves that socket unserviceable.

**Leave the bench safe.** Keep the plug, cover, both service sticks, both levers and the jumper off the bay floor throughout. For the last 1 s, keep all seven in their finished states, released and clear of the arm and tool, with the vacuum off. Each part must move at most 1 cm/s and turn at most 0.2 rad/s. A floor touch at any time or a hand/tool touch during the final hold counts above 0.4 N on the plug, 0.5 N on the cover, 0.3 N on either stick, 0.2 N on either lever and 0.02 N on the jumper. Keep gravity, dynamic bodies and the supplied fixture joints in use.

Distances use metres unless marked otherwise. World z is up. The bench top is at z = 0.78 and the arm base is at (0, 0, 0.788). Quaternions use (w, x, y, z). The tool centre point (TCP) lies between the stock finger pads or at your design’s `tcp_mm`. At zero tilt the tool points down. The jaws close along world y at yaw 0° and along world x at yaw 90°. A flange tool turns with the wrist. A yaw request takes the shorter path unless a wrist stop intervenes. The reply reports a change of path or a refused move. The stock pads open to 80 mm. Each tip is 18 mm wide and 15 mm thick. A printed tool must fit through the station’s 250 × 150 mm opening. `./robot spec` gives the clearance on each side.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
