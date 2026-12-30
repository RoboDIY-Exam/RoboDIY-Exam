# Balance a surgical microscope

You operate two simulated Franka Panda arms in one live episode. You design their tools. The stations print and mount them. There are no resets.

## The task

Balance the microscope head after a camera adapter change. Secure it for transport. The new adapter's ballast is hidden. Its effect shows in the way the head tips when released. Slide A runs along the housing. Slide B runs across it. Their square shafts have marked faces and the slides have coloured scales. Each shaft's socket depth and feed direction are hidden. The scales show slide travel.

**Withdraw and balance.** The amber pointer shows head tilt. The two long marks are horizontal and 60°. Use a tolerance of 0.5° at either mark, including the final return to horizontal. With the pin home, take the weight in the handling journal's slots. Keep the head level and supported throughout withdrawal. The draw eye and the brake tab pull towards the front. For either, open means at least 13 mm out. Paint marks full travel.

For a free release, open the pin and brake. Let go of the head and keep both arms and tools clear of the instrument and stand. Observe a horizontal release before adjusting A. Pass the horizontal test before observing an inclined release. Observe that release before adjusting B. Both shafts need adjustment. Support the journal for every adjustment. An adjustment is a net turn of 3° in either direction, measured from the start or from the previous adjustment of that shaft.

Start each test with the head still, at most 1°/s. For 3 s the pointer must stay within 1.5° of its release angle. Keep clear of the padded rests at −16° and +76° throughout. After the last adjustment, pass the free-release test at both marks in either order.

**Protect the fittings.** Damage is permanent and fails inspection. A load must stay above its limit continuously for 0.1 s to cause damage. Both jaws count together. A force guard can overshoot. A parked hand can still load a fitting when the other arm moves.

- A pin that sticks under a 4 N pull warns of binding. The dial shows bush deflection. Outward pull above 6 N stretches the eye, even at full travel. Pull above 13 N together with sideways pressure above 8 N scores the bush.
- Each shaft has a brass sleeve over steel drive flats. The lip, shoulder and floor can all stop a probe. The wrist reads the combined load on the whole hand and tool. A guarded hand move stops and backs off when either sleeve's torque crosses 0.0033 N·m in either direction. An amber flag beside that shaft records the warning. The switch rearms when the load drops. Sleeve torque above 0.006 N·m tears the tongue and jams the slide.
- Inward thrust above 6 N sets the shaft's thrust ring and stops the feed. Torque above 0.32 N·m against either end of the ±15 mm slide travel strips the feed nut.

**Secure for transport.** The spring guide returns to a hidden fine dial mark each time the pin opens. The pilot can enter within 0.6° of that mark. A miss stops the pin and raises inward force. You can retry. Inward force above 4.5 N against the guide face folds it and blocks the bore. Engage the guide, return the head to horizontal and seat the pin within 1 mm of home. Leave the brake open and both arms and tools clear for the final 1 s.

Move parts only by physical contact. Keep all seven moving bodies free to move under gravity on their original joints. Do not add joints or attach suction.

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
