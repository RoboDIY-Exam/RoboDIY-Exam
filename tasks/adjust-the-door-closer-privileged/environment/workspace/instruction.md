# Adjust a door closer

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Adjust the pet door’s sweep and latch speeds, then prove that it catches.

The spring pulls the blue door shut against a draught strip. The white latch slides up and down beside the orange pull ear. Its tip can rest on the nose of the brass strike even when the door looks shut. Two slotted valves sit in wells beside the closer arm. Clockwise from above slows the return. The slots hide how far the needles are open. Either valve can affect both intervals. Which interval each controls, the spring force and the latch preload vary. You can see their effects on the timer and feel resistance at the wrist.

**Work order**

1. Lift the latch clear by contact. For each test, release the door at or beyond the orange 85° line. Let it swing freely. Keep the robot and its tool off the leaf, ear, latch, draught strip, valves and frame until the catch. First get a baseline through the split. A later stall still leaves that baseline valid.
2. Then turn a valve. The cyan timer measures the sweep from 80° to 15°. Set it to **3.0–4.0 s**. The amber timer measures the rest of the swing to 1°. Set it to **0.8–1.3 s** with the sweep still in range. Both displays hold their readings. Allow **4 s** from the split for the latch to catch. Amber shows STALL if the door misses its timing line by then.
3. At the final setting, get **two successive** free returns that meet both times and catch. On each catch, at least **2 mm** of white tip must extend down behind the strike. Keep the gap at the free edge at most **2 mm** on both catches, through proof and at the finish. An interrupted return, a missed time or catch, or fresh valve contact or adjustment restarts the pair.
4. On the second or a later qualifying catch, pull outwards on the ear alone. Sustain **4–6 N for 0.4 s** or longer. Touching the latch or losing the catch ends that proof opportunity. Another qualifying return is needed. Finish with the door caught, the robot and tool clear, nothing attached to a part, and the mechanism at rest for the last **1 s**.

**Damage and warnings**

A load above its limit for **0.1 s without a break** permanently damages that part. A held part can still carry a load. Opposing pushes on the keeper cancel. At the latch, add the upward pushes. For side load, add the strength of each sideways push, even when two jaws push in opposite directions.

- The latch shoe is hidden. Under lift, the cyan lights show where it bears along the tab. Off-centre lift bends the thin web. The red light beside pink warns at 1.2 N·mm. Above **2.4 N·mm** the web cracks. Blue shows the latch is clear. Above **3.6 N** upwards the retaining clip snaps. Yellow warns at 0.7 N sideways. Above **1.6 N** sideways the guide cheek cracks.
- Above **12 N** outwards on the latched ear the keeper bends. A separate pin supports the ear. Its hidden bearing changes height as the ear gives. White shows when the working surface carries the load. Under outward contact, amber and violet show lengthwise and vertical offset. Green means centred. The other red light warns of pin strain. The pin kinks above its own rating, **1.33–2.47 N·mm** across assemblies.
- A white spindle ring marks a nearly closed needle. Contact torque above **0.11 N·m** in either direction at the seat mushrooms the brass tip. Turning either head can build oil pressure in either direction. Pressure fades when the head is still. Pink warns that a diaphragm is bowing. Either diaphragm buckles above the closer’s hidden pressure rating, **35–65 kPa** in magnitude. The pin and diaphragm warnings begin at half their respective ratings and stay visible briefly. One movement can pass warning and damage.

Use the installed mechanism by physical contact. Keep all six moving parts present, dynamic and under gravity. Never set their poses directly. Use only the declared joints on these parts, including disabled joints. Leave every suction joint off.

Positions are in metres, times in seconds and angles in degrees. World z is up. From above, the shut leaf points along +x and opens towards +y. The gap is the distance the free edge has moved out from shut. Stand position and slot angles vary.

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
