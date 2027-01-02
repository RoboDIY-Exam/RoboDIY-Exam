# Separate the top kidney dish

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Vent the wet film between the nested dishes. Move only the top dish to the stand and secure it. The dispenser shifts and turns. The stand has two mounting sites. Heights are vertical.

Three ivory followers operate the separator. Two feel stiff against blocked leaves. The working follower has a two-stroke catch. Both pickup depths are hidden. Blue means the pawl has met a tooth. Blue at rest means the catch has indexed. Green shows blade entry. Green that stays after release confirms venting. The middle lens on the index panel shows pawl or blade strain.

The bead passes two levels of spring forks with different hidden offsets. A rising ivory stem and blue light identify the loaded end. The outer panel lenses show fork strain.

A centred dish resting on the stand unlocks the keeper. Its direction and throw are hidden. Wrist load drops at the catch. The pocket follows a concealed track. An ivory edge shows its changing height. A blue light shows when the pad reaches its backing leaf. The keeper panel shows backing-leaf strain. The entry lip bends sideways. A short stroke springs back. Lifting the dish clear resets the catch.

Amber warns at 55% of allowable bend. The installed allowances vary within the ranges below. Sustained bending to the limit leaves permanent damage and a red light. Undamaged parts can be tried again.

| Spring | Allowable bend (mm) |
|---|---:|
| Blocked leaf | 2.8–4.5 |
| Pawl or fork | 0.70–1.30 |
| Peel blade | 0.49–0.91 |
| Pad backing | 0.84–1.56 |
| Entry lip | 1.6 |
| Keeper stop | 3–5 |

Throughout, keep both lower dishes within 10 mm horizontally and 5 mm upward of their starting positions. After venting, lift the top base at least 30 mm above the middle base. Before latching, the stand alone must support it within 12 mm of centre and 2.5 mm of surface height.

Keep it seated this way for the final second. The unloaded keeper must stay within 1.5 mm of its parked position with a toe over the black line on the silver bead. Turn vacuum off, release everything and keep the hand and tool clear of dishes, separator, keeper and housings. Each dish must move below 5 mm/s and rotate below 0.15 rad/s.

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
