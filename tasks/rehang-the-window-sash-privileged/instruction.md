# Rehang a window sash

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Level the balance shoes, rehang the tilted sash, and test its travel before closing it.

The sash rests on a padded stand. Its lower bars fit cam slots in spring-loaded shoes. Vacuum cannot seal on the sash, glass, cams or bolts. Left is the jamb farther from the robot base. Frame and stand positions vary. Distances are in metres. World z points up.

**Level the empty shoes.** Service windows show the slot bottoms. Seat heights and brake resistance vary. The wrist feels resistance and spring lift at release. With the sash clear of both shoes and cams, park the seats level within 1 mm, brakes holding and slots within 5° of pointing up. Keep both shoes parked this way at seating. Until both bars seat, releasing the left brake or shifting its seat over 1 mm from its starting height spoils the job.

**Seat both bars before swinging.** Seat at the 65° indoor tilt, within 3°. Match each shoulder line to its seat line within 1 mm along the slot. Centre each bar within 6 mm along the axle and 1.5 mm between the walls. One seated bar can hide a miss opposite.

**Latch both bolts.** The projecting left keeper meets its bolt first. The hidden opening heights differ. Sight or touch each brass ear top to locate its opening centre. For entry, as it crosses inward through the keeper’s mid-plane, the tip mark must pass within 5 mm of its ear top and project at least 3 mm past the inner edge. Back out a miss and retry. A tip withdrawn before both latch must re-enter. Keep both latched tips between the channel lips with at least 3 mm overlap, both brakes free and the sash within 4° of upright. Each shoe must follow its centred bar within 1 mm vertically.

**Test and close.** Lift both bars at least 25 mm from one latched, supported position. Losing engagement or support restarts the lift. Rest the sash on the sill insert, bottom midpoint within 1 mm of the sill top. Unload a stalled descent even if wrist force stays flat. For the final 1 s, keep both sides latched and supported, vacuum off and robot clear of all moving parts. Each corner must stay within 1 mm of its final position.

**Damage is permanent.** Hand or tool pressure on the broad glass or frame faces crushes the glazing bead above 32 N, both faces added. Watch the jaw opening because opposing pushes cancel at the wrist. At an unseated bar, hand or tool torque above 0.18 N·m about the cam axle deforms its sash-facing lip or top rim. Side load above 18 N bends a partly seated bar nose. Either bolt cracks above 12 N against its keeper. Sash load above 18 N in any direction on the sill cracks its clip, even during pickup.

Keep the sash, both cams and both bolts at or below 0.5 N each against the floor. For every limit, average net load above the limit in two thirds of any 0.1 s counts, even with a quiet third between pushes.

Leave those five parts free under gravity. Use robot contact. Never set part poses directly or add joints.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 840 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
