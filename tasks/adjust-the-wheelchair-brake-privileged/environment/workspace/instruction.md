# Adjust a wheelchair brake

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set the parking brake on the raised wheel and prove that it holds and releases.

A slotted clamp holds the shoe carrier beside the eccentric tyre. The orange lever can spring open
before it crosses centre. The white stripe follows the wheel. The turquoise handle loads the hub spring.

Stand position, starting gap and slot angle vary. The tread gauge shows how far the tyre runs off centre
and where it runs high. The wrist feels thread drag. The washer slope and clamp stiffness are hidden.
Watch the thrust and the carrier as the washer takes up. It can shift the carrier either way.
The lever index shows where the lever crosses centre. Each hub spring has its own hidden pickup angle,
stiffness and recovery time. The wrist feels the spring engage. Torque can fade during a hold, and the
bonds can pull tight on release. Washer and damper pressure can rise before the brake holds.

### Read the stand

In the `dial` camera, the yellow tick on the round dial points along world +x. Angles increase counterclockwise, 5° per tick.
Red marks high tread and turquoise marks low tread. The scales below read from left to right.
Tread height reads zero in the middle. Green bands show working loads. Each vertical pointer reads the
current value. A pink tab holds the highest reading from an action, including a wait. It stays there
until the scale takes a reading during another action. Both pointers stop at the ends of the scale.

| Scale, from top to bottom | Per tick | Yellow warning | Permanent damage above |
|---|---|---|---|
| Hub torque, either direction | 0.1 N·m | 1.10 N·m | 1.45 N·m shears the pin |
| Tread height | 0.1 mm | — | — |
| Shoe clearance | 1 mm | — | — |
| Shoe load | 5 N | 32 N | 50 N flattens the tyre |
| Clamp thrust | 10 N | — | 135 N dents the rail |
| Washer pressure difference | 1 N | 5 N | 10 N buckles the diaphragm |
| Largest sideways load on one slot lip | 2 N | 9 N | 17 N chips that lip |
| Lever damper load | 1 N | 6 N | 12 N ruptures the seal |
| Highest tension on either hub bond | 2 N | 7 N | 14 N peels that face |

Damage limits apply throughout the job, including retries. The floor limit is 0.5 N from any one part.
A surface overloads if most of its readings in any 0.1 s exceed its limit.
One isolated spike cannot cause damage. A dip between peaks may still leave the part overloaded.
The lip warning stays yellow. Diaphragm, pin, seal and bond damage leave a red light.

### Work order

1. **Survey the tread.** Make a full turn with the brake off to register both marks.
   A full turn spans 360°. Retracing an arc adds no travel.
   Off and latched mean within 1° of the open and closed stops respectively.
2. **Set the brake.** Set the clamp to 60–85 N. The lever must stay over centre and latched with the hub
   unloaded and the arm and tool clear. Clear means touching no parts or fixtures.
   If thrust leaves the band, the carrier shifts more than 0.1 mm or the clamp turns more than 0.5°
   from this position, set it again and repeat the proofs and free turn.
3. **Prove the brake.** At each mark, test the handle in both directions with the brake latched.
   A stroke starts when torque reaches 0.1 N·m in either direction. Below that load the hub is unloaded
   and the stroke ends. Throughout the stroke, stay within 6° of the mark and within 2° of
   the wheel angle at the start. Touch only the handle.
   Hold 0.8–1.0 N·m for at least 0.5 s in continuous contact. Reversing torque or exceeding the top
   of the band spoils the stroke. Unload after every hold. You may retry a missed stroke.
4. **Check release.** After all four strokes, make another full turn with the brake off.
   Keep at least 1 mm shoe clearance throughout this turn and at final rest.
5. **Finish.** For the last 1 s keep the clamp in its working band and the brake off. Leave all parts still,
   arm and tool clear, vacuum off and nothing attached. Keep all seven parts free to move under gravity
   with only their original joints working.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 780 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
