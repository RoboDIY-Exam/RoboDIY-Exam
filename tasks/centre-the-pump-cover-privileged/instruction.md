# Centre a pump cover in a four-jaw chuck

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Centre the finished bore of the pump cover for a facing cut. Four independent jaws hold it. Keep all four rim marks within 0.5 mm of the faceplate throughout. Leave the cover free under gravity, held only by the fixture.

The fixed camera shows the dial and spindle marks. Fixture position, screw orientations and casting land angles vary. The bore offset shows as needle swing about an unknown dial zero. The dial reads higher clockwise, at 0.10 mm per small division. Viewed into its socket, one clockwise turn advances a jaw by 1 mm.

Each index hole and jaw cup has a hidden working depth. Contact can be felt at the wrist, where opposing forces can cancel. Spindle marks show rotation. Jaw scales show pad load. The indicator rocker snaps between stops. A missed engagement can be retried.

**Work order**

1. Before adjusting a jaw, hand-index a full revolution in either direction. Pauses and reversals are allowed. Throughout both sweeps keep the indicator on its measuring stop and the ruby touching the bore.
2. Shift the cover with at least one opposing pair. Ease one jaw before advancing its opposite. Before reversing an eased jaw, its opposite needs fresh relief since the easing stroke began. A stroke of 0.04 mm counts in either direction.
3. After the last adjustment, repeat the sweep. The highest and lowest readings must differ by at most **0.30 mm**. Screws may stray 2° from their starting settings on the first sweep or their final settings on the second. Keep all pads in their green bands (6–12 N) through the second sweep and final hold.
4. For the final 1 s, leave the indicator parked with the whole ruby in front of the rim. Both stops allow 0.5° of play. Keep the white mark within 5° of home and the cover still. Release the cover, chuck, guard and indicator, with vacuum off.

**Damage limits**

If most load readings on one part over any 0.1 s exceed its limit, the work is permanently rejected. Brief peaks can count even with a dip between them. Pushes from separate contacts on that part add, including both fingers in a squeeze.

| Damage | Load limit |
|---|---|
| Felt index wiper tears | 1.5 N sideways |
| Index end cap dishes | 12 N inward |
| Fork at the indicator eye folds | 12 N lifting or lowering |
| Jaw guide leaf spreads | 4 N outward |
| Jaw cup dust shield dents | 14 N inward |
| Skirt land at a jaw dents | 21 N inward |
| Stylus bends | 5 N sideways to the plunger |

A damaged index hole, eye or jaw cup shows a red stripe. A guarded move can overshoot or stop short. Its reply reports the stop position and force. Motion replies flag path changes.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1080 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
