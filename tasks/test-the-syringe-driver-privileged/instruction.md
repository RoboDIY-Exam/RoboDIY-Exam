# Prepare and test a syringe driver

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Fit the dry service syringe. Complete these checks in order.

Amber advances toward the cap (+x). White reverses. Each key’s switch closes at a hidden 1.5–11.5° from level. Ease each down until the green pilot lights. It goes dark on release, 0.6° back from closure. A tap completes 1 mm even after release. Continuous travel starts after a 1.75 s hold. A hard stop lies 1.6° past closure. Above 8 N down on either stop, an orange crack marks the switch carrier and both keys go dead. Feel the wrist load rise. Guards can overshoot.

Read settled travel at the orange rod index. The isolated mark is zero. The spring takes up 2 mm forward of zero, then reads 2 N per division.

Tray, driver and carriage positions vary. The hidden guide shim requires collar lift equal to the teal gauge’s rest-to-stop travel. Read both millimetre scales. Feel resistance rise at bottom. More than 12 N down on the bottomed gauge buckles its stem. The button sticks down with an orange bend. The hidden screw phase leaves the collar proud on a crest and flush at its white line in mesh.

Damage is permanent. Limits use 0.1 s median loads. Opposing jaw pressures can cancel at the wrist.

1. **Barrel.** Above 18 N combined hand or tool pressure the clear sidewalls craze white. Jaw travel stalls on contact. The dark flats are reinforced. Inspect both windows. Centre each ear over its groove floor and seat within 0.7 mm. Close the clamp to within 1 mm of shut. Above 16 N down on a ledge an ear cracks.
2. **Mesh.** Raise the release at least 3 mm as the empty pusher enters the striped band. Seat the nut within 0.3 mm of flush there. Leave at least 1 mm between face and plate at lift and at the start of open entry. Above 7.5 N on the guide lips the tongue folds orange. Above 12 N closing on a crest the nut tooth rolls. Either leaves the collar proud.
3. **Pickup.** For powered tests keep the barrel seated and clamped, nut meshed, vacuum off and held parts released. Touch only the rocker during measurements (contact above 0.05 N counts). Park both catches open before pressing forward. Keep them open through entry. Jog forward at least 0.7 mm to within 0.4 mm of the plate. Close the catches. Each white tip must overlap the plate by at least 1 mm in height and width, its retaining face within 0.4 mm. Above 12 N across both catches a return link breaks and one stays open.

   Start one reverse tap within 0.6 mm of zero at or below 0.25 N. Release before continuous travel. Both tips must hold from before pressing through settling. The rod must follow at least 0.7 mm relative to the barrel. If the plate escapes or the barrel or nut loosens, repeat entry. Retry an intact pickup from zero.
4. **Alarm and release.** Advance the captured plate until 16 N forward thrust trips the drive. Travel stops and the alarm lights. The syringe scale must then read 13–17 N. Reverse until the scale reads at most 1 N. Reversing also resets the alarm. For the final second leave parts at rest, barrel seated and clamped, nut flush, tips engaged, vacuum off, rocker released and hand and tool clear of syringe, driver and tray.

At rest, part speeds stay below 0.01 m/s and 0.10 rad/s.

Positions are in metres in the world frame, z up.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 840 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
