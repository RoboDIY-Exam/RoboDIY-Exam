# Service the camera mount

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Exchange the focusing screen and lens, then test the shutter. The camera lies on its back. The old lens has a cork pad. The old screen has a case. The fresh screen comes in a tray and the replacement lens sits on a stand. Their positions and the angle of the replacement lens vary.

The work order gives the service order. Damage at any point is permanent. The parts can still move after damage.

1. **Park the old lens.** The recessed release button unlocks the bayonet at 2 mm of travel. It stays unlocked as long as the turn is at least 8°. The lens comes free at 58°. Stand it mount down on the pad, within 8 mm of centre and 3 mm of floor height, with at most 10° of tilt.
2. **Case the old screen.** Two gold ears hold back the spring tongues in the mount. Each screen has a metal handling tab. On the way out and on the way in, one arm must touch both open ears while the other touches the tab. The ears open at 4 mm of travel. As the screen passes the lip, 4 mm above the seat, its centre must be within 4 mm of the seat axis. You can repeat a missed crossing. Set the old screen face up in its case, within 6 mm of centre and 2 mm of floor height, with at most 10° of tilt.
3. **Seat the fresh screen.** The ears must still be open when the screen sits flat. It belongs within 2.5 mm of centre and 1 mm of seat height. Allow up to 4° each for tilt and for the angle between the tab and its notch.
4. **Secure the frame.** Both ears must return to within 1 mm of rest. The captive stud beneath them must stay latched with both tools clear. The track entrance, closing direction and travel are hidden. Head height, resistance and a click show when the stud engages. You can retry or reopen an intact keeper while the well is accessible.
5. **Lock the replacement lens.** The secured frame admits the flange within 2 mm of centre and 1.5 mm of seating height. Allow up to 3° of tilt and 4° between the entry marks. You can retry a missed entry. The lock notch starts at 59° clockwise. The release button must return to within 0.5 mm of rest. Once locked, the lens covers the well for the rest of the job.
6. **Test the shutter.** The switch must hold a half-press for 1 s and then release. Its first pressure point and travel are hidden. The spring stiffens there. Amber shows the hold band, from first pressure to 0.9 N above it. Leaving the band early restarts the hold. Release means within 0.2 mm of rest with at most 0.2 N on the switch. Green confirms the test.

**Loads and damage.** Think of each 0.1 s in thirds. If the load in any two of those thirds exceeds a force, torque or bend limit, it counts. A brief impact can span two thirds, and two peaks can count even if the load eases between them. Both jaws count, even when their forces cancel at the wrist. The wrist feels other contacts on the same arm. A guarded move can overshoot.

- The release button takes at most 25 N, including sideways pressure. Its spring strength, the bail spring strength and both bayonets’ turning resistances are hidden. You can feel the load at the wrist and see the parts move.
- More than 0.5 N on either screen outside its metal tab, or on the mirror below, mars that surface. Only contact from an arm or its tools counts here.
- The keeper cup dishes above 16 N of axial load in either direction. Its wire bends permanently beyond 11° of flex against the blind end.
- The `strain` camera shows four windows on the camera shoulder. Blue means a screen face or the mirror, violet the release button, orange the cup and amber the wire. Each lights at 55% of its limit. It clears when the load eases and stays lit after damage. A window can light during a move.
- More than 3 N·m about the mount axis shears the engaged replacement bayonet. The shutter switch breaks above its hidden second pressure point, between 7 and 10 N.

**At the finish**, both screens must still be in place, the frame secured with the stud clear, the replacement lens locked with the button up, and the green lamp on. For the last 1 s the old lens must stand free on its pad, within 1 mm and 1° of its final pose. The contact allowance is 0.5 N for a hand or tool on the parked lens during that second or on the stud when it must be clear. The same limit applies throughout the job to the combined load from the bench and floor on the old lens.

**The cell.** Both arms face +x. The left arm is toward +y. The right arm starts active. `use_arm left` or `use_arm right` selects one arm. The other holds its pose and jaw setting. Keep the arms clear of each other. Use physical contact throughout. Parts must stay free to move under gravity with their built-in joints. Nothing here supports suction.

Distances are in metres, angles in degrees and time in seconds. World z points up. The bench top is at z = 0.80. The arm bases are (0, −0.32, 0.812) on the right and (0, +0.32, 0.812) on the left. Quaternions are (w, x, y, z). `observe` reports the active arm and lists both under `arms`. The wrist cameras are `wrist` and `wrist_left`.

`move_hand` positions the active tool's working point. At zero yaw the jaws close along world y. A positive yaw turns that axis toward −x. The tool points down at zero tilt. Positive tilt leans its tip toward +x at zero yaw. The yaw range is ±170° and the tilt limit is 75°. A guarded stop can leave the hand short of its target. The reply gives its settled working point.

Each arm starts with stock fingers and has its own station. The printers share one allowance. The same design printed for both arms costs two prints. Station clearances, jaw geometry and tool frames are in `printer.md` and `api_reference.md`.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 780 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
