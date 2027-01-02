# Repair a keyboard space bar

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Repair the sticking space bar and demonstrate that it works from both ends.

Three ribbed posts hold the ivory cap. The centre post works the switch. A gold wire links the two orange end inserts. One bent tip has slipped out of its window. None of these parts seals to suction.

The keyboard and cradle positions vary. Feel each post's grip at the wrist. The cap hides the escaped end, how far it slipped and the unequal pilot heights. White bands show how far each wire tip enters its window. Scales show insert travel in millimetres.

Each orange insert has a split pilot and two green service pads. One pad has solid backing. The other shares a spring clip with the pilot tip. The backing is hidden and can be on either side, independently at each end. Under light pressure the backed pad follows the shoulder. The spring pad sinks first. Watch the shoulder scale and the violet lights on the deck and front of the case. Resistance rises when the clip runs out of travel.

### Work order

Work in this order. In each pair of tests either end can go first. From first touch until both ends return, apply pressure only at the point under test. Each insert includes its pilot, ribs and pads. Release fully between tests. For a release, the robot and tool must be clear of all parts, with vacuum off and nothing attached.

1. **Park the cap.** Leave it released on the cradle supports, legend up. Its bottom centre must be within 4 mm of the cradle centre along each horizontal axis and within 0.6 mm of support height. Keep the cap level within 5° when parked or fitted.
2. **Restore the linkage.** Each tip must extend at least 1.5 mm into its window and be within 1 mm of centre vertically. Keep both tips engaged. With the cap parked, test each bare insert. When it is at least 3 mm down, the other must be at least 2 mm down. Both must return to within 0.5 mm of their upper marks after each release.
3. **Refit the cap.** Leave it released and up. Each socket skirt must sit within 0.6 mm of its shoulder vertically and within 0.8 mm of its post centre along each horizontal axis. All three must stay seated.
4. **Test both blue dots.** Press only on the top of the cap within 6 mm of the chosen dot's centre. The switch and the opposite dot must both travel at least 2 mm down at the same time. The green lamp shows when the switch reaches this depth. After each release the cap must come back up. Up means the lamp is off and both dots are within 0.6 mm of their original height.

Pink warns of pressure outside the test area or on both dots. Red warns of a loose socket. A missed test can be repeated after release. A lost seat cancels both fitted tests. If either tip slips out of engagement, repeat the work from step 2.

After both taps, leave the bar fitted, engaged, up and released for at least one second. All parts must stay still throughout that time, moving at most 0.01 m/s and turning at most 0.1 rad/s.

### Permanent damage

These limits apply throughout the job. If the net force exceeds a limit for most of any 0.1 s interval, the job fails even if no crack shows. Warning lights linger for one second. A sudden overload can outrun them.

| Load | Warning | Limit | What happens above it |
|---|---|---|---|
| Squeeze across the long outer walls, both jaws added; a sideways hit on one wall counts too | Cyan at 15 N | 30 N | The skirt splits |
| Upward pull against either insert stop | Yellow at 7 N | 14 N | The barb tears |
| Side pressure from the hand or tool across the flats of any turquoise wire sleeve, both jaws added | Yellow at 3 N | 6 N | The anti-rattle tubing splits |
| Wire thrust along its length against either insert, in either direction | Yellow at 1.1 N | 2.2 N | The window cheek snaps |
| Direct downward pressure from robot or tool on a spring clip, through its split pilot or spring pad | Violet at 0.35 mm of flex or 0.9 N | 1.8 N | The clip creases permanently |
| Total direct downward pressure from robot or tool on either insert | Yellow at 3 N | 6 N | The pilot support buckles |
| Downward pressure on a socket rim that misses its post | Red and rising wrist resistance | 18 N | The mount cracks |
| Floor contact by any one part or rib | — | 0.5 N | The part counts as dropped |

Yellow marks the affected end. Opposing jaw forces can cancel at the wrist. The opening and the lights show a pinch.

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
