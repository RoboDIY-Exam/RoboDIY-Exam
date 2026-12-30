# Bicycle hub: lock ring, worn sprockets and spacer

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change the two worn sprockets on the rear bicycle hub in the red clamp. Put both dark sprockets in the blue scrap bin. Their bright replacements are on the green tray. Reuse the black axle cap, the steel lock ring and the thin gold spacer. The larger grey sprockets stay on the hub. There is a grey mat beside the tray.

The fixtures move between scenes. The hub, ring and new sprockets also change orientation. The worn bores are rusty and the new ones are oiled. The force needed to slide each sprocket or the cap, the grip of the old grease under the spacer and the ring's turning resistance are hidden. The wrist feels resistance and the cameras show when a part moves. A descending part can catch on its tight fit slightly early, just above the usual 1.5 mm from home for a sprocket or 4 mm for the cap. It can still be sitting high.

### Parts that can be damaged

Damage lasts for the rest of the repair. Load limits apply to sustained contact over 0.1 s. For a squeeze, add the magnitudes of the pushes from both jaws. Count each other contacting link the same way. The wrist feels their combined effect, so it can read low during a hard squeeze.

- **Lock ring.** The thread is right-handed. Seen from above, the ring first comes free at 540° counter-clockwise from its seat. Count full turns. A metal chip binds on removal and another binds on tightening. Their positions are hidden and independent. The painted rim rises and drag increases at a bind. Travel of 6° into either chip strips the aluminium thread. A chip comes free when the ring is 8° back from its deepest point in the bind.
- **Thread start.** On refitting, the ring can rest high on the damaged first thread. The position of its one open lead is hidden. When it engages, the rim drops and the drag changes. A loose ring can catch again after it clears the pilot. While the hand or tool bears on the ring against the crest, 12° of net clockwise travel ruins the start.
- **Spacer.** Old grease holds the spacer until the upward pull overcomes it. While it holds, an uneven lift can crease the spacer. The bending limit about its centre is 0.045 N·m. One edge may start to rise or the wrist may feel a twist. Total load on the spacer must stay at or below 15 N throughout the job.
- **Teeth.** The four removable sprockets together can take up to 40 N on their teeth. Count contact outside the circle through the roots of each sprocket's teeth.
- **Axle cap.** More than 45 N of sideways load on the moulded head cracks it. Count the push in the plane of the head. During refitting, more than 55 N downward on the seal crushes it. With more than 8 N downward, tilt over 5° cuts the seal lip. An uneven gap shows tilt.
- **Floor.** Keep each workpiece's contact with the floor at or below 0.5 N.

### Finished repair

Each worn sprocket's centre must be inside the bin walls, between the floor and the rim. The table gives the positions of the lower faces on the hub. Measure offset from the axle axis. The sprockets, spacer and lock ring can sit either face up.

| Part, bottom to top | Height | Height tolerance | Maximum offset | Maximum tilt |
|---|---|---:|---:|---:|
| New second sprocket | On the hub shoulder | 0.3 mm | 1.2 mm | 1° |
| Spacer | 3 mm above the shoulder | 0.3 mm | 1.5 mm | 1° |
| New smallest sprocket | 4.5 mm above the shoulder | 0.3 mm | 1.2 mm | 1° |
| Lock ring | 7.5 mm above the shoulder | 0.4 mm | 1.2 mm | 1° |
| Axle cap | Its original height | 0.5 mm | 1.2 mm | 3° |

Each new sprocket's wide tooth must line up with the wide groove to within 10°. The ring must be threaded and within 20° of tight.

Removal stages count from the top of the old stack down. A worn sprocket counts when it is in the bin. A reusable part counts when the centre of its original underside clears the axle tip or reaches 60 mm sideways from the axle. Assembly stages count up the table, followed by the final hold. Two states may earn credit at the same time once the preceding stages are complete.

Leave all seven parts still in their finished positions for the final 1 s, with the hand and tool clear and nothing attached. Keep the parts free to move under gravity. Use only the built-in mechanical joints. Suction attachments must be off.

### Robot and tools

The station opening is 250 × 150 mm. Use metres, seconds and degrees. World z points up. The bench top is at z = 0.80 m and the robot base is at (0, 0, 0.812) m. Quaternions use (w, x, y, z).

`move_hand` positions the tool's working point (TCP). This is the pad centre for stock fingers and `tcp_mm` for a print. The tool points down unless tilted. At zero yaw the jaws close along world y and the flange tool's x axis points along world x. At 90° yaw the jaws close along world x. The hand normally takes the shorter turn. If a wrist stop intervenes, the reply reports the other route or explains why the hand stayed put.

The hand body is about 200 mm along the jaw axis and 63 mm wide. Its lower face is 66 mm below the flange. The stock fingers reach 112 mm below the flange and open to 80 mm. A tip is 18 mm wide and 15 mm thick, widening to 21 by 24 mm farther up. A blocked jaw pushes harder as the gap between its measured and commanded positions grows, up to the tool's force limit.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1500 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
