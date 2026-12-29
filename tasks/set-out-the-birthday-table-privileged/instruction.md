# Birthday table: cake, candle, wine and muffins

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set out the birthday table. Put the clear cake cover on the blue mat and the steel baking ring in the sink tray. Stand the birthday candle in the sugar flower on the cake. Put the wine cork on the white saucer and draw the hot muffin tray out onto the oven door. Work in any order the parts allow.

### At the counter

The cake board locks the cover with a sliding plate over two acrylic ears. Both ears must be clear for the cover to come free. Windows in the board show where the plate overlaps the ears. The orange eye on the plate has some free travel and a stop you can feel. Its release direction, slack and release position vary. The top of the cover has a paper sticker.

The cake stands just above the steel ring. Raised shoes stiffen two patches of its thin wall. Their orientation varies. The ring sticks to the cream. You can feel the cream stretch and give as the ring lifts. Its hold varies.

The greeting card shows the birthday colour. One candle in the violet box matches it. Its flat foot and the opening between the flower’s sugar lips have visible edges. Their directions vary independently. A candle resting on the lips stands high in the flower.

The wine bottle stands loose. The cork sits flush with its lip. The flats on the dry head are visible at the neck and their direction varies. A hidden fault crosses the cork. While the cork is seated, you can feel resistance to an outward pull along the bottle. The hold varies.

The oven rack is solid between its wires. The open door lies just below it. The muffin tray has three openings at the front. A worn foil crimp joins the pan to a steel carrier. The folds and the steel strip vary in depth and position. Their edges can be seen or felt. Grease adds drag as the tray slides, up to a limit that varies. The guide ends when the back of the tray clears the oven.

The tool station stays in place. The table settings, sticker, candle colour and position, and tray starting depth vary. The cameras and contact forces show how the parts fit. The hidden loads are not reported.

### Handling limits

Damage is permanent, even if the part reaches its place. Load ratings apply over 0.1 s. Add the loads from both jaws and any other robot or tool bodies pressing on the part. A steady pull can cause damage before a part leaves its seat. Where a part has a strain marking, its colour appears at 55% of the relevant rating. It lasts three seconds after relief. The orange mark on foil stays. A move can pass both the warning and the damage point before the next picture.

Where contact is forbidden, even a brief touch fails the job. A touch counts from 0.5 N between two bodies, or from 0.07 N for the birthday candle or cork. These cutoffs also apply to drops and the final hold.

- **Carrier.** More than 6 N upward against the plate, counting both ears together, cracks an ear. More than 10 N against the eye in either direction along its travel cracks the eye.
- **Cake and ring.** Keep direct pressure from the robot and tool on the cake and holder together at or below 10 N. The ring creases at a load above its individual rating of 38.5–71.5 N. Side pressure on bare sheet can buckle it sooner, above 22.4–41.6 N. The rim turns amber under either strain.
- **Candle and flower.** The wax fractures above 5.25–9.75 N, depending on the candle. Its tip and bands turn amber. The white flower band turns rose under downward pressure on the lips. Above their individual limit of 0.63–1.17 N they chip. Pressure through the candle counts too.
- **Cork.** A downward push above 12 N along the cork crushes its head. More than 4 N of tension across the fault splits it. The wrist senses the overall load. A turquoise ring around the stamp on top shows local fault strain in the neck camera.
- **Hot tray.** Only a printed tool may touch it. Keep the total push or pull on the tray at or below 30 N. Outward load on the pan strains the crimp. The steel strip, its end and its guides are exempt. Above the crimp’s individual limit of 2.1–3.9 N the foil tears. An orange line shows strain on the front seam. The wrist guard feels the tool as a whole and can miss local foil load. Keep the robot and tool clear of the oven shell and rack. The open door may be touched.
- **Drops and spills.** Keep the cover, ring, birthday candle, cork and muffin tray off the counter and floor. Keep the bottle off the floor. Tilting the bottle past 30° spills the wine.

### Where to leave everything

Progress is reported in the order below. A placement still counts if you made it earlier and the part is there when its turn comes.

- **Cover.** Stand it on the blue mat. The centre of its lower rim must be within 14 mm of the mat centre and within 1.5 mm of the surface. Allow at most 2° of tilt.
- **Ring.** Either way up is fine. Leave the centre of the lower rim within 20 mm of the sink tray centre along each horizontal axis and within 5 mm of its floor. Allow at most 5° of tilt from level.
- **Candle.** Stand the matching candle in the flower, with the centre of its foot within 3 mm of the socket axis and within 3 mm of its floor. Allow at most 10° of tilt.
- **Cork.** Leave its middle within 50 mm of the saucer centre horizontally, from 2 mm below to 30 mm above its floor. Leave the bottle within 10° of upright.
- **Muffin tray.** Leave it resting on the open door. Both rear corners must be at least 5 mm beyond the oven front. Neither front corner may project past the outer end of the door. The centre of its underside must be within 3 mm of the door surface. Allow at most 5° of tilt.

For the last 1 s, keep all five deliveries in place with the robot and tool clear of them, the bottle and the carrier slide. Release the vacuum. Each of these seven parts must stay within 2 mm of where it started that second. Leave all seven free to move under gravity with only their built-in mechanisms.

### Robot conventions

Distances are in metres, time in seconds and angles in degrees. World z points up, x forward from the base and y to its left. The counter top is at z = 0.80 and the robot base is at (0, 0, 0.812). Quaternions are (w, x, y, z).

`move_hand` positions the tool centre point (TCP). On the stock fingers this is between the pads. On a print it is the design's `tcp_mm`. The tool points down at zero tilt. At zero yaw the jaws close along world y. At 90° they close along world x. At yaw ψ the tool x axis points along (cos ψ, sin ψ, 0) and a flange tool's y axis along (sin ψ, −cos ψ, 0). Tilt turns about the jaw axis. The hand turns the shorter way to the requested yaw if the wrist permits it. Check the reply for a change of route or a refused move.

The stock fingers open to 80 mm. The tips are 18 mm wide and 15 mm thick, and reach 112 mm below the wrist flange. The hand is about 200 mm long along the jaws and 63 mm wide. Its lower face is 66 mm below the flange. A blocked jaw keeps pushing toward the opening you command.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
