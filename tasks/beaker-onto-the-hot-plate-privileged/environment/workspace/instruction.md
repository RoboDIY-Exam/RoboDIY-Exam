# Beaker onto the hot plate

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set up a heated stir. Work in the order below. Each earlier part must be in place when the next one is fitted. If a part was fitted early, it must be refitted at its turn.

1. **Cover.** A film holds the metal cover flush with the plate rim. Park it on the green mat. Centre it within 9 mm. Its underside must be within 2 mm of the mat surface and within 3° of level.
2. **Stir bar.** A magnet holds the white bar in a narrow tube. The storage depth is hidden. Contact can be felt at the wrist. Leave the whole bar inside the beaker, below the rim.
3. **Beaker.** The filled steel beaker has a hidden mass of 1.6–2.2 kg. Its weight can be felt at the wrist. Tilting it more than 10° from vertical spills the liquid. Seat its base within 1.5 mm of the ring centre and within 2 mm of the ceramic surface. It must stand within 3° of vertical. Point its rim notch toward the probe stand within 6°. The ceramic cracks if the total downward load on the top and ring exceeds the filled beaker’s weight plus 30 N.
4. **Lid.** Two spring toes on the carrier overlap opposite edges of the glass. The release direction is hidden and varies among four quarter-turn settings. The raised index on the closed end can be seen or felt from above. The open end is opposite it. Keep the lid level until both edges clear. More than 3 N total upward load from the glass on the toes chips the rim permanently. A yellow stripe on the carrier warns of edge strain. Seat the glass lid within 2 mm of the rim centre and within 1.5 mm of rim height. Align its axis with the beaker within 2° and its tongue with the notch within 3°. A push or squeeze above 15 N breaks the glass.
5. **Probe.** A clip holds the glass probe in its stand. The clip, film and magnet have hidden holding forces felt at release. Fit the probe through the lid hole. Its collar must lie within 1 mm of the lid surface and within 1.5 mm of the hole centre. Align its axis with the lid within 3°. The probe breaks above 6 N sideways or 12 N downward. Its thin glass envelope also cracks above 1.5 N of diametral squeeze between the jaws, counting their combined force across the probe. The reinforced shoulder takes load from below. A yellow band on the stand warns of probe strain, including a squeeze that cancels at the wrist.
6. **Heat.** The spring-loaded selector has a hidden working direction, spring resistance and two hidden track openings. The index, face height and wrist torque show how it responds. Engage the lower track with the five parts in place. Leave the index within 6° of the red mark and the released face within 0.5 mm of its starting height. The amber lamp lights when heat is on.

The selector shelf dishes above 17 N downward. A yellow stripe warns of shelf pressure. The pin bends above 32 N sideways. A yellow spot warns of pin strain. The selector body breaks above 35 N.

Load ratings use the median net contact force over 0.1 s. Contact with fixtures counts. Both jaws count in a squeeze, even if the wrist feels little force. The warnings come on at 55% of the rating. A guarded move stops if a local load reaches that level and exceeds your guard setting. At a selector load stop the arm backs off. The stripe and spot stay visible briefly after a warning. The jaws keep their grip. A missed engagement can be retried. A spill or break disables heat for the rest of the job.

For the final second, leave the whole assembly in place with the lamp lit and suction released. Total hand and tool contact on each part must stay below 0.5 N. Each part must stay within 1 mm of its position at the start of that second. Move the parts only with the robot. All six must remain free under gravity, apart from the built-in mechanisms.

Part positions and orientations vary. The arm starts with stock fingers. The orange-striped tool station has a 250 × 150 mm opening.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is
  fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening (for a
  printed pair, the distance between the finger carriages, 0 to 80 mm), and closed on something wider than the
  commanded opening they push with a force that grows with the difference, up to the tool's force limit; stopped by
  something while opening, they push outward the same way.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
