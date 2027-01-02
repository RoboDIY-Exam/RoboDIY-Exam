# Cleave a silicon coupon

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Expose the blistered via by cleaving its street. Save both pieces.

**Unpack.** A rail hides three vias. Lip height and cover clearance vary by nest. You can feel the lip’s gold end. A white lamp in the nest side view lights just below lip height. It clears when the coupon lowers or leaves. A snag can break a live seal.

Withdraw 22 mm toward −y, measured at the coupon’s centre. Keep every section face up. Excess lift under the cover spoils the coupon. Face up means patterned side up, within 5° of level. Release the whole coupon face up inside the scribing bed. On bed and trays, seat every section within 0.6 mm of resting height.

**Scribe.** The raised dark ring marks the blister. Gold edge marks identify its street. Keep the cut within 0.6 mm of its centreline. The captive diamond can slip sideways and scratch during a straight-down touch, before the green lamp lights. At scratch pressure, more than 0.025 mm of travel outside the lane spoils the face. At higher pressure, that much slip can flake even an on-lane cut.

The scratch, cutting and flaking loads vary by specimen. The white bed lamp comes on before scratching is possible. At the bite, resistance drops and green lights until lift-off. A cam changes resistance along the stroke. The wrist feels both point and slide. Amber latches above the cutting band, before flaking pressure. Above 7 N even a stationary point chips silicon.

With the coupon face up and supported inside the bed, start between 0.15 mm outside the −y edge and 0.6 mm inside. Draw inward at least 3 mm in one stroke at up to 18 mm/s. Leaving the cutting band or backing up more than 0.1 mm interrupts the stroke. An incomplete starter can be retraced from the edge. Before transfer, expose the bright line on the bed with the coupon released, hand and tool clear, and point at least 2 mm above the bed.

**Cleave.** Gold sights and a touchable front index show the rib’s hidden lateral setting. At fracture the coupon must bear on the rib. The section next to the cut on the triangle side must face up. Both street ends must be within 1.2 mm of the rib axis and within 24 mm of its midpoint along the rib. An off-axis break ruins the edge. Only the blister street may open. Its breaking moment in tension is 0.020–0.030 N·m with a full starter, 0.070 N·m on unscored silicon. Within 2 s of the gap opening, reduce total hand and tool load on the pieces below 0.5 N.

**Sort.** Seat both pieces face up, wholly inside their rims. The triangle goes in the gold analysis tray, its mate in the blue archive tray. Each insert has its own hidden height and slope along x. Pale lines show the seat in side and depth views. Contact registers at the wrist. For the final second leave both pieces released, vacuum off, hand and tool clear. Keep each piece below 0.01 m/s and 0.1 rad/s.

**Handling limits.** Damage is permanent. Loads and opening moments count over 0.1 s. A snag on the bed can break the suction before a guarded slide stops. Add the net pushes at the contacts involved, including both jaws in a squeeze.

- Edges chip above 1.5 N combined against nest walls, lip or cover, bed guides, ways or posts, breaker shields or shoulders, or tray rims. Total floor contact must stay below 0.5 N.
- Green lines bound the solid web, 2.35 mm either side of the via row. Hand and tool loads above 1.8 N outside the web crack the caps, even at the polished ends. Count the whole push from downward-bearing contacts, including side load. For a contact across a green line, count the share outside. The diamond has its own load limits.
- When a section lands on any support, its centre may drop at most 2 mm in the preceding 1/15 s. On a hard tray insert, either lower corner of a fresh fracture face may close its gap by at most 0.75 mm in that same time. Rocking on the insert and falls after release count.

Keep all parts under gravity. Move them by physical contact only. Leave both unbroken streets and the equipment joints intact. Positions are in metres, z up.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
