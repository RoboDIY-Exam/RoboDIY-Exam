# Desktop PC upgrade: side panel, graphics card and SSD

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Install the SSD and the green-striped graphics card. Leave the red-striped card in the red tray and close the case.

The PC lies on its side. Only its metal panel holds vacuum, and the paper label can leak. Yellow tape marks its place on the mat. The old card covers the SSD socket. The SSD is in the open tray. The replacement stands on the blue carrier. Positions, cam headings and the label vary. Cam hands, release angles, friction and spring forces are hidden. The marks move, the parts click and the wrist feels resistance.

### Service order

Complete each operation before the next. An early click can leave the assembly permanently out of order.

1. Open the two cams. Both followers must be clear at the same time. Each releases between 50° and 100° from home. Its yellow index snaps ahead as the follower clears. The head resists at either end of its travel.
2. Leave the panel on the mat with suction detached. Park its centre within 15 mm of the mark and within 1 mm of resting height. Keep tilt within 1° here and when the panel goes back on the case.
3. Release the old card’s keeper. The pale carriage runs under a slotted bezel. The cooler scale marks identical stations on the concealed keeper strip. Blind pockets bottom shallow. One opening yields farther. The first detent can hold the carriage down while the card is still captive. Below the lip, one side gives against a spring and the other binds. The opening and the yielding side vary independently. Check the orange tongue flag against the green release mark. A captive cross-pin resists lifting. An intact carriage can back out.
4. Release the old card in the red tray. Its connector binds at about 8° of tilt. The whole shroud must be inside the rim from above, supported by the tray. Its lowest edge must be below the rim and no more than 1 mm below the floor of the tray.
5. Engage the SSD’s gold edge between the socket guides. At rest, its nose should be within 2 mm of the seat, including after clipping. The board must slope up from the nose at 20–25°, with yaw and roll each within 3° of square. An engaged board stays inclined when released. A loose board can be picked up again. Whenever the robot touches the SSD, keep the wrist within 3° of vertically down.
6. Catch the tail under the clip. A loose tail springs back up. The clipped board must lie within 1.5° of flat.
7. Seat and latch the replacement card. Keep it within 2 mm of the seat on each horizontal axis and within 2° in tilt and yaw. The slot spring resists, then the card clicks home within 0.5 mm of seated height. Its final height must be within 1 mm of the seat. The button must return to within 0.8 mm of its raised height.
8. Secure the panel in its recess. Its centre must be within 2 mm horizontally and 0.8 mm vertically of its seat. Allow 2° of yaw error, with either end forward. With the replacement latched and the panel seated, turn each cam from outside to inside 12° of home.

### Loads and damage

Loads count throughout service. Each reading reflects a short interval. High load counts when it predominates over any 0.1 s, even if the hand has come to rest. A brief knock can drop out. Use the net push at each contact. Add the loads on opposite jaws, even when little shows at the wrist.

- **Cam drives.** More than 1.6 N·m about either cam’s vertical axis shears its drive dog. The turning load from the arm, hand and tool counts in either direction. A dark line appears and the head spins free. The panel needs both drives to release and lock. On this bench, a guarded `move_hand` (`--stop N` or `stop_on_contact_N`) also has a 1.0 N·m torque stop on either cam. The arm unloads and reports the measured torque, which can overshoot the setting. An unguarded turn can shear the dog between wrist readings.
- **Release carriage.** An axial overload buckles the stem. A sideways overload splits the guide. Strength varies between cases. The wrist feels travel stop. Two amber indicators above the bezel warn well before failure and stay lit briefly after unloading. The indicator nearer the case centre monitors the stem. The other monitors the guide. Either stays red after fracture and retention fails permanently.
- **Card slot.** Until the old card rises 11 mm clear, a crooked pull can peel the end contacts. The stripe shows end-to-end tilt. While the robot bears on the card above 2.5° of end-to-end tilt, a rise of more than 0.30 mm from its lowest tilted height causes damage. Pauses still count. Peeled contacts prevent latching.
- **SSD.** A raised brass shoe marks the hidden standoff. Its backing extends 6 mm fore and aft. Once the nose engages, pressing outside that strip within 10° of flat can crack a solder joint above 2.4 N. After the click the shoe’s bonded insert takes the load. Count the whole push into the upper face within 45° of perpendicular. A dark seam marks either fracture.
- **Replacement card.** Excess vertical load cracks its edge carrier, including after the latch clicks. A dark line appears across the green stripe. Add vertical push or pull at the contacts, including friction. Count the smaller of that load and total wrist force.
- **Strain flags.** Two blue windows on the cooler beside the slot turn white well before damage. The window nearer the SSD socket monitors its clipped insert. The next monitors the replacement carrier. Their strengths vary independently. A white warning does no harm. It stays visible under load and for two seconds after the load eases. Both windows are visible from above.
- **Fan shrouds.** Three identical spring tabs show where metal backs each housing. On the old card the tab over its brace stops almost immediately. The others dip. The replacement has a folded bracket. One tab stops on its high roof lug. Another dips, then meets a firm lower flange which backs the side walls. The third springs freely. The wrist feels the stop and the tab travel shows which surface it met. The locations vary. More than 14 N of inward push outside 13 mm fore and aft of the side-wall backing splits either housing. Count the whole push within 45° of the transverse axis, summed over both sides.

Damage is permanent. Vertical push or pull is limited to 30 N on the SSD and button and 80 N on the case, slot, SSD socket and adjacent coolers. The case includes the rim, ledge, cam posts and motherboard. The slot includes its rests, the socket includes the guides, lip, standoff and clip, and the coolers include the button guide. Count the full vertical load on the SSD. For the button and fixed fittings use the smaller of the vertical load and total wrist force.

### Finish

Keep all five moving parts off the floor. Floor contact above 0.02 N fails. The tray must support more than that load for the old card to count as parked. For the SSD wrist rule and for release, a push above 0.005 N from the arm, hand or tool counts as touch. Release means suction detached and contact clear.

For the final second, keep the old card parked, SSD clipped, replacement latched, button raised and panel secured, all at their finished poses. All five parts must stay released. Keep their speeds within 0.01 m/s and their angular speeds within 0.20 rad/s. They remain under gravity, held by contact, suction or the PC’s own mechanisms.

World coordinates are in metres, with z up. Positive yaw is counter-clockwise from above. A card’s pose is at the centre of its footprint at connector-tip height. The SSD pose is at the middle of the gold edge, with local +y toward the tail. Forces are in newtons and angles in degrees.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1350 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
