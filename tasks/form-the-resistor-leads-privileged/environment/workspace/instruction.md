# Form the leads of a resistor

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Form, gauge and seat both ceramic resistors on their numbered footprints before soldering.

Match the numbers on the white bodies in the blue tray to the open nests, steel gauges and green card.
The card stays on its rails. Gold surrounds the holes. The white blocks between them are stand-offs.
Fixture positions, body lengths and hole spacings vary.

Both arms face +x. The left arm is on the +y side. Select one with `use_arm("left")` or `use_arm("right")`.
The other holds its last command. The arms share the print allowance. Positions are in metres, z is up and
positive yaw is counterclockwise in degrees. The leads start along x. West is −x and east is +x.

### Protect the parts

Each lead has its own hidden springback. The profile cameras show the legs against vertical marks as
pressure comes off. The wire can also flex where it leaves the case. The wrist feels the whole tool,
so a light reading can hide a large local load.

- A moment above **0.018 N·m** at any end seal cracks the cement. Side loads and twisting count too.
  The body may rock or the wire turn at the cap. A trapped lead can stay loaded even at rest.
- More than **12 N** down on either ceramic land breaks it. All leads pressing on the same half of
  that footprint count together. A missed hole can make one end of the body lag.

All load limits, including the gauge limit, apply over **0.1 s**. Two brief peaks above a limit within
that time can be enough, also while a grip opens. Damage fails the job permanently even if nothing
looks broken.

The `loads` camera shows a row for each resistor. White frames mark seals and gold frames mark lands,
west then east. Amber lights at **55%** of the rating and stays on for two seconds after the load drops.
Red stays on after damage.

Each time a load rises to amber, the active arm pauses, even if the other hand holds the part.
This cancels the rest of a `move_hand`, `move_joints`, `set_jaws` or `wait` request, including a
replanned move. The reply says `stopped_by="load_warning"` and names the site. You can command either
arm next. The warning resets once the load drops below amber, even while the lamp is still lit.
The pause does not release the load. An impact or continued pressure can still break the part.

### Work order

Complete the gauge check for number 1, including withdrawal, before nesting number 2.

1. Rest each straight blank in its own nest. The first bend on each side must be within 3° of straight.
   Leave at least 2 mm of straight wire outside each seal.
2. Support each root as the first bend takes its permanent set. Keep the body centre within 2 mm of
   the nest centre in three dimensions as each bend sets and when you take the pressure off.
   With both leads clear of contact, both ends must point at least 60° below horizontal relative to the body.
3. Both tips must start above the matching gauge. Together they must reach at least 4 mm below the
   chamfers with the body level within 3°. From first contact until they fit, keep the total downward
   force from both leads below 2 N. The tip centres must be within 0.7 mm across the slots and
   3.9 mm along them, measured from the slot centres.
4. Withdraw both tips above the gauge. With the leads clear of contact, each tip must line up with
   its hole to within 0.7 mm in each horizontal direction, measured relative to the body. The permanent
   angles at withdrawal and at the finish must match the successful gauge fit within 0.1° at each bend.
   You can repeat a failed check. An earlier pass still counts if the bends are unchanged.

### Final fit

Each tip must project at least 3 mm below the card and lie within 0.7 mm of its hole centre in each
horizontal direction. At each end of the case, the underside on the centreline 1.5 mm in from the seal
must be over its stand-off and within 0.6 mm of the top.

For the final 1 s both parts must stay seated and still, clear of both robots and their tools.
Keep the resistors off the floor throughout. Gravity stays on. Only the built-in wire joints are allowed.
No suction attachment may remain at the end.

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

- At most 2 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
