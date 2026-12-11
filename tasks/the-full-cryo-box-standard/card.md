# The full cryo box

| Field | Value |
|---|---|
| Setting / robot | Lab: molecular-biology lab bench; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 wide jaws `box_jaws`); 1 tool change |
| Hidden property | which of the three cryo boxes holds the samples (0.50–0.62 kg; the empty ones 0.13–0.16 kg) |
| Author | Yunbei Zhang |

## 1. Scenario
The molecular-biology lab of the one-arm lab tasks (epoxy bench top z = 0.80, the robot on a riser plate at the
origin, its tool station at (−0.02, −0.60)). Three cardboard cryo boxes (free rigid bodies, 133 × 133 × 52 mm, μ 0.45:
a box collider for the box and one for the lid, 139 × 139 mm, 3 mm over the box all round, its skirt 8 mm deep; the
lids ribbed: not sealable) stand in a row along y at x = 0.44 ± 10 mm, 40 mm apart, the
first at y = −0.205 ± 10 mm, each turned up to ± 4°. One holds its samples (0.50–0.62 kg, its centre of mass 40 % up),
the other two are empty (0.13–0.16 kg, 55 % up); which one is hidden. A dry-ice shipper (static: a floor 20 mm thick
and four walls 30 mm thick, 220 × 220 × 110 mm outside, inside 160 × 160 mm) at (0.40, 0.36) ± 10 mm; its lid leaning
beside it and the dry ice are visual. No declared mechanisms.

## 2. Goal sentence
"Of the three cryo boxes, put the one that holds the samples into the dry-ice shipper."

## 3. Design intent
A daily scene in a lab: unlabelled boxes, one of which matters. Nothing visible tells them apart; the robot has to
handle each one and feel its weight with the wrist sensor, then ship the right one. The boxes are wider than the
stock fingers open and offer no edge or handle, so the robot needs wide jaws; the empty boxes are light and must not
be knocked over while the others are handled.

## 4. Why the stock gripper fails
The boxes are 133 mm across whichever way they are taken (their lids 139 mm): the stock fingers open to 80 mm, and the
ribbed lids do not seal for a suction cup. `controls/stock_only.py` (fingers open 80 mm over the middle box, down
guarded at 3 N: they stop on its lid; then the closed tips push it 100 mm toward the shipper): no box gets into the
shipper. Jaws that open only to 128 mm (`controls/wrong_tool.py`, `narrow_jaws`) stop on the first box's lid.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `box_jaws` (PA12
finger pair: L-shaped fingers whose 4 mm blades, 40 mm wide and reaching z 100 (the hand stays above the shipper's
walls), stand 36 mm outside the stock gripping planes, so the faces open to 152 mm, and end in lips 2.5 mm deep that
go under a box's lid: the box hangs on them, and the wrist feels its whole weight; TCP (0, 0, 100) = between the lips'
lower edges). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `full_box_in_shipper` | the full box's middle within 15 mm of the shipper's middle (x and y), underside within 5 mm of its floor, tilt < 10°, in the last row |
| `others_on_the_bench` | the two empty boxes on the bench (underside within 5 mm), outside the shipper, tilt < 10°, in the last row |
| `nothing_tipped_over` | no box ever tilted more than 45° |
| `released_and_still_1s` | all this for the last ≥ 1 s, no robot/tool contact with a box, the boxes still |
| `nothing_dropped` | no box–floor contact > 0.5 N |
| `physics_integrity` | the boxes dynamic with gravity at the end |

## 8. Stages
A box lifted (10 mm) → the full box in the shipper → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(86000 + seed)`): where the row of boxes stands (± 10 mm), each box's place (± 6 mm in
x, ± 4 mm in y) and turn (± 4°), the shipper's place (± 10 mm); hidden: which box is full and the boxes' masses.

## 10. Assets and licences
The cryo boxes and the shipper are authored by the scene (this repository, CC-BY-4.0); the lab room and the station
are those of the one-arm lab tasks (SimReady stool and bin from the image; Poly Haven HDRI, CC0). The Franka Panda arm
is the robot of the platform.

## 11. Risks
The weights are told apart by the wrist sensor (noise 0.3 N; the full box weighs about 3.5–4.6 N more than an empty
one). The sensor sums the contact forces' normal parts: a box held only by squeezing (friction) reads little; held
under its lid it reads its weight. The reference program falls back to the privileged contact log (each box's weight
on the bench) where its runner has no wrist sensor (the development runner); the gate's runs read the wrist.
