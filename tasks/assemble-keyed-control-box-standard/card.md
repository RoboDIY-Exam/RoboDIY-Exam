# Assemble a control box

| Field | Value |
|---|---|
| Setting / robot | Electronics: control-box assembly cell in a warehouse bay, ESD workbench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×2 (vacuum cup `cup`, slim finger pair `slim`); 3 tool changes, with a change-back |
| Hidden property | label spot on the plate (plate-local, 60 × 25 mm label); key rib side (+y or −y wall) |
| Author | Yunbei Zhang |

## 1. Scenario
An aluminium-profile ESD workbench (mat top z = 0.78; the robot on an 8 mm riser plate) carries a light-grey steel
enclosure (260 × 380 × 100 mm, long axis along world y, 4 mm walls) at (0.50, 0.00) ± 15 / 8 mm. Inside: four standoffs
(20 mm, Ø 4 × 8 mm pins) for a mounting plate, and a power supply and a contactor (91–95 mm tall) with a 30 mm slot
between them; at the slot bottom a green keyed socket (cavity 24.8 × 12.8 × 9–11 mm, 1.2 mm mouth chamfer, a 2.0 ×
1.6 mm key rib on one long wall, from the cavity floor to 2 mm below the mouth). The galvanised mounting plate (175 ×
200 × 1.5 mm ± 4 / 4 / 0.3 mm, 4 × Ø 6.5 mm holes, about 0.41 kg) carries a 60 × 25 mm paper label (a 0.3 mm collider
named `LabelCol`). The green terminal plug (24 × 12 × 22 mm, 15 g) has a 4.4 × 1.9 mm key groove down its local +y face
and a ribbed top. The die-cast lid (1.6–1.9 kg) has fins, a 22 × 60 × 26 mm bar handle and a 15 mm locating skirt
(1.5 mm side play).
At the start the plate (0.40, −0.36) ± 25 / 20 mm, yaw ± 10°, the plug (0.20, −0.38) ± 25 / 20 mm, yaw ± 25°, and the
lid (0.40, 0.43) ± 15 / 10 mm, yaw ± 5°, lie on the bench.
The tool station (assumed tool-change and print service, a pedestal box) stands at (−0.02, −0.60). The bay around the
cell (concrete floor, shelving, totes, drums, a parts rack) is visual only.

**Declared mechanisms:** none besides the platform's vacuum (a suction joint created only after the measured seal check;
the paper label is not sealable). The parts move only by contact.

## 2. Goal sentence
"Assemble the control box: put the steel mounting plate onto the 4 standoff pins, plug the green terminal connector into its socket between the power supply and the contactor, then close the enclosure with the lid."

## 3. Design intent
Long-horizon tool sequencing (suction, slim fingers, back to stock) on an assembly task. Two properties are found only by
contact: where a vacuum cup can seal (on the plate: the seal check reports the paper label) and which way round the keyed plug goes (a shallow stop on the rib). The cup also has to work inside the box,
between its walls and the tall components.

## 4. Why the stock gripper fails (measured)
The plates are 1.5 mm thick and flush (on the mat): the parallel jaws close horizontally
and cannot pinch a horizontal sheet larger than their 80 mm stroke; closed fingertips on a plate lift nothing (+0.00 mm).
The 26 mm stock fingers and the palm meet the tops of the power supply and the contactor before the plug reaches the
socket. The lid is the stage where the stock fingers are the right tool (the change-back). `controls/stock_only.py`
(edge pinches on the plate, a top grasp of the plug and an insertion attempt) fails.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (a failed attempt on the plate) → D:cup (plate on) → D:slim (plug) → T00 (lid on): three tool
changes, two prints. Recovery: a cup spot that does not seal is tried at the next spot; a plug that stops on the key rib
is lifted, turned 180° and inserted again. Wrong designs: a cup larger than the label-free patches or one whose hand
body hits the rim or the power supply inside the box; fingers too thick or too short for the slot.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `plate_on_pins` | every pin within 1.5 mm of a hole centre, seated height ± 1 mm, tilt < 3° |
| `plug_inserted` | lowest corner ≥ 8 mm below the socket mouth, centre ≤ 1 mm from the socket axis, tilt < 3° (a plug on the rib is ~2 mm in) |
| `lid_seated` | height ± 2 mm, centre < 3 mm, yaw < 3° (mod 180°) |
| `released` | no robot/tool contact with a part, no vacuum hold, in the last row |
| `still` | every part: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `no_part_dropped` | no part–floor contact above 0.5 N; no part more than 50 mm below the worktop |
| `physics_integrity` | parts dynamic with gravity; the only joints on a part are the platform's suction joints, all disabled at the end |

## 8. Stages
1. `plate on the pins`: the `plate_on_pins` condition.
2. `plug in the socket`: the `plug_inserted` condition.
3. `lid closed`: the `lid_seated` condition.
4. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 3000 + seed, drawn in a fixed order): enclosure centre (0.50, 0.00) ± 15 / 8 mm; plate size
± 4 / 4 mm and thickness 1.5 ± 0.3 mm; component height 91–95 mm; socket position along the slot ± 20 mm and cavity depth
10 ± 1 mm; plate, plug and lid start positions and yaws; part friction and lid mass; the key rib side (hidden); the label spot (± 30 mm along the plate's local x, ± 45 mm along y; hidden).
Public seed 11; the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (bench, enclosure, standoffs, components, socket, plates, plug, lid, monitor, parts rack, bay walls)
authored in `scene.py`. From the platform image: ambientCG Metal009 (CC0, plates and standoffs); Poly Haven
`concrete_floor_worn_001` and `empty_warehouse_01` HDRI (CC0); the platform's procedural `wall_paint.png`; the RoboDojo
Franka (Apache-2.0); NVIDIA SimReady props `industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03` (visual only;
NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The label spot and the rib side are drawn from the seed's rng. The NVIDIA Simple Warehouse
  hall is replaced by a visual-only bay built from the platform's mirrored assets.
- The 180° plug turn is stepped (≤ 60°) toward the side where joint 7 has room: a single 180° move drove joint 7 into its
  limit on one scene and the swinging arm dropped the plug.
- After each tool change the hand leaves the station horizontally before descending: a diagonal descent dragged the 120 mm
  slim fingers over the station wall.
