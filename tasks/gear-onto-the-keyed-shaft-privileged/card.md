# Slide the gear onto the keyed shaft

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU wide jaws `gearjaw`); 1 tool change |
| Hidden property | which way the shaft's key faces (0–360°) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (the bay and the fitter's bench of the bushing task: concrete floor, a block wall,
steel shelving, a rack of spare gearboxes; bench top z = 0.80, x −0.34…0.80, y −0.50…0.72). A cast-iron bearing block
(120 × 90 × 60 mm, static) stands at (0.50, 0.06) ± 20 / 30 mm, turned ± 15°. On it a shoulder (40 mm across, 5 mm
high) and a steel shaft (25 mm across, 32 mm above the shoulder, its top chamfered 2 mm); a key (6 mm wide, 4 mm proud)
runs up the shaft from the shoulder to 3 mm below its top, facing a hidden angle. A steel spur gear (40 teeth, 96 mm
across the tips, 12 mm thick, 0.55 kg, μ 0.5) lies flat on the bench at (0.40, −0.22) ± 20 / 30 mm, turned 0–180°; its
bore (27.2 mm, 1.1 mm clear of the shaft) has two keyways 180° apart (36° sectors, 3.9 mm deep). Tool station at
(−0.02, −0.60). No declared mechanism: shaft, key and gear are plain colliders (the gear: 40 convex sectors around its
bore, none at the keyways, out to its tooth tips, and the keyways' bottoms).

## 2. Goal sentence
"Slide the spur gear onto the keyed shaft of the gearbox, all the way down to the shaft's shoulder."

## 3. Design intent
A part too wide to grip, mated by touch: the tool must open wider than the stock fingers (96 mm), hold the gear firmly
enough to turn it with the wrist, and stay clear of the shoulder; the key's angle is found by resting the gear on the
key and turning it until a keyway drops over the key.

## 4. Why the stock gripper fails
The stock fingers open 80 mm: lowered over the 96 mm gear they land on its face and close on nothing
(`controls/stock_only.py`); closed, the fingertips (18 × 26 mm) do not fit its 27.2 mm bore. Jaws whose faces stand
only 4 mm outward (`controls/wrong_tool.py`, `gearjaw_narrow`) open 88 mm and fail the same way.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `gearjaw` (TPU95A
finger pair: a bridge reaching 20 mm outward and a 20 × 6 mm jaw whose face stands 14 mm outward of the carriage plane,
with two 4 mm ribs 1.5 mm proud at its edges: the ribs open 25–105 mm apart and hold the gear at four points, so a
knock on the key does not tilt it in the jaws (one rib-less face per jaw let it tilt 3°, and the tilted bore bound on
the shaft); the jaws end 4 mm below the TCP, so their tips stay 2 mm above the bench and the shoulder; 58 N per
jaw). One tool change, one print. Other ways: a suction cup on the gear's face (its
annulus is 31 mm wide). Wrong designs: anything that opens less than 96 mm, jaws that reach below the gear's underside
(they hit the bench or the shoulder).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `home` | the gear's underside within 1.5 mm of the shoulder's top, its centre within 1.5 mm of the shaft's axis, its axis within 3° of vertical |
| `released` | no robot/tool contact with it (> 5 mN) in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no gear–floor contact > 0.5 N |
| `physics_integrity` | the gear dynamic with gravity at the end; no joint on it |

## 8. Stages
Gear on the shaft (its bore around the shaft, at least 3 mm down) → gear home on the shoulder → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(28000 + seed)`): the block's place (± 20 / 30 mm) and yaw (± 15°), the gear's place
(± 20 / 30 mm) and yaw (0–180°). Hidden: the key's angle U(0, 360)°.

## 10. Assets and licences
The bench, the bearing block, the shaft, the key and the gear are authored by the scene (this repository, CC-BY-4.0);
the bay backdrop is that of the bushing task (SimReady shelving, totes and drums from the image); Poly Haven warehouse
HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The keyed fit is pure contact (1.1 mm radial clearance at the bore, about ± 5° of play for the key in a keyway); the
search relies on guarded probes reading the key's top through the held gear.
