# Circlip off the shaft

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `circlip_pliers`); 1 tool change |
| Hidden property | how hard the circlip's lugs spring back (20–35 N at the spread that frees the ring) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). The robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80).
A small gearbox housing (120 × 100 × 50 mm, bolted down) stands at (0.48, 0.06) ± 20 / 25 mm, turned ± 15°; on its top
a spur gear (Ø 64 × 14 mm) sits on a shaft Ø 20 mm, whose end stands 5 mm above the ring (all static). An external
retaining ring (spring steel, 1.2 mm thick, Ø 25.2 mm outside, μ 0.15: oily) lies flat on the gear's face in the
shaft's groove; its two lugs (5 × 5 mm, a 2 mm square hole each, the holes 6 mm apart, the lugs 1 mm apart) point
along a yaw U(−90°, 90°). A steel parts dish (Ø 110 mm inside, 22 mm deep, static) stands at (0.36, −0.20) ± 15 / 20 mm.
Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- the ring is a floating articulation (`/Mech/Circlip`): its C-shaped band the root link, each lug a link on a
  prismatic slide along the band's tangent at the gap (`SlideL`, `SlideR`: 0 to 1.5 mm away from the other lug) with a
  spring drive (preloaded 0.5 mm onto its stop; the hidden stiffness): spreading the ring is pushing the lugs apart;
- the groove is a breakable fixed joint world → band outside the articulation (`/Mech/RingLock`), unbreakable
  (10⁶ N) until both lugs have been spread 0.7 mm; the runtime hook then lowers its break force to 0.3 N for good: the
  spread ring lifts off.

## 2. Goal sentence
"Take the retaining ring off the gear's shaft and put it in the parts dish."

## 3. Design intent
Know the fastener: a circlip is not gripped, it is spread by its lugs. The tool must reach two 2 mm holes 6 mm apart
beside a shaft end that stands up 5 mm, push them apart with the jaws' opening stroke, and hold the spread ring while it
is carried; the spring-back force is found only by spreading.

## 4. Why the stock gripper fails
The ring is flat on the gear's face, 1.2 mm thick, with nothing under it. The 9 mm fingertips go neither into the 2 mm
lug holes nor between the lugs (1 mm apart). `controls/stock_only.py` pinches the ring from outside across the shaft
(both ways round) and pulls up: it stays in its groove and the pads slip; then it presses the closed fingertips onto
the lugs (20 N) and opens the jaws over them: friction on the oily lugs does not spread them. Pliers with pins too
thick for the holes (`controls/wrong_tool.py`, `circlip_pliers_fat`: 2.4 mm pins) stop on the lugs' top.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `circlip_pliers`
(PA12 finger pair: a stem, a neck tapering to a blade 3 × 6.6 mm down to z 57.5, and under it a square pin 1.3 mm,
2.5 mm long, its centre 1.2 mm outside the jaw plane, so the pins stand 6 mm apart with the jaws 3.6 mm open; the blade
stands on the side of the pin away from the shaft; TCP (0, 0, 60) = between the pins' tips). One tool change, one
print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `ring_in_dish` | at the end the ring is off the shaft, its centre ≤ 40 mm from the dish's centre and ≤ 6 mm above its floor |
| `released_and_still_1s` | for the last ≥ 1 s: in the dish, no robot/tool contact with the ring or its lugs (> 5 mN), moved < 2 mm |
| `physics_integrity` | the ring and its lugs dynamic with gravity at the end; every joint on them declared; the band never moved before the spread |

## 8. Stages
Lugs spread → ring off the shaft → ring in the dish → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(59000 + seed)`): the gearbox's place (± 20 / 25 mm) and yaw (± 15°), the lug direction
U(−90°, 90°), the dish's place (± 15 / 20 mm). Hidden: the lugs' spring force at the release spread U(20, 35) N.

## 10. Assets and licences
The bench, the gearbox, the gear, the shaft, the circlip and the dish are authored by the scene (this repository,
CC-BY-4.0); the bay backdrop is that of the bushing task (SimReady shelving, totes and drums from the image); Poly
Haven warehouse HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The ring's flexing is modelled as two lug slides on a rigid C-band (the band itself does not open), and its hold in the
groove as a declared joint released by the spread, not as contact with a groove's shoulder; its collider clears the
shaft by 0.8 mm so that, once free, it slides off. The ring and its lugs are heavier than a real circlip (50 + 2 × 20 g)
for the solver's sake against the fingers. Jaws slammed open push the pins through the lugs' 1.5 mm walls: the
reference opens them 1 mm at a time.
