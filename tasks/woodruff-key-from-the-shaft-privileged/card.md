# Woodruff key from the shaft

| Field | Value |
|---|---|
| Setting / robot | Industrial: fitter's bench in a maintenance bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A finger pair `key_tweezers`); 1 tool change |
| Hidden property | how hard the rocked key pulls out of its seat (2–4 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and fitter's bench of the pulley task (bench top z = 0.80; robot at the origin on a riser; tool
station at (−0.02, −0.60)). A gearbox output shaft (30 mm across, 220 mm long, static: a round section either side of
its keyway, the keyway's two sides and the floor under it, 32-gon hulls) lies along x in two V-blocks under strap
clamps (static), its middle at (0.47, 0.06) ± 15/20 mm, its top at z 0.865; its pulley lies on the bench behind it
(visual). Its keyway (24.6 × 4.4 mm, 11 mm deep), 25 mm from the shaft's middle toward +x, holds a Woodruff key (a rigid
body, 40 g, heavier than a real key for the solver's sake: a half-moon 22 mm long, 7.5 mm tall, 4 mm thick, its arc
11.8 mm in radius; dry, μ 0.3 with "min" combine) whose flat top lies 3 mm below the shaft's top (a sunk key). A parts
tray (100 × 80 mm inside, walls 20 mm) at (0.38, −0.22) ± 12 mm.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the key's seat, a revolute joint world → key about
world y through the centre of the key's arc (4.3 mm above its top), −35° to +35°, break force 1e4 N; the key's centre
of mass set on the seat's axis and its angular damping at 5/s (declared body properties standing for the seat's
friction and drag), so it turns only while pushed and stays where it is rocked. Once the key has rocked 25° either way
and nothing of the robot touches it, the runtime hook lowers the seat's break force to the hidden pull-out force, U(2,
4) N: pulled up by its raised end, the key comes out.

## 2. Goal sentence
"Take the Woodruff key out of the gearbox shaft and put it in the parts tray."

## 3. Design intent
A fitter's everyday step once a pulley or gear is off its shaft: the half-moon key sits sunk in its seat and nothing
of it can be gripped; it comes out by pushing one end down its keyway with a punch, which rocks it in its round seat
so that the other end lifts out, then taking that end. The depth that frees it and the grip on a 4 mm sliver of steel
against an unknown pull-out force must be managed through one printed tool: closed, it is the punch; open, the
tweezers. One tool change, one print.

## 4. Why the stock gripper fails
The keyway is 4.4 mm wide and the key's top lies 3 mm down it; the stock fingertips are 9 mm thick and 26 mm wide, so
closed tips land on the shaft either side of the keyway and never touch the key; turned and tilted so that an edge
leads, a tip reaches about 2.2 mm into the keyway, still short of the key. `controls/stock_only.py` (closed tips
pressed over the key's −x end, then edge-first at 45°, then the jaws closed round its +x end and pulled up): the key
stays in its seat. Blades 2.6 mm thick (`controls/wrong_tool.py`, `fat_tweezers`) make a punch 5.2 mm across that
lands on the shaft either side of the keyway, and the program gives up.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `key_tweezers`
(TPU95A finger pair, rigid in simulation: a stem and a neck tapering to a flat blade 3 mm wide and 1.6 mm thick from z
40 to 64 below the carriages, short so that the jaws squeeze with their full force; TCP (0, 0, 60) = between the
blades, 4 mm above their tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `key_in_tray` | its middle within 46 mm (x) and 36 mm (y) of the tray's middle, 2 mm below to 12 mm above the tray's floor, in the last row |
| `released_and_still_1s` | so for the last ≥ 1 s, no robot/tool contact with the key, the key still |
| `nothing_dropped` | no key–bench or key–floor contact > 0.5 N |
| `physics_integrity` | the key dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Key rocked (25°) → key out (12 mm up) → key in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(81000 + seed)`): the shaft's place (± 15 mm in x, ± 20 mm in y), the tray's place (±
12 mm); hidden: the pull-out force, U(2, 4) N.

## 10. Assets and licences
The shaft, its key, the V-blocks, the clamps, the pulley and the tray are authored by the scene (this repository,
CC-BY-4.0); the bay and the bench are those of the pulley task (Poly Haven warehouse HDRI, CC0). The Franka Panda is
the robot of the platform.

## 11. Risks
The key's release is a break-force change made by the scene's runtime hook (declared; logged in the audit), made only
once nothing of the robot touches the rocked key, so that a punch still pressing on it does not break it out; the key
rocks on a joint about its arc's centre while its arc stays clear of the keyway's walls and floor (0.5 mm), so the
seat's contacts never fight the joint; its centre of mass is set on that axis so that it stays where it is rocked (in
place of the seat's friction); the punch is rigid in simulation.