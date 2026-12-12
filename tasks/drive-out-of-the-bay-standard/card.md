# Drive out of the bay

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD service bench in a warehouse bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `sled_hook`); 1 tool change |
| Hidden property | how hard the sled's latch holds (8–14 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and warehouse bay of the CPU task (worktop z = 0.78). A 2U server (static; its front at x = 0.60 ± 10 mm,
its middle at y = 0.06 ± 15 mm) with four drive bays 92 mm apart, their floors at z = 0.810; one drive (bay 0–3,
drawn per seed) shows an amber light. Its sled (a rigid body: 120 × 76 × 18 mm, 300 g, μ 0.30) sits flush in its bay
(78 × 20 mm), held by its latch; its pull tab (10 mm wide, 2 mm thick, out 12 mm from its top front edge, its top
coated: μ 0.05, combine min) has a slot 4 × 6 mm through it. Two guards (12 mm wide, out 14 mm, from 1.5 mm above
the sled's top) stand 3 mm off the tab's sides. A service tray in front, level with the bays' floors. Real PhysX
colliders: the bench, the tray, the server's front round the failed bay, that bay (floor, roof, sides, back), the
guards; the sled's body and its tab round the slot (four bars). The other drives are visual.

## 2. Goal sentence
"Pull the failed drive (its amber light on) out of the server's front bay onto the service tray."

## 3. Design intent
Pulling a hot-swap drive whose release lever offers only a narrow slot: the fingers cannot pinch the lever (guards
beside it), cannot enter the slot and cannot drag it by its slippery top, so a thin hook has to go through the slot
and pull straight out until the latch lets go and the sled slides onto the tray.

## 4. Why the stock gripper fails
The guards stand 3 mm off the tab's sides, so the fingertips (9 mm thick) cannot reach them to pinch; the slot is 4 ×
6 mm, too small for a fingertip; the tab's coated top (μ 0.05, combine min) gives a finger pressing on it far less
grip than the latch and the sled's own friction in its bay. Opened across the tab and lowered, the fingers stop on the
guards and the server's front and close on nothing (`controls/stock_only.py`). A hook whose prong is 6 mm thick
(`controls/wrong_tool.py`, `thick_hook`) stops on the tab.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `sled_hook`
(PA12 flange tool: a stem 6 × 10 mm, at its foot a prong 3 × 5 mm and 20 mm long, its tip 112 mm below
the hand; TCP = the prong's tip). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `sled_on_the_tray` | at the end its back edge ≥ 5 mm in front of the server's front, its bottom within 1.5 mm of the tray, tilt ≤ 3° |
| `never_dropped` | it never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the sled dynamic with gravity at the end; only the declared latch on it |

## 8. Stages
Latch released (the sled 3 mm out) → sled on the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(107000 + seed)`): the server's place (front ± 10 mm, middle ± 15 mm), which of its four
drives has failed. Hidden: the latch's hold U(8, 14) N.

## 10. Assets and licences
The server, its drives, the guards and the tray are authored by the scene (this repository, CC-BY-4.0); the bench and
the bay are those of the CPU task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the robot of
the platform.

## 11. Risks
The latch is a fixed joint with a break force, so the sled comes free all at once rather than through a detent. The
tab's slippery top is a friction material with combine mode min, so it stays slippery against any tool.
