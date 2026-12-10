# Reset the router through the pinhole

| Field | Value |
|---|---|
| Setting / robot | Electronics: service cell in a warehouse bay, ESD workbench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 reset pin `pin`); 1 tool change |
| Hidden property | how deep the reset button sits in the pinhole (6–14 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and bay of the fuse and control-box tasks (mat top z = 0.78; the robot on an 8 mm riser plate). A Wi-Fi
router (200 × 140 × 34 mm, 0.6 kg, ABS μ 0.5, two antennas, status LEDs, ports) lies loose on the bench at
(0.48, 0.02) ± 20 / 30 mm, yaw ± 8°. Its top face (a 2 mm plate) has a Ø2.0 mm pinhole with a 0.6 mm countersink (Ø3.6 mm
at the top) through its 1.5 mm top plate at router-local (−60, +45) mm, next to a printed RESET mark; below the plate a
Ø3.2 mm guide tube leads down to the reset button (Ø2.4 × 3 mm), whose top sits 6–14 mm below the top face (hidden). The pinhole and the
guide tube are rings of convex sectors in the router's compound collider. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the button is a small rigid body (mass and inertia raised to
10 g and 1e-6 kg m² for solver stability) on a D6 joint to the router that locks every axis but the push-in travel along
the router's z (0 to −0.6 mm, a hard stop at the end), with a linear spring drive (5000 N/m: 3 N at the stop). The scene
counts a reset when the button has been held ≥ 0.45 mm in for 3 s without a break (event `router_reset`). More than 20 N
on the button counts as breaking it (verifier).

## 2. Goal sentence
"Reset the router: press its reset button, at the bottom of the pinhole marked RESET, and hold it down for 3 seconds."

## 3. Design intent
A tiny, precise access tool (a pin that fits a 2 mm hole with 0.35 mm of play), a hidden depth that must be found by touch
(a guarded descent), and a force window: enough to push the spring to 0.45 mm (≈ 2.3 N) and hold it there for 3 s, but
never 20 N on the button (a descent to a guessed depth either misses the button or crushes it).

## 4. Why the stock gripper fails
Closed, the stock fingertips are 18 × 26 mm; a single fingertip is 9 mm thick: nothing of the hand enters the 2 mm hole,
so the button is never pressed. `controls/stock_only.py` (closed tips over the hole, then one fingertip's edge, both
pressed and held 4 s). A 2.6 mm pin (`controls/wrong_tool.py`, `pin_thick`) stops in the countersink.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `pin` (rigid PA12
flange tool: a boss tapering from 20 to 6 mm, a Ø1.3 × 20 mm pin; TCP = the pin's tip). One tool change, one print.
Wrong designs: a pin thicker than ~1.8 mm, a pin shorter than the depth plus the travel, a boss that lands on the
router before the pin reaches the button.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `router_reset` | the button held ≥ 0.45 mm in for 3 s without a break (latched) |
| `button_not_broken` | robot/tool force on the button ≤ 20 N (median over any 0.1 s of the 30 Hz contact log) |
| `router_in_place` | centre within 10 mm of the start, tilt < 3° |
| `button_out` | < 0.1 mm in, in the last row |
| `released` | no robot/tool contact with the router or the button (> 5 mN), no vacuum hold, in the last row |
| `still` | the router: speed < 1 cm/s, angular speed < 0.1 rad/s |
| `hold_1s_final` | button out, released, router in place and still for the last ≥ 1 s |
| `nothing_dropped` | no router–floor contact > 0.5 N |
| `physics_integrity` | parts dynamic with gravity at the end; every joint on a part declared |

## 8. Stages
Button reached (0.1 mm in) → button pressed (0.45 mm in) → held for 3 s → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(23000 + seed)`): the router's place (± 20 / 30 mm) and yaw (± 8°). Hidden: the button's
depth U(6, 14) mm.

## 10. Assets and licences
The router and its pinhole are authored by the scene (this repository, CC-BY-4.0); the bench, the bay and the station
are those of the control-box tasks (SimReady shelving, totes and drums from the image; Poly Haven warehouse HDRI, CC0).
The Franka Panda is the robot of the platform.

## 11. Risks
The pinhole and the guide tube are convex-sector rings (the pin's 0.35 mm of play is resolved by PhysX contacts with
0.5 mm contact offsets); the button is a spring joint, not a switch model; the 20 N limit is judged from the contact log.
