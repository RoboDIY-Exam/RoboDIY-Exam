# Lid off the coolant tank

| Field | Value |
|---|---|
| Setting / robot | Industrial: a steel fitter's bench in a maintenance bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `lid_key`); 1 tool change |
| Hidden property | how hard the dried coolant holds the lid down (6–12 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay and fitter's bench of the gear task (bench top z = 0.80). A round coolant tank (static: 300 mm
across, 140 mm tall) at (0.53, 0.10) ± 12 / 15 mm, with an access port 166 mm across in its top. In the port, on a
ledge, a flush cast-iron lid (a rigid body: a disc 160 mm across, 12 mm thick, 1.4 kg, μ 0.35) with a lifting slot
40 × 10 mm through its middle, turned U(0°, 180°); dried coolant holds it down (a declared fixed joint, breakForce
U(6, 12) N hidden). Two wooden battens (static: 30 × 200 × 25 mm, along y, 120 mm apart) centred at (0.42, −0.25) ± 12
mm. Real PhysX colliders: the bench, the tank (its floor, wall, top ring and ledge), the battens, the lid (four convex
pieces round its slot).

## 2. Goal sentence
"Lift the flush lid off the coolant tank's access port and lay it on the two battens."

## 3. Design intent
Lifting a flush, heavy plate that offers only a narrow slot: no edge to pinch, a 3 mm gap round it, and two fingertips
together are wider than the slot. The tool that works is a T-key (as for a stove lid or a manhole cover): it goes
through the slot turned along it, takes the lid from underneath after a quarter turn, and has to be turned back to come
out once the lid is down on the battens, which leave room for it under the lid.

## 4. Why the stock gripper fails
Closed and turned along the slot, the fingertips (18 mm together) stop on the lid's top and open on nothing
(`controls/stock_only.py`). A key with a stub of a crossbar (`controls/wrong_tool.py`, `stub_key`, 9 mm long) drops
through the slot but, turned, does not reach past its sides: it comes up without the lid.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `lid_key` (PA12
flange tool: a round rod 7 mm across reaching 100 mm below the hand, a crossbar 34 × 8 × 6 mm at its foot; TCP = the
middle of the crossbar's top). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `lid_on_the_battens` | at the end its middle within 20 mm of the battens' middle, its underside within 2 mm of their tops, tilted ≤ 3° |
| `never_dropped` | it never touches the bench (> 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the lid dynamic with gravity at the end; only the declared joint on it |

## 8. Stages
Lid out of the port (its lowest point above the tank's top) → on the battens → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(118000 + seed)`): the tank's place (± 12 / 15 mm), the slot's turn (0–180°), the
battens' place (± 12 mm). Hidden: the dried coolant's hold U(6, 12) N.

## 10. Assets and licences
The tank, the lid and the battens are authored by the scene (this repository, CC-BY-4.0); the bay is that of the gear
task (Poly Haven HDRI and textures, CC0; SimReady props). The Franka Panda is the robot of the platform.

## 11. Risks
The dried coolant is a fixed joint that breaks once pulled harder than its hold. Carried on the key, the lid rests on
the crossbar either side of the slot and can slide along the slot; the reference carries it slowly.
