# Stopper out of the flask

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy lab bench, a clamped volumetric flask with a stuck glass stopper; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `stopper_key`, a pin spanner); 2 tool changes |
| Hidden property | how hard the stopper sticks (0.6–0.9 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A biology lab (visual: the lab of the test-tube tasks). The robot stands on a 12 mm riser plate on an epoxy bench (top
z = 0.80). A 100 mL volumetric flask (static: anchored; a clamp on a stand round its neck, visual) stands at
(0.47, 0.04) ± 15 / 25 mm: a bulb 68 mm across, a neck 16 mm across, its ground-glass mouth 200 mm up with a rim 20 mm
across. In the mouth a glass stopper (30 g, μ 0.1): a ground plug (Ø 11.6 × 18 mm, in the neck), a collar (Ø 18 × 2 mm)
resting on the rim, a stem and a round head 22 mm across and 8 mm tall with two square sockets (4 mm wide, 3 mm deep,
centres 12 mm apart) in its top along a seed's angle (0–180°). A watch glass (Ø 80 mm, an 8 mm rim; static) lies at (0.40, −0.20) ± 15 mm. Tool station at (−0.05, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the ground-glass seat: a breakable D6 joint world →
stopper (`/Mech/Seat`) that keeps it upright in the mouth (rotX, rotY locked) and stops it rising (transZ limited to
[−10, 0] mm: the rim carries its weight; the neck round its plug holds it sideways); its turn about the neck's axis
(rotZ) is resisted by a friction drive (a velocity-0 drive, damping 10⁴ N m s/rad, so that below its cap it only
creeps): the hidden sticking torque + 0.02 N m, lowered to 0.02 N m by the runtime hook once it has turned 15° either
way. PhysX breaks the joint when a pull up exceeds 30 N while it is stuck, or 1 N once it is loose (the hook lowers the
break force too): the stopper is free. Broken while the stopper is still stuck, the record marks the neck cracked. (A
3 N break force from the start did not work: the stock jaws closing on the head broke it, and the free stopper turned
with them; with a damping of 20 the stuck stopper crept round under the jaws' 0.5 N m, and with 1.5–2.0 N m of sticking the pins of a key rode up out of their sockets before it turned.) (Earlier versions kept the stuck turn and pull in an articulation in the mouth: a breakable joint on a body
that is also joined to an articulation link never broke, even at a 10 N pull on a 3 N limit; disabling a joint at run
time sent the stopper back to its authored pose; zeroing a D6 joint's linear drives at run time did not take. A
breakable joint world → part, with no articulation, works.)

## 2. Goal sentence
"Take the glass stopper out of the volumetric flask and lay it on the watch glass."

## 3. Design intent
Turn before you pull: a stuck stopper must be broken loose by twisting, and the twist needs more torque than smooth
fingers can give a smooth round head; a pin spanner keyed into the head's sockets turns it. Pulling first cracks the
flask (a hard pull, 30 N), so the order matters, and the torque needed is found only by turning.

## 4. Why the stock gripper fails
Closed across the round head (about 50 N per jaw), the jaws hold at most 2 × 70 N × 0.1 × 11 mm ≈ 0.15 N m on the
smooth glass (the lower friction wins), against 0.6–0.9 N m, and 14 N up, against the 30 N that would crack the neck;
their 9 mm tips do not fit the 4 mm sockets (`controls/stock_only.py`: they slip round it, then slide up it). A key whose pins are 5 mm wide
(`controls/wrong_tool.py`, `stopper_key_fat`) stands on the head's top and slips round it. (A first head was an octagon
22 mm across the flats: the stock jaws closed on two flats turned it as well as any key.)

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `stopper_key` (PA12
flange tool, a pin spanner: a stem, a plate 20 × 8 mm and under it two square pins 3.2 mm wide and 4 mm long, centres
12 mm apart along x; TCP (0, 0, 100) = the middle between the pins' tips) → T00. Two tool changes, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `turned_loose` | the stopper has turned 15° or more at some time |
| `neck_intact` | it never left its seat while still stuck |
| `on_watch_glass` | at the end it is out, its centre within 35 mm of the watch glass's centre and at most 20 mm above its floor |
| `released_and_still_1s` | for the last ≥ 1 s no robot/tool contact with it (> 5 mN), nothing attached, it moves ≤ 2 mm and stays on the glass |
| `physics_integrity` | the stopper and the mouth's links dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Loose → out → on the watch glass → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(53000 + seed)`): the flask's place (± 15 / 25 mm), the watch glass's place (± 15 mm), the
line of the head's sockets (0–180°). Hidden: the sticking torque U(0.6, 0.9) N m.

## 10. Assets and licences
The lab, the bench, the flask, the stopper, the stand and the watch glass are authored by the scene (this repository,
CC-BY-4.0); the stool and bin are NVIDIA SimReady assets; the station is the platform's; the HDRI is NVIDIA's. The
Franka Panda is the robot of the platform.

## 11. Risks
The ground-glass seizure is a friction drive on the seat joint's turn, released (with the break force) by the runtime
hook at 15°, and the
"cracked neck" is a record flag (the flask does not break); the stopper's plug does not wedge in the neck. A printed
vacuum cup does not seal on the stopper (marked not sealable).
