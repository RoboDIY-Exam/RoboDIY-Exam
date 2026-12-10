# Get the cap out from under the bread bin

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a bread bin on the counter, a bottle cap under it; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 rake `rake`); 1 tool change |
| Hidden property | where the cap lies under the bin (80–180 mm behind the front face, ± 40 mm to the side) |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (visual: tiled floor, a splashback, sage wall cabinets, a window, a fridge, a kettle, a fruit bowl). The
robot stands on a 12 mm riser plate on the counter (top z = 0.80). A bread bin (enamelled body 300 × 400 × 160 mm with
an oak roll front and lid, static, μ 0.35) stands on the counter with the middle of its front face at (0.55, 0.00)
± 15 / 30 mm, turned ± 5°, its front toward the robot, on four rubber feet (20 × 20 × 18 mm, 20 mm in from its
corners): an 18 mm gap under its body, its top 178 mm above the counter. A steel crown cap (Ø 26 × 6 mm, 6 g, μ 0.4)
lies flat on the counter under it. Tool station at (−0.02, −0.60), beyond the counter's −y end (opening 250 × 150 mm).

**Declared mechanisms**: none. The cap is a free rigid body (speculative CCD); the bin is static.

## 2. Goal sentence
"Get the bottle cap out from under the bread bin onto the open counter in front of it."

## 3. Design intent
Reach into a low, deep, unseen gap: the tool must be flat enough for 18 mm, long enough for 180 mm plus the stem's
clearance, wide enough for the unknown side position, shaped so that it gets behind the cap without pushing it deeper
(in above it, then down behind it) with the arm kept clear of where the bar is lowered, and small enough to pass the
tool station's 250 × 150 mm opening, which rules out a rake as long as the reach straight out of the hand's narrow
side: the hand has to ride above the bin with the rake hung off one end of it.

## 4. Why the stock gripper fails
The hand (63 mm wide, its lower face 47 mm above the fingertips) does not fit under the bin. Tilted 75° (the wrist's
limit) with the fingers closed and pointing in, the fingertips enter the gap but reach only about 45 mm before the hand
meets the front; the cap's near edge is at least 67 mm in. `controls/stock_only.py` pushes the fingertips in until the
hand touches the front and sweeps them back: the cap stays. A plain rake (`controls/wrong_tool.py`, `rake_tall`: arm and
bar 12 mm tall) cannot pass over the 6 mm cap in the 18 mm gap: going in, it pushes the cap deeper and comes back
without it.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `rake` (PA12 flange
tool: a 6 mm plate from the mount pad to a 12 × 12 mm stem at (x −64, y −110) mm, the stem down to z 186 mm, a flat arm
8 mm wide and 6 mm tall along +y to y 118 mm, and across its end a bar 4 × 4 mm from x −70 to +70 mm; within x ± 70, y
−116…118 mm; TCP (0, 116, 192) mm = the bar's lower edge, in its middle). One tool change, one print. Wrong designs:
anything taller than ~10 mm under the bin, an arm too short for 193 mm plus the stem's clearance, a bar narrower than
the side range, an arm over the bar's working width (it lands on the cap when lowered), a tool that does not fit the
station's opening, a stem too short for the hand to ride above the bin.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cap_out` | the cap's centre ≥ 15 mm in front of the bin's front face, its bottom within 10 mm of the counter top, at the end |
| `released` | no robot/tool contact with the cap (> 5 mN), no vacuum hold, in the last row |
| `still` | the cap: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above (and out) for the last ≥ 1 s |
| `nothing_dropped` | no cap–floor contact |
| `physics_integrity` | the cap dynamic with gravity at the end; no undeclared joint on it |

## 8. Stages
Cap moving (10 mm from where it lay) → cap out (15 mm in front of the face) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(36000 + seed)`): the bin's place (± 15 / 30 mm) and yaw (± 5°). Hidden: where the cap
lies, U(80, 180) mm behind the front face and U(−40, 40) mm to the side, and its turn (cosmetic).

## 10. Assets and licences
The room, the counter, the bread bin and the cap are authored by the scene (this repository, CC-BY-4.0); the station
is the platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
A 6 g cap pushed by a thin bar: the contact is between box/hull colliders with small offsets (the bar passes 2.5 mm
over it and works 2.5 mm above the counter, more than the printed tool's 0.8 mm contact offset); the wrist camera,
held low and far back, might glimpse the cap under the edge, which only helps an agent that tries it.
