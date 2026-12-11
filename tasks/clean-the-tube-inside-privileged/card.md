# Brush the inside of the test tube

| Field | Value |
|---|---|
| Setting / robot | Lab: a biology lab bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `bore_brush`); 1 tool change |
| Hidden property | how wide the bore is (12–14 mm) and where the residue band lies (15–80 mm below the rim) |
| Author | Yunbei Zhang |

## 1. Scenario
A biology lab (the bench and room of the tube-rack task; bench top z = 0.80; the robot on a riser plate). A lab stand
(a base plate, a 12 mm rod, a clamp with cork-lined jaws) holds a thick-walled glass test tube upright at (0.46, 0.05) ±
20 / 30 mm, the stand turned ± 20° (its rod 100 mm behind the tube): outer Ø 18 mm, 120 mm long, closed at the bottom
(4 mm), its bottom 100 mm and its rim 220 mm above the bench; 60 g. Its bore is a 24-sided prism (the wall's 24 convex
sectors, inner faces tangent to the bore's radius). A band of brown residue (visual) lines the bore between two hidden
depths. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the clamp's grip, a D6 joint world → tube with every
axis locked (`/Mech/ClampGrip`) at the clamp's height; the tube is a rigid body held by it (its collisions with the jaws are
filtered). The residue is not simulated as matter: the scene records which of its cells a touch has reached.

## 2. Goal sentence
"Brush the dried residue off the inside of the test tube, all the way round."

## 3. Design intent
Reach into a bore narrower than a fingertip, find its width by touch, and cover a whole surface (every direction, every
depth of an unknown band) with a light, controlled touch on glass; a tool too fat does not fit.

## 4. Why the stock gripper fails
The fingertips (9 × 26 mm) do not fit a 12–14 mm bore: closed, open with one finger over the mouth, or tilted with
their corner in, they stop on the rim, 15 mm or more above any residue (`controls/stock_only.py`). A fuller brush
(`controls/wrong_tool.py`, `bore_brush_wide`: a 15 mm disc) is wider than any bore and stops on the rim.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `bore_brush` (PA12
flange tool: the mount pad, a 12 mm square shank, a cone, a Ø 5 mm rod 131 mm long and a Ø 9 mm disc 4 mm tall at its
end; TCP (0, 0, 202) = the disc's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `brushed` | at the end, ≥ 90 % of the residue's cells (12 sectors × 5 mm rows of the band) brushed |
| `gentle` | the robot's and its tool's force on the tube never above 80 N (median over any 0.1 s window, 30 Hz log) |
| `physics_integrity` | the tube dynamic with gravity at the end; every joint on it declared (the clamp's grip) |

A cell is brushed when the robot or its tool touches the tube with more than 0.2 N while the TCP is within the bore,
off the axis in that sector's direction, and the touch's lowest point lies in that row.

## 8. Stages
Into the bore (the TCP 5 mm below the rim, within the bore) → half the residue brushed → all brushed (90 %) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(48000 + seed)`): the tube's place (± 20 / 30 mm) and the stand's turn (± 20°). Hidden:
the bore's radius U(6.0, 7.0) mm; the residue band's top U(15, 30) mm below the rim and its height U(35, 50) mm.

## 10. Assets and licences
The stand, the clamp, the tube and the residue are authored by the scene (this repository, CC-BY-4.0); the lab and the
bench are those of the lab tasks; Poly Haven HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
Brushing is judged from contacts (a touch above 0.2 N in a cell), not from simulated dirt. The arm moves at 10 mm/s at
least and the tube is held rigidly: a guarded touch overshoots by up to a step and pushes the glass with tens of newtons
for an instant (dev: medians up to 51 N), hence the 80 N limit; ramming it gives hundreds.
