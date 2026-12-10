# Toast stuck in the toaster

| Field | Value |
|---|---|
| Setting / robot | Home kitchen (BEHAVIOR-1K `Wainscott_0_int`, `kitchen_0` only); Franka Panda, one arm, fixed base on a pedestal, facing +y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house, the toast and the plate are BEHAVIOR-1K assets, the toaster is the task's own |
| DIY | ×1 (`slot_tongs`); 1 tool change |
| Hidden property | none beyond the scene (standard mode: the 5.0–5.8 mm gaps and the slice's depth are found with the cameras and by touch) |
| Author | Yunbei Zhang |

## 1. Scenario
The wall counter of the kitchen (top z = 0.920). The task's own two-slice toaster (270 × 170 × 190 mm, 1.8 kg, μ 0.5,
one rigid body of boxes: walls, end blocks, middle wall, two carriages; two slots 144 mm long, 30 mm either side of its
axis), turned ±4°, at (6.58–6.66, 12.29–12.31). One BEHAVIOR-1K slice of toast (`toast/ygginu`, scaled to 108–116 ×
114–122 × 11–13 mm, 24–36 g) stands in the front or the back slot, its top edge 15–22 mm below the rim, 5.0–5.8 mm of
gap on each side. A BEHAVIOR-1K plate (`plate/ivuveo`) at (6.08–6.15, 12.32–12.35). The arm on a pedestal at
(6.40, 11.83), base z = 0.86, facing +y; the tool station to its −x at (5.72, 11.75). No declared mechanism.

## 2. Goal sentence
"A slice of toast is stuck in the toaster. Take it out and put it on the plate, lying flat."

## 3. Design intent
Slot extraction: access through two narrow gaps, deep reach, a thin and light part that must not be crushed or
dropped, then a placement that ends lying flat (a controlled topple), all without disturbing the toaster.

## 4. Why the stock gripper fails (measured)
The stock fingertips are thicker than the 5.0–5.8 mm gaps beside the slice and stop on the rim; along the slot, the
80 mm stroke cannot span the 108–116 mm slice; a single fingertip in a gap cannot lift the slice by friction.
`controls/stock_only.py` tries all three. `controls/wrong_tool.py`: the reference with 6 mm blades (too thick).

## 5. Tool structure
Open set. T00 → `slot_tongs` (PA12 finger pair: 24 × 14 mm stems, 2.4 × 40 × 70 mm blades; 24.7 N per jaw by the
printer's lever derating). No change back.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
On the plate (touching only the plate; centre within 70 mm of the plate's centre). Flat (face normal within 20° of
vertical). Released and still for the last ≥ 1 s. Clean (the toast touches nothing but the toaster, the plate, the robot
and its tools). Toaster stays (never lifted > 5 mm, tipped > 5°, shifted > 20 mm). Plate stays (< 30 mm, < 5°).
Physics integrity.

## 8. Stages
Toast lifted (its centre ≥ 30 mm above its start) → out of the toaster (not touching it, its lowest point above the
toaster's top) → on the plate → lying flat → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(600 + seed)`): the slice's thickness 11–13 mm, height 114–122 mm, width 108–116 mm,
mass 24–36 g and place along the slot (±6 mm); the gap per side 5.0–5.8 mm; the depth (top 15–22 mm below the rim); the
slot (front or back); the toaster's place and turn (±4°); the plate's place.

## 10. Assets and licences
The house `Wainscott_0_int`, the toast `toast/ygginu` and the plate `plate/ivuveo` are BEHAVIOR-1K dataset assets
(BEHAVIOR-1K dataset licence: downloaded by each host with `robodiy platform data behavior`, mounted read-only, never
redistributed). The toaster, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0).

## 11. Risks
The BEHAVIOR toast's collider is a convex hull of the scaled slice; the 2.4 mm blades leave about 1.5 mm per side in
the gaps. The plate's size and rim height are measured from its USD bounds when the scene is built.
