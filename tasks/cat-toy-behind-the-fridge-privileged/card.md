# Cat toy behind the fridge

| Field | Value |
|---|---|
| Setting / robot | Kitchen and entryway (BEHAVIOR-1K `Rs_int`, rooms `kitchen_0`, `entryway_0`, `living_room_0`; the fridge `fridge_xyejdx_0` re-loaded 34-46 mm further north); Franka Panda, one arm, fixed base on a 0.30 m pedestal, facing south-west |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house, the fridge and the pet bed are BEHAVIOR-1K assets, the toy and the water line are the task's own |
| DIY | ×1 (`gap_hook`); 2 tool changes, with a change back to the stock fingers |
| Hidden property | how deep the toy lies in the gap (90–140 mm) and so where the water line lies (40 mm behind the toy's far end) |
| Author | Yunbei Zhang |

## 1. Scenario
The house's fridge (`fridge/xyejdx`, scale as in the house, fixed) is removed and loaded again moved north so that its
back is 40–50 mm from the kitchen north wall's collider face (y = 3.455; declared scene edit; post_build re-checks the
measured back and corrects it before play); the gap is open on its east side (x = 0.497). The toy (the task's own): a
fabric mouse 70 × 35 × 25 mm (a rounded wedge hull, nose toward +x), 20 g, μ 0.8: it slides. The water line (the task's
own, fixed): a 12 mm hose 38 mm long across the gap's floor, 40 mm behind the toy's far end. The pet bed (`pet_bed/ynznsw`,
scale 0.8, turned 90°: about 0.70 × 0.53 m) on the entryway floor at (0.95, 2.62). The arm stands on a 0.24 × 0.24 × 0.30 m
pedestal at (1.15, 3.05), facing yaw −135° (the hook's yaw 180 into the gap, the pick and the bed all within the API's yaw
range); the tool station (opening 560 × 560 mm, 280 mm deep, its top 0.52 m above the floor: the hook reaches 232 mm from the hand axis
and hangs 270 mm below the hand) is east of it at (1.70, 3.10). The original task
used a mobile base to carry the toy to the living room; here the base is fixed and the bed is within reach. No declared
mechanism besides the scene edit.

## 2. Goal sentence
"The cat toy rolled behind the refrigerator, out of sight. Put it in the pet bed."

## 3. Design intent
Search by contact in a clearance the hand cannot enter, with a hazard behind the target: a tool must enter a 40 mm gap
edge-on with the hand outside it, and the hook may only go down in the 7–16 mm window between the toy and the line, so
the toy must be located first by a slow guarded probe. Then a change back to the stock fingers for the pick and place.

## 4. Why the stock gripper fails (measured in the original setup)
The hand does not fit the gap; the stock fingertips reach the toy only if it lies less than ~110 mm from the fridge side
with the hand outside the gap. `controls/stock_only.py`: straight and tilted fingertip reaches along the floor. A short
hook (`controls/wrong_tool.py`: a 130 mm blade) cannot get behind the toy.

## 5. Tool structure
Open set. T00 → `gap_hook` (PA12 flange tool: a shank, a 130 mm jog along +y, a 6 × 40 mm blade 230 mm along +x, a hook
dropping 45 mm with two 8 mm cheeks; TCP = the hook tip's bottom at [230, 130, 205] mm) → T00 (change back). Recovery: a
drop that lands on the toy's tail steps 6 mm further in; a second drag brings the toy clear of the corner and off the wall.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
In the bed (touching only the bed; centre inside its outline shrunk by 30 mm), released and still for the last ≥ 1 s,
retrieved (the whole footprint east of the open side at some moment), clean (the toy touched only floor, walls, doors,
fridge, bed, robot, tools), line untouched (no robot or tool contact with the water line), physics integrity.

## 8. Stages
Toy in sight (its centre 20 mm east of the open side) → out of the gap → lifted (50 mm above the floor) → in the bed → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2000 + 7 · seed)`). Hidden: the toy's depth U(90, 140) mm (and the line 40 mm behind its far
end). Varies: the gap U(40, 50) mm (from the fridge's reported back), the toy's turn (within what the gap allows with 4 mm
of clearance).

## 10. Assets and licences
The house `Rs_int`, the fridge and the pet bed are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence: downloaded by
each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The toy, the water line, the
pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the robot of the
platform.

## 11. Risks
The window between the toy and the line is small (7–16 mm): the drop point comes from the probe's contact, which reads the
rounded nose a little inside its outline. The toy must be dragged off the wall before the fingers can pinch it.
