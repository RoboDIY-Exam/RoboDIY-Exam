# Crucible out of the furnace

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy bench in a molecular-biology lab; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `crucible_tongs`); 1 tool change |
| Hidden property | how deep the furnace's well is (its floor 120–150 mm below the top) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab and the epoxy bench of the balance task (bench top z = 0.80). A top-loading pot furnace (static): a drum
260 mm across, its top at z = 1.060, at (0.52, 0.10) ± 10 mm, its lid swung open behind it (visual); down its middle a
well 120 mm across whose floor is 120–150 mm below the top (hidden); its lining glows (visual). On the well's floor,
in its middle (± 3 mm), a porcelain crucible (a rigid body: a flared body 32 → 44 mm across, 45 mm tall, under a flat
flange 60 mm across and 3 mm thick; 0.18 kg, μ 0.45). A ceramic tile (static, 100 × 100 × 10 mm) at (0.40, −0.22)
± 12 mm. Real PhysX colliders: the furnace's base under the well's floor and 24 sectors of wall round the well, the
tile; the crucible as two hulls (its body, its flange). No declared joints.

## 2. Goal sentence
"Take the crucible out of the hot pot furnace and set it down on the ceramic tile, upright."

## 3. Design intent
Crucible tongs: the well is narrower than the hand and deeper than the fingers reach, and the hot furnace may be
touched only by a tool, so the tool must reach the crucible from above the furnace: long prongs that pass either side
of the flange and close on the body under it. Nothing shows how deep the well is; the prongs find its floor by touch.

## 4. Why the stock gripper fails
The stock fingertips are 47 mm below the hand, and the hand (about 200 × 63 mm) does not fit the 120 mm well: opened
over the crucible and lowered, the hand meets the furnace's top (and touches the hot furnace) with the fingertips still
far above the crucible (`controls/stock_only.py`). Tongs with prongs only 100 mm long (`controls/wrong_tool.py`,
`short_tongs`) stop the same way, above the flange.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `crucible_tongs`
(PA12 finger pair: two straight prongs 175 mm long, 16 × 8 mm, gripping on their inner faces; opened to 76 mm they
stand 8 mm clear of the flange and 12 mm clear of the well's wall; TCP = between the prongs, 6 mm above their tips).
One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `crucible_on_the_tile` | at the end its foot within 1 mm of the tile's top, its middle within 30 mm of the tile's middle (x and y), tilt ≤ 5° |
| `never_spilled` | its tilt never exceeds 15° |
| `robot_kept_off_the_furnace` | no contact of the robot's own links with the furnace, ever (a tool may touch it) |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with the crucible, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the crucible dynamic with gravity at the end; no joint on it |

## 8. Stages
Crucible lifted (its foot 4 mm off the well's floor) → out of the furnace (its foot above the furnace's top) → on the
tile → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(102000 + seed)`): the furnace's place (± 10 mm), the crucible's place in the well
(± 3 mm), the tile's place (± 12 mm). Hidden: how deep the well is, U(120, 150) mm. While the crucible is in the well
the privileged twin reports its x and y, not its height.

## 10. Assets and licences
The furnace, the crucible and the tile are authored by the scene (this repository, CC-BY-4.0); the lab and the bench
are those of the balance task (Poly Haven HDRI, CC0; SimReady props). The Franka Panda is the robot of the platform.

## 11. Risks
The heat is a rule (no contact of the robot's own links with the furnace), not a simulated temperature, and printed
PA12 tongs would not survive a real furnace: real ones are steel. The melt is not simulated: "never spilled" is the
crucible's tilt. The prongs are rigid; real 175 mm PA12 prongs would flex under the grip.
