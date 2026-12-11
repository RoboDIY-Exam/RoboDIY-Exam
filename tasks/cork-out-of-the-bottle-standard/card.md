# Cork out of the bottle

| Field | Value |
|---|---|
| Setting / robot | Kitchen: home kitchen counter; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A finger pair `ah_so`); 1 tool change |
| Hidden property | how hard the cork grips the glass (12–20 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen and counter of the capsule task (counter top z = 0.80; robot at the origin on a riser; tool station at
(−0.02, −0.60)). A full magnum of red wine (a rigid body, 3.1 kg, μ 0.6: a body 105 mm across and 200 mm tall, a
shoulder up to the neck and the neck under its bore as hulls, the neck (32 mm across) and its lip (35 mm across, 12 mm
tall) as rings of 24 convex sectors round a bore 24 mm across and 46 mm deep; 330 mm tall; a label, visual) stands free
at (0.50, 0.06) ± 15/20 mm, its foil cut away. Its cork (a rigid body, 18 mm across, 44 mm long, 8 g, μ 0.7) sits in
the bore with its top flush with the lip, a 3 mm gap all round it. A saucer (static: 120 mm across, a 4 mm floor and
a 10 mm rim) at (0.38, −0.20) ± 12 mm; a wine glass behind the bottle (visual).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the cork's grip on the glass, a fixed joint bottle →
cork that breaks once the cork is pulled (or pushed) harder than the hidden grip, U(12, 20) N (its break force); the
cork then slides freely in the bore, which is 2 mm deeper than the cork. No run-time changes.

## 2. Goal sentence
"Pull the cork out of the wine bottle and put it on the saucer."

## 3. Design intent
Opening a bottle without a corkscrew to hand: the cork is flush in the neck, there is nothing to pinch, and cork is
porous, so it does not seal for a suction cup. A two-prong puller ("ah-so") slides its thin prongs down between the
cork and the glass on either side and squeezes the cork along its length; the pull must beat an unknown grip while the
bottle, standing free, is not knocked over. One tool change, one print.

## 4. Why the stock gripper fails
The cork's top is flush with the lip, and the gap round it is 3 mm wide: the stock fingertips (9 mm thick) stop on
the lip, and their pads close on nothing; pressed hard on the cork, they sink it 2 mm at most; a suction cup does not
seal on cork. Gripping the lip lifts the whole bottle, cork and all. `controls/stock_only.py` (the open jaws over the cork and
closed, the closed tips pressed on it upright and tilted 45°, the jaws closed round the lip and the bottle lifted
10 mm and set down): the cork stays in the neck. Prongs 3.0 mm thick (`controls/wrong_tool.py`, `fat_ah_so`) stand
outside the bore when open round the cork: they stop on the lip and the program gives up.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `ah_so` (TPU95A
finger pair, rigid in simulation, μ 1.0: a stem and a neck tapering to a flat prong 4 mm wide and 1.4 mm thick, from z
60 to 100 below the carriages; TCP (0, 0, 92) = between the prongs, 8 mm above their tips; open 19.4 mm, the prongs'
outer corners stand 11.3 mm from the cork's axis, inside the 12 mm bore). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cork_on_saucer` | its middle within 50 mm of the saucer's middle (across), 2 mm below to 30 mm above its floor, in the last row |
| `released_and_still_1s` | so for the last ≥ 1 s, no robot/tool contact with the cork, the cork still |
| `bottle_standing` | the bottle tilted < 10° in the last row, never > 30° |
| `nothing_dropped` | no cork–counter, cork–floor or bottle–floor contact > 0.5 N |
| `physics_integrity` | the cork and the bottle dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Cork moving (5 mm up) → cork out (46 mm up) → cork on the saucer → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(82000 + seed)`): the bottle's place (± 15 mm in x, ± 20 mm in y), the saucer's place
(± 12 mm); hidden: the cork's grip on the glass, U(12, 20) N.

## 10. Assets and licences
The magnum, its cork, the saucer and the wine glass are authored by the scene (this repository, CC-BY-4.0); the
kitchen and the counter are those of the capsule task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the
platform.

## 11. Risks
The cork's grip is a breakable weld: it gives all at once when loaded past the hidden force (a pull with the prongs,
or a hard push from above, which sinks the cork 2 mm to the bore's end); the bottle (3.1 kg) stays down while the cork
is pulled (up to 20 N); the gap round the cork (3 mm) stands for the room a real puller's prongs make between a cork
and the glass; TPU prongs are rigid in simulation.