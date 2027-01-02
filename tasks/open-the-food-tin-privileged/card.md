# Open the food tin

| Field | Value |
|---|---|
| Setting and robot | Kitchen workbench, two fixed-base Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5 CPU dynamics at 240 Hz |
| Tool allowance | Open set, three prints shared by the arms |
| Author | Yunbei Zhang |

## 1. Scenario

A handwheel turns a tin under a sprung bench opener. The lid rests on a ledge. A keeper overhangs one edge and a spring guide faces it. The receiving tray contains a weighing pan with three height indicators.

## 2. Goal sentence

Open the tin on the bench opener and lay the loose lid flat in the scrap tray.

## 3. Design intent

The wrist senses the combined reaction of the contacts on one hand. The panel shows collar push and tension in uncut metal. Its white and green bars show the forces in the cutter and shoe springs. Contact force at the tin can differ from either spring reading during motion. A black witness line follows the cut around the lid. The exposed keeper, guide lamps and pan dials show how the parts move under load.

## 4. Why the stock gripper fails

In the public stock-only control the fingertips bear on the fixed guards. The tin stays at the start mark and the lid stays sealed.

## 5. Tool structure

Each arm has a print station. The allowance covers both stations, including copies. The reference uses three prints and three tool changes.

## 6. Reference solution

The maintainer package contains the program, designs and negative controls.

## 7. Success predicates

The first puncture must meet the start mark. The lid must separate and the head return to the upper stop before the lift. The whole lid must rest face up inside the tray while the parked head, released hands and parts settle. The tin stays seated and no moving part may land on the floor. The operator instruction gives the acceptance limits.

Excess wheel push cracks the collar and tension tears a surviving bridge. The edge warning and rolling damage both depend on the cutter's contact force against the tin. The shoe warning follows its spring force. The seam buckles under excess contact force between shoe and tin. Excess deflection sets the keeper, guide or pan. The blue gauge counts separate pushes on the wheel, including both jaws. Its amber lamp warns at 4.4 N and red records a sustained overload above 8 N. The edge and pan warnings are calibrated to the individual tin and tray.

## 8. Stages

1. Punctured at the mark.
2. Rim fully cut.
3. Lid lifted clear.
4. Done.

## 9. Scene variation and declared mechanisms

Fixture placement, wheel indexing, drag, rim runout and seam profile vary. The piercing load and edge temper vary with the tin. Keeper reach and guide clearance vary. The pan's unloaded slope, support, spring axes, stiffness and elastic range vary between trays.

All mechanism joints are declared under `Mechanism/`.

- `Anchor`, `Brake`, `Spindle` and `TimingBelt` support and couple the two rotary axes.
- `Pivot` and `Equalizer` carry the spring-return head and rocking pin. `cutterSlide` and `shoeSlide` guide the independent followers. The cutter spring relaxes on penetration.
- `Bridge` represents surviving sheet metal. It allows the lid to rock and carries tension at the remaining metal until the cut closes.
- `LeafSpring` and `GuideFlexure` carry the keeper and guide. The lid bears on their physical faces. Excess guide travel shifts its unloaded position.
- `PanFlexure` represents the two concealed blades. The pan takes the lid's weight through contact. Overload leaves a permanent spring offset.

The ten moving task parts are dynamic bodies under gravity. The integrity audit checks their joints, bridge release and suction release, and checks for pose writes after reset.

## 10. Assets and licences

The kitchen, bench, tin, opener and tray are procedural geometry (CC BY 4.0). The platform supplies the Frankas and stations. Lighting uses Poly Haven's Empty Warehouse 01 HDRI (CC0).

## 11. Risks

The model omits food and chips. The cut records the swept contact on a rigid lid. A buckled seam, torn bridge, set keeper or cracked collar persists in scoring. The geometry of these parts stays rigid. The guide and pan retain a physical offset. The gauges have finite resolution.
