# Thaw the frozen cells

| Field | Value |
|---|---|
| Author | Yunbei Zhang |
| Setting | Cell-culture bench, one fixed-base Franka Panda |
| Simulation | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| Tool station | Stock fingers and an open-set printer. Five prints available. |

## Scenario

Move the red-lidded tube from a dewar to a thaw block and open it there. Close the dewar, stand the middle flask from the covered water bath on the cork mat, and lay the petri dish lid on the bench beside the dish.

The stopper shutter, submerged flask keeper and dish carrier can all take permanent damage. The neighbouring tubes and flasks stay fixed but carry contact load. The workstations, tube positions, tab and slot orientations, and free well vary. The tool cabinet stays put.

## Declared mechanisms

The bench, well walls, socket shoulders, flask guide, dish rim and bayonet tracks carry loads through contact. The scene declares the following joints for effects that rigid contact alone cannot represent.

| Joint | Physical behaviour and observable cues |
|---|---|
| `Seal` | The dewar seal resists the heavy stopper until it lifts clear of the seal. Wrist load and cap motion show release. The stopper lies loose on return. |
| `SocketSpring` | The shutter can rise and twist relative to the cap. The hidden shoulders carry the stopper. A visible band and two index dots warn as the shutter's retainer or locating tang approaches yield. Overload leaves the affected spring permanently bent. |
| `Frost` | Frost holds the marked tube in its insert until it breaks free. |
| `LidHinge`, `LidLatch` | The snap lid pivots on the tube. The latch resists opening. When the latch gives, the lid can swing about the hinge. |
| `Snug0`–`Snug3` | The well holds a seated tube once it settles. The fit can release and engage again. |
| `Clamp`, `CarrierLeaf` | A spring clamp holds the flask down. A submerged keeper retains the foot along a guide with a hidden exit. The neck moves with the foot. The bath sight line and wrist load show strain. Overload can bend the keeper or jam the foot in a bent guide. |
| `DishSeal`, `DishTwist` | Condensation resists separation and rotation. Relative motion can free the seal while the lid band is still captured. |

Two clips hold the ears on the dish lid's transport band. Their slots have a hidden direction and travel. Contact with a blocked ear loads its clip. Overload breaks the clip and removes its contact faces. A net push between the glass and its supporting rim can leave a permanent hairline.

Three lamps on the carrier are visible in the `dish_carrier` camera. The centre display on the front of the panel senses rim load, including under suction. A wide warning bar replaces its small green light. Each outer lamp senses its own clip. An intact part's lamp turns amber above 55% of its damage limit and returns to green as the load eases. Damage leaves that lamp red. The socket marks also warn at 55% of yield. Direct contact can transmit rim and guide loads to the wrist. Opposing jaw loads can cancel there.

## Scoring

The operator instruction gives the placement and damage limits. The six stages are stopper out, tube seated, stopper returned, flask on cork, tube open in the block, and dish open with its lid beside it. Each earns credit when reached. The return stage follows the removal stage. Overall success also requires every final placement, the latch opening in the well, intact parts throughout, and a released, still finish. [Operator instruction](instruction.md)

The verifier needs at least 40 recorded rows. Every row must include all seven moving bodies and confirm that each damage flag is clear. The service supplies this record automatically. The stopper and shutter form one touch group, as do the tube and snap lid. Either jaw can load the same neighbour. Dish lift is measured at the lowest edge of its base. The final hold measures displacement from each part's position at the start of the hold. At the end all seven bodies must remain enabled and dynamic under gravity. Joints on them must be declared and all suction attachments released.

## Model limits and assets

The springs and latches approximate yielding or release with rigid bodies and declared joints. Glass fracture is a persistent mark on a rigid lid. A failed clip leaves no loose fragment. The tube and snap lid use increased mass and inertia for stable contact. Printed parts are rigid. The opaque bath hides the carrier, and the wrist reports contact at the hand and its tool.

The scene geometry is authored for this task under CC BY 4.0. The simulator supplies the Franka, NVIDIA backdrop and SimReady props.
