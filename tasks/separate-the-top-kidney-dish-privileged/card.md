# Separate the top kidney dish

| Field | Value |
|---|---|
| Setting | Clinical equipment workshop, Franka Panda |
| Simulator | Isaac Sim 5.1, CPU PhysX at 240 Hz |
| Reference | Two prints, three tool changes |
| Authors | DwanZhang, Yunbei Zhang |

## The fixture

The dispenser uses separator fingers from a tray denester. A wet film holds two nested steel dishes together. Forked stripper springs retain the rolled bead. An over-centre transport keeper on the receiving stand holds the rim of the transferred dish. A black stripe marks the bead centreline on the top dish. A parked toe interrupts the stripe where it covers the bead.

Each free dish has 32 sectors, with separate convex pieces for its floor, wall and rim. The bead, stand, guides, followers, fork tips, pocket, bridge and toes have collision geometry. The stripe, indicators and soft dust wipers are visual details. Fixed cameras and the wrist camera show the exposed hardware. The stock fingers cannot enter the recessed follower wells. The concealed settings vary between fixtures.

## Declared mechanisms

Ten joints model the following parts. The dishes move under gravity and contact throughout the job.

| Joint | Physical model |
|---|---|
| WetFilm | A tension stop between the top and middle dishes represents the pressure difference across the wet film. It releases when the separator opens an air path. |
| Leaf0, Leaf1, Leaf2 | Three spring-loaded followers operate concealed separator blades. The working sector has an indexing pawl and a peel blade. Other leaves bear on the bead. Blue and green flags show the pawl and blade positions. The middle panel lens repeats the working spring’s strain warning. |
| EndMinus, EndPlus | At each end two steel tips share a spring. The dish contacts the tips at two heights. The two openings can be offset in different directions. Each fork has a moving stem, a pickup light and a strain lens. |
| Keeper | A weight interlock and an over-centre spring hold the bridge at its parked position when the dish is seated. The bridge has stops at both ends. Removing the dish releases the interlock. |
| KeeperShoe | A runner contacts the covered cam track. A sprung vertical guide carries the pocket. The ivory edge shows the height of the pocket while the toes stay at bead height. |
| KeeperFloor, KeeperLip | The pocket pad and entry lip move on separate springs. The pad light shows contact with the backing leaf. The lip can take lateral load at the mouth of the pocket. |

The warning lights respond to loaded spring deflection. The pawl, blade, fork and backing-leaf lights remain amber under steady load and through slight relief. Red records permanent set. The spring rates and bend allowances are engineering estimates. The damage model records the set while retaining the rigid collision shapes.

The five milestones are venting, separation, stand support, keeper retention and released stability. The work order gives the service limits and acceptance conditions. The private reference package contains the operating program, designs and controls.

All task geometry is procedural. Task content is CC BY 4.0 and code is Apache 2.0.
