# Muffin tray from the oven

| Field | Value |
|---|---|
| Author | Yunbei Zhang |
| Setting | Kitchen counter with a toaster oven, open door and wire cooling rack |
| Platform | Franka Panda, one arm, Isaac Sim 5.1, PhysX CPU dynamics |
| Episode | 900 simulated seconds, up to two prints at 60 seconds each |

## Kitchen procedure

The job models taking a hot muffin pan out of a low oven and turning out the muffins to cool. A spring keeper holds the pan on its runners. The pan has a thin rim and a repaired handle lip. Bare fingers cannot safely touch the hot metal. The open door supports the pan during serving.

Baked portions spread to different widths. Each crown has a thin crust over soft crumb. The paper liners cling to fluted wells, and a damp paper foot can still catch after its base peels. The six muffins must cool upright on the wires.

## Declared mechanisms and material response

The loaded pan weighs 1.4 kg. The pan, keeper and each muffin are separate rigid bodies under gravity. The tapered wells, baked crowns and individual rack wires have contact surfaces. Handling loads come from the net push of each contact pair, counting both jaws. A guarded stop can overshoot its setting on stiff contact. Its reading can include the reaction of a support. No mechanism grasps a workpiece for the robot.

- The keeper slide springs back until it parks and releases the rack stop. It stiffens as it binds. Excess travel on that side bends it. The grease guide resists motion along the runners until the back of the pan clears the oven.
- The handle slot has one raised rivet and one empty eye. The front lip bends about its reinforced end. Its small mark shows bending strain. The wide rim strip shows total direct load on the pan.
- Six cup guides model the liners. Each has its own angular play, peel direction, peel travel and tear limit. A tight fold changes how far the hem can rise. The crown score shows rotation. The damp overlap at the bottom can face either way, independently of the side fold. After base peel it rides up a flute in one direction and bunches against it in the other. The height of the hem shows which way it runs. The guide releases once the foot clears the flute.
- A stripe across the crown shows strain from either a binding fold or a twisted foot. The wet paper has its own hidden twist strength. A broad patch shows pressure on the crown. Its dent load varies independently of its width. A narrow streak shows upward slip of a loaded pad against the skin. A partial return removes only the slip retraced. The remainder persists until full return or unloading.

Amber marks warn at 55% of the damage limits and linger for two seconds as strain eases. The close side camera shows the crowns above the door. Red marks represent permanent damage on rigid geometry. A mark stays red even if another failure occurs in the same place.

## Acceptance

The five stages are keeper parked, pan supported on the door, first muffin cooling, all six cooling and final inspection. The pan must land by the first base peel. The pan and muffins must finish released and still on their supports. Damage, burns and drops fail inspection. The instruction describes the operating limits and the warning signs for variable material strength.

## Assets

The kitchen, oven, pan, muffins, keeper and cooling rack are authored geometry under CC-BY-4.0. The platform supplies its Franka, station and indoor lighting assets.
