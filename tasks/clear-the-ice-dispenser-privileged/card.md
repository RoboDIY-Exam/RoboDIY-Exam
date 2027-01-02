# Clear a jammed ice dispenser

| Field | Value |
|---|---|
| Setting | Unplugged ice bin on a kitchen counter |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1 with PhysX |
| Tool allowance | Up to two prints |
| Author | Yunbei Zhang |

## Scenario

A frosted crescent is caught between a rotary paddle and a spring-loaded stripper. The other piece waits on a slide in a clear hopper. The drive has play. Its pointer shows the paddle angle, and a needle shows the load on the stripper. The hood hides the trapped tail. Windows expose the ends of the crescent.

Access to the recessed drive and the sides of the well is narrow. The wet ice can slip. It has a tapered, fissured waist. Its two sides vary independently. Direct pressure on one tip or pressure from opposing jaws can crack it. The narrow web under the wide slide handle can split under a twisting load. The ice tips and the handle caps whiten under load. Their colour fades after unloading. A short push or two brief overloads close together can cause permanent damage in less than 0.1 s, before the next camera view.

The fork edges, the pointer tooth and the guide rib on the handle are visible. A blocked fork resists motion. The outlet insert and drive stop vary together. The chute gives a view of the falling reserve. The drive, tail, stripper, fork and slide edge each have a load limit in the service instruction.

## Service stages

| Stage | Accepted work |
|---|---|
| Stripper unloaded | The needle returns to the stripe while the jam is still in the well. |
| Crescent recovered | The whole piece clears the lip through the unloaded well and rests in the red dish. |
| Pocket loaded and slide closed | The reserve waits on the shut slide until the empty paddle indexes forward. The slide opens at blue and closes there with the whole piece seated. |
| Reserve dispensed | The closed-slide paddle sweeps the reserve forward through the outlet and into the cup. |
| Done | The bin is back at blue, unloaded and shut. Both pieces rest in their vessels. The hand is clear, all parts are intact and the room floor is clear of dropped ice throughout. |

## Mechanics

The declared joints are the paddle bearing and the hub's lost-motion joint under `Drive`, the prismatic spring under `Stripper`, and the feed joint `Slide`. The slide spring acts on its nearest seat. The fork, blade and stops act by contact. Both ice pieces are free rigid bodies. The ice and handle surfaces change colour under load. Real contacts determine the loads. Damage is recorded for the rest of the episode.

## Assets and limitations

The bin, vessels and ice are procedural assets under CC-BY-4.0. The robot, station and indoor lighting map are supplied by the platform under their respective licences. The ice has faceted collision surfaces. Strengths are engineering assumptions for damaged ice and cold moulded plastic. Fracture, melting and flowing water have no animation. The private package contains the reference program, designs and controls.
