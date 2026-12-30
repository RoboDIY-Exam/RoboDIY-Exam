# Valve service: vent plug, gasket and cover

| Field | Value |
|---|---|
| Setting | Industrial maintenance bench |
| Robot | Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| Tool allowance | Stock fingers and four prints. Each new print costs 60 s of the 1,200 s episode. |
| Author | Yunbei Zhang |

## Scenario and goal

Service a vacuum-line valve. A hex plug sits in a slotted vent pocket beside a flush bonnet. Two captive screws and two hooded shoot bolts retain the bonnet. A soft seat insert carries the old gasket. A hollow replacement with a moulded tab sits on pins in a tray. A scrap bin and a print station share the bench.

## Declared mechanisms

- The plug and the two captive screws have frictional revolute joints and seat stops. The heads turn without axial travel. A fixed joint represents the line vacuum and screw clamp. It releases when the valve is vented and both screws are loose. It holds again when the bonnet is seated and both screws are tight.
- The vent collar carries downward thrust on the head, including thrust from a tool that binds during withdrawal. The pocket wall carries a separate load. The compliant aluminium insert carries direct tool and hand pressure. Each pressure switch drives a guided piston with an orange band and an eight-second peak hold. An amber lens on the vent rim follows the current collar load.
- Unequal screw travel can kink the spring retainer on opening or bend the flange on closure. Two driven pistons on prismatic guides show these loads with white bands.
- Two hooded slides drive bolts on prismatic guides. The spring return and over-centre catches represent concealed linkages. The hoods, slides, noses and bonnet have physical contact. A partial stroke can spring back. A bent leaf records a permanent overload. Each leaf drives an amber flag on a separate guide with an eight-second return delay.
- The strap under the bonnet facing carries the lifting load. An off-centre lift can peel the facing. The paper label interrupts a vacuum seal. Both the label and strap ends can be inspected.
- The sealing land, cuts, ring and moulded tab have collision geometry. Opposing jaw loads can crease the hollow band. The bonnet can cut a trapped tab. Contact loads and measured travel determine material damage. The bodies remain rigid after yielding.
- The three loose workpieces are dynamic under gravity. Printing and tool changes are station services.

## Acceptance

Open the vent, release the bonnet, discard the old ring, seat the replacement, retain the bonnet, tighten the screws and close the vent in order. The repair must remain aligned, latched, released from the robot and still for the final hold. All parts must stay intact and the workpieces must stay off the floor. The service tolerances and installed rating ranges are in the task instruction.

## Variation and sensing

The layout, fastener hands and friction, spring and leaf settings, backing strap, cuts, tab orientation and pressure ratings vary. The cameras show the fittings and indicators. The wrist senses contact and torque. Hidden settings are omitted from both observation interfaces.

## Assets and licences

Valve, bonnet, vent, catches, seals, fixtures and bench geometry by Yunbei Zhang. The platform supplies ambientCG Metal029 (CC0), the RoboDojo Franka (Apache-2.0), NVIDIA Skies `old_bus_depot_4k.hdr` and the visual SimReady props `industrialsteelshelving_a08`, `steeldrum_a03` and `tote_b02`. The NVIDIA assets use the Isaac Sim additional software and materials terms.
