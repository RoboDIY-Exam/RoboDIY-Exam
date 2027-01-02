# Gas chromatograph inlet: septum, ring nut and glass liner

| Field | Value |
|---|---|
| Setting | Analysis laboratory, one fixed-base Franka Panda |
| Simulation | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| Budget | Four prints at 60 s each, 1200 s simulated time |
| Author | Yunbei Zhang |

## Scenario and goal

Service the cooled inlet of a gas chromatograph. Replace the worn septum and brown glass liner, collect the old parts and leave the inlet holding carrier-gas pressure. The instrument sits in a lab bench. The cap, septum, brass ring and glass share a recessed well. A rack holds the blue replacement between two spare liners. The bench also holds a dish, a mat, a yellow bin and a glass beaker.

The job models cold service of a split/splitless inlet. It represents adhesion of aged silicone to brass, graphite baked onto glass, a ground quartz rim, a soft thread start and a pre-slit septum. The slotted carrier and the service panel belong to this fixture. Its damage limits are calibration values for this task.

## What can be seen and felt

The wrist senses normal force and torque. Jaw travel shows when a grip meets resistance. On the service panel, separate scales show pressure, material strain, squeeze, net side load and net downward load. The last three measure both service liners and show the higher reading for each load. White pointers show live readings. Blue markers retain each command's peak through the next camera inspection. Amber starts at 55%. A permanent overload or tear pins the main strain pointer in red while a short pointer shows live strain. Three amber flags identify strain in the old rubber, the loaded replacement septum and the bound glass. They stay lit for two seconds after an early warning. The squeeze scale is calibrated to the batch of tubing. The glass rim, a ring slot and the floating sleeve carry witness marks.

The arrangement, initial angles, rack orientation, spare order and exposed glass length vary. The thread torques, ring runout and registration, direction and travel of peel, rubber strength, residual adhesion, seal friction and depth, ferrule opening and fracture limits are hidden. Glass wall strength, cap take-up, coring travel, facing relaxation, tear limit and sealing range also vary. Neither observation mode reports these settings.

## Mechanics

All eight workpieces are dynamic under gravity. The arm acts through contact or the platform's suction fixture. The scene declares its fixture joints under `/World/Cell/Mech/` in `DECLARED_JOINTS`.

- Each nut couples to a spindle with a friction drive and a closing stop. Torque falls after breakaway. At runout the coupling releases. The nuts do not rise along a helix. A sprung coupling centres an upright nut when its thread catches in the seat. The cap requires a threaded ring and holds it from turning.
- A unilateral limit supports an unregistered ring on the first brass crest. The female thread is on a friction-held sleeve keyed to the baked graphite. The sleeve can turn while the glass is bound and retains its position after release. Its scribe shows the shift. The ferrule and crest joints represent this coupling. Engagement allows a visible drop. Loaded rotation against this flank can roll the thread.
- An elastic joint holds the grey septum to the moving collar. The crescent and central patch have separate failure limits. The direction of displacement affects strain. A tear frees the bulk disc and leaves residue in the gas path.
- A spring joint represents the ferrule's torsional and axial resistance. Its retaining lip has a clearance arc. Sliding toward the opening takes less torque than wedging against a flank. Sustained winding or tension under direct load can crack the glass. A separate friction drive acts near the bottom seal with slight hysteresis at its edges.
- The bottom seat and rubber use compliant contact. The bore uses a matching collider setback and rest offset to keep the glass stable. The supported rim responds to the measured tool forces on the glass.
- The cap spindle loads the replacement septum. Its facing stores twist and relaxes with time. This fixture has a slotted backing insert beneath the seat face in the brass collar. Two blue sectors show its bearing lands. The slit is marked on both faces of the white disc. An unsupported lip bends into the port under compression and can split permanently. The spindle load and relative poses drive this material model. The pressure tester charges on cap contact with the stack assembled. Once isolated, it loses pressure outside the sealing range or if the seal path is damaged. Damage changes the material state. The parts keep their bulk collision shapes.

## Access and risks

The deck surrounds the recessed cap. Wall clearance changes down the well. Printed parts are rigid. The glass has increased mass for numerical stability and a solid lower section representing packing. Real glass and thin printed parts can behave differently. Settling under load can continue after the hand stops.

## Stages and success

The [operator instructions](instruction.md) give the limits. Each stage must be reached in order.

1. **Inlet open.** Both nuts clear together, old septum in the bin, skin peeled and seat clean.
2. **Old liner collected.** Ferrule released, glass intact and set down in the beaker. Its lower end must be inside at final release. The fall limit applies to any free fall into the beaker.
3. **Blue liner seated.** Lower end on the seal, aligned and upright, with the rim intact.
4. **Inlet reassembled.** Both nuts removed and refitted, ring tight and thread intact, white septum flat in the collar with its slit supported.
5. **Done.** The replacement septum is intact and compressed within its sealing range. The isolated pressure holds. All final placements persist through the hands-off interval with the installed parts still and suction off.

The glass load limits, blue liner free speed, spare movement and load limits, floor contact limit and physics integrity apply across the job. Opposing jaw pushes count separately for squeeze. Sideways and downward glass loads include friction.

## Assets and licences

The bench, instrument and parts are authored for this scene under CC-BY-4.0. The platform supplies the Franka, lab backdrop, SimReady stool and bin, and NVIDIA sky HDRI.
