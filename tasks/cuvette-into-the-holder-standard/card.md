# Run a spectrometer measurement

| Field | Value |
|---|---|
| Setting | Laboratory bench, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1 with PhysX |
| Equipment | Stock fingers and a printer, up to four prints |
| Author | Yunbei Zhang |

## Scenario

A spring-latched lid covers the blank in the sample port. The filled quartz sample stands in the rack beside a loose PTFE stopper. The red method card gives the required filter number. Exchange the cells, seal the sample, select the filter and start the measurement.

## Handling and indications

The socket and spring rail must engage together on both lid strokes. The rail catches a released lid. The blank resists lifting until its retaining spring releases. Loads from both jaws count, even when little force reaches the wrist. The jaw opening and the yellow load strip along the method card show strain on the blank. Both cells are fragile during descent.

The sample floor is out of sight. At the seat, travel stops and wrist load rises. One corner of the rim carries a raised glass vent. The collar has a matching relief. A collar standing high or an early contact at the rim warns that the vent is bearing load. A click marks the seal. Each filter has a metal rim around an exposed glass window. Its height is felt inside the rim. The yellow strip by the wheel display warns of contact load on the glass. The metal can carry the detent load. The display shows the selected position.

The three start wells look alike. Two contain spring-return contacts wired in series. The third holds a calibration leaf. The front panel repeats the triangular layout. Each amber pilot shows one closed contact. Red warns of excess leaf load or diaphragm travel while the part can still recover. The green lamp shows that both contacts have stayed closed with the assembly in place.

## Stages and inspection

Lid open → blank in the rack → sample seated → stopper home → filter set → lid latched → measurement started → done.

The cells must be supported and aligned, the blank in an originally empty well and the sample's clear faces along the beam. Leave the assembly released and still. The operating limits and final tolerances are in the operator instruction. A spill, chipped lip, broken cell or damaged switch fails inspection even when the instrument reaches green.

## What varies

Rack and instrument poses, starting well, window direction and method number vary. The holder depth, vent corner, release and seating loads, individual filter window heights, detent resistance, working switch pair and individual operating heights are hidden.

## Declared mechanisms and physical limits

The lid and its toothed release rail ride on CoverSlide and LatchSpring. BlankLeaf retains the blank until lifted. StopperSeal guides the sliding collar and changes its rest length at the click. VentBond holds the glass lip on the sample rim so that its contacts can be measured separately. Overload removes the chipped tip from view and collision.

WheelDetent sets the wheel's spring equilibrium at each detent. FilterMount gives the optical carrier the axial compliance of its retaining spring. Contact positions distinguish the individual glass windows from one another. Each cracked face carries a visible mark. A chipped window fails optical inspection even if the wheel still indexes. ButtonSpring, ButtonSpringB and ButtonSpringC guide the returning cartridges. The two switches close according to plunger travel under load. The panels read the simulated contacts. A load strip and pilot lights have no collision shapes. Apart from the chipped vent, fractures, permanent set and spillage are recorded for inspection. The model uses rigid parts under gravity and omits loose fragments and fluid flow.

## Assets and licences

The bench, instrument, workpieces and rack are authored assets under CC-BY-4.0. The laboratory backdrop and Franka come from the platform. The indoor HDRI is from Poly Haven under CC0.
