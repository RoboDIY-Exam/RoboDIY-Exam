# Load a stemware rack

| Field | Value |
|---|---|
| Setting and robot | Countertop dishwasher, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz, TGS |
| Printing | Up to two PA12 or TPU95A designs |
| Author | Yunbei Zhang |

## Parts and mechanisms

Two free rigid glasses start bowl down in a slotted drainer. The rear saddle takes the blue wine glass and the front saddle takes the amber flute. A parked spray bar spans the rack at wash height. The appliance and drainer positions vary in x and y. Saddle spacing, bracket inclination and the two foot diameters also vary. The closer pair of saddles uses a carrier with less preload. The ribbed feet cannot hold a vacuum seal.

Each pressed glass foot has a flat inboard bearing face. At the perimeter two opposed white arcs have a 1.6 mm land. A dark diameter line identifies the centres of the arcs. The unbanded sections taper to 0.85 mm. A single convex foot collider carries both profiles. Each glass has its own orientation of the two arcs.

The declared appliance joints are under `/World/Cell/Mech/`.

- The rack slides into the dishwasher. A vertical follower lets its shoes ride up a ramp onto the wash rails. A keeper under the slide meets a replaceable rail clip after the crest. Its two retaining tangs sit beneath a fixed channel cover. A compliant contact models their flexure. The clip position and tang strength vary. The rack stalls and wrist resistance rises at contact. The shoes have no rolling joint.
- Each comb and saddle tilt together on a sprung carrier. A spring-loaded pawl slides over physical teeth inside a shroud. A continuous sector supports the nose between teeth. The carrier preload and the pawl travel are hidden. Loaded saddle height, the visible stripe and resistance at the wrist reveal their effects. Bearing clearance is modelled by filtering contact between neighbouring links and between the rotating frame and basket.
- The spray bar and hub share a damped vertical bearing. A spring-loaded click on a vertical guide bears against eight physical face teeth. The tooth ramps and backlash vary with the installed cartridge. The white cap shows the click rising in the hood window. In the blocked direction the steep tooth face loads the click. The click guide and rotor bearing are declared appliance joints. The glasses, rack and rotor interact by contact. No joint holds a glass.

## Acceptance

| Stage | Required state |
|---|---|
| Both stems seated | Rims within 4 mm of their pivots in the saddle plane and within 1 mm of that plane all around. Each pair of pads supports at least 0.15 N in total. Stems within 5 mm of the slot centres at the combs. |
| Combs set for clearance | Both tabs down, stripes within 0.7 mm of their marks. At least 3 mm between the glasses along x. The feet clear the underside of the bar at wash height, allowing for the remaining rise when the rack is out. |
| Rack home | Glasses still seated, locked and clear. Rack within 1.5 mm of its stop and 2–4 mm above the loading rails. |
| Done | A clean 360° turn in the free direction. All settings held with the hand and tool clear for the final 1 s. Each moving part stays within 1 mm and 1° of its starting pose. |

Stages count in order and may coincide. Fixed surfaces may be touched. Only the rotor may be touched among the moving parts until the final hold. An attachment, a prohibited contact, a brush between a glass and the rotor or loss of a required setting interrupts the proof. Another turn can count after correction. Gravity and the declared joints remain active.

## Damage and visible warnings

Either saddle can chip a rim above 12 N on one padded wire or break a stem above 9 N sideways at the slot. A foot cracks above 6 N against the rotor. Each foot has its own strength. The whole bead and its thinner ground sections can chip under in-plane squeeze from both jaws. The same amber light warns for either. Side load above 4 N at the engaged tab eye shears the tongue. An outward pull above 8 N under a rung at the travel stop tears the keeper. The replaceable nylon clip splits if the slide keeper overloads it. The clip has its own amber light. Load above 2.4 N between the ratchet wheel and click shears the click. Each service rating uses the median net normal load over 0.1 s.

Seven lights on the jamb show rim, stem, foot, bead, tab, rail clip and ratchet loads. Amber marks early strain and persists for 5 s after unloading. The last four latch red on damage. The rigid bodies keep their shape after fracture. The verifier records the first overload on each feature.

## Assets and licences

The authored geometry and kitchen are CC-BY-4.0. The lighting environment and Franka are platform assets.
