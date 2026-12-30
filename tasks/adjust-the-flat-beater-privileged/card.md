# Adjust the flat beater of a stand mixer

| Field | Value |
|---|---|
| Setting / robot | Kitchen appliance service bench, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, 240 Hz physics |
| DIY | Open tool design, three prints maximum |
| Hidden properties | Stop crown clocking, bayonet entry depth and internal cam profile, bowl mounting height and inclination, tightest mark |
| Author | Yunbei Zhang |

## 1. Scenario

An unplugged tilt-head mixer needs its replacement flat beater fitted to the shaft. The service head has a bayonet guard with an inspection window, a handwheel and a latch lever. A cutaway in the fitted bowl exposes its measuring surface. Two steel feeler leaves have witness lines and sprung pickup tabs.

**Declared mechanisms**

- A sprung bayonet joint guides the hub on the carrier. The pin restrains rotation at the entry lip. Inside the cross-slot it bears on the formed spring-metal bridge of a bayonet insert, opposite a sprung retainer. The track can rise, stay level or fall before the drop pocket supports the beater. A downward pull on the bridge can tear it, and excess lift ejects the retainer. An off-centre lift or twist can break the ear at the lip. Any of these failures releases the joint permanently.
- A hinge with an over-centre spring holds the head up or latched. A revolute carrier and spring detents index the wheel. The recessed screw has thread friction and end seats. Excess pressure on the lips of the slotted crown folds them and uncouples the height adjustment. The intact screw sets the height of the guided head stop.
- Each free leaf has a sprung slide at its tab. The blade can rest on the bowl while the tab indicates applied push. The toe, blades and bowl interact through rigid contact. A chipped toe shows a scar.
- The visor senses direct contact between the enamelled toe and the bowl bed or rim under the latched head. Its amber square shows pressure. Its red bar remembers a turn under load until the head is raised and the stop backed off. A blue light warns of torque at the entry lip until the beater is released. A white bar lights halfway through the retainer spring’s travel and stays on until it unloads. A pink bar shows bridge deflection and a green bar shows arrival in the pocket.

The task declares the hinge, bayonet, carrier, stop slide, thread and tab joints. The workpieces have gravity and dynamics throughout the episode.

## 2. Goal sentence

Fit the replacement beater and set its clearance to the fitted bowl.

## 3. Design intent

A fit that looks seated must support the released beater. A gap that looks adequate at one mark can close at another under the latch load. Both leaves give a physical test of the final setting.

## 4. Why the stock gripper fails

The guard surrounds the hub. The screw sits in a recess and the leaves enter the bowl through a cutout.

## 5. Tool structure

The tool set is open. Each new print costs 60 s of the 960 s episode budget. An existing print can be remounted.

## 6. Reference solution

The maintainer package contains the program, printed designs and controls.

## 7. Success predicates

The released hub hangs on its pin. All four marks are surveyed under latch load before the raised-head adjustment. At the final latched setting the thin leaf passes to its line at each mark and the thick leaf stops short at the minimum under a light push. Both leaves clear the final hand turn and the beater hangs still after release. The ear, bridge, retainer, screw crown and enamel must survive. A moving contact requires a stop within the stated travel and relief before the job can finish. The service instruction gives the limits.

## 8. Stages

1. Hub hanging in pocket.
2. Latched sweep surveyed.
3. Stop adjusted and head relatched.
4. Done.

## 9. What varies between seeds

Mixer placement, initial screw slot orientation, entry depth, internal bayonet track slope and the bowl's mounting height, inclination and tightest mark vary. Public seed 11.

## 10. Assets and licences

The mixer, bowl, gauges, mechanisms and workbench are locally authored. The warehouse bay uses the platform's procedural wall texture, Poly Haven concrete floor and warehouse HDRI (CC0), and NVIDIA SimReady shelves, totes and drums under the Isaac Sim additional materials terms. The Franka and printer station come from the platform.

## 11. Risks

The cross-slot bridge models the thin roof of a bayonet cam track. A pull into that roof can tear it before the pin reaches the pocket. Axial overtravel in the opposite direction can eject the retainer. A misaligned press can fold the spring crown. Excess pressure against the bowl can chip the enamel, including through a trapped gauge. The thresholds are service-model assumptions. The wrist senses force and torque at the flange. Side load during a lift can twist the ear about the shaft. The blue light shows this load even when the hand keeps its angle. The sprung tabs show gauge load.
