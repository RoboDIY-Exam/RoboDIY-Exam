# Calibrate a slip clutch

| Field | Value |
|---|---|
| Setting | Industrial packaging test bench |
| Robot | One fixed-base Franka Panda in Isaac Sim 5.1 |
| Clock | 840 s including 60 s per print |
| Printer | Two designs per episode |
| Author | Yunbei Zhang |

## Scenario

A labelling-machine take-up drum slips on its shaft when the friction pack reaches its torque limit. White marks show the drum and shaft angles. A dial shows live torque and retains the peak. The service guard restricts access to the drum and the adjuster.

## Declared mechanisms

The base is bolted down. Eight moving links retain gravity and their original joints. The fixture joints are under `/World/Cell/Tester/Joints`.

- **Bar and Pack.** Concentric revolute joints connect the shaft to the stand and the drum to the shaft. Shaft deflection loads a torsion spring. A zero-speed drive limits pack torque according to the lining friction and actual spring compression. The dog array can start anywhere within one tooth pitch. The pack’s spring-steel thrust washer carries axial tool load on the drum. A sustained downward overload flattens it and shortens the preload stack by 0.45 mm. The pack drive then slips at a lower torque at that setting. The stationary guard carries its own load.
- **Adjust and ThreadTravel.** The face ring advances a spring-loaded sleeve through a screw. A formed spring insert supplies prevailing torque under service preload. The strength of the folded pocket walls and the drag from the insert vary with its stock. Each blind pocket has two walls. Their resolved tangential contact loads are measured separately. A rolled edge wedges under the stationary cover and arrests the Adjust joint at its damaged position. The stand position and drum orientation vary. The initial preload and lining friction are hidden and affect the measured breakaway.
- **TabSlide.** The lock carrier slides between two spring detents. Shims inside the guide set the upper detent height. Its keeper stiffens at the end of travel. Pulling the carrier beyond the keeper’s elastic travel strips it and releases the carrier back to the lower detent. Its tongue captures the nearest notch. Side load includes both direct pushes and the notch reaction. A bent operating ear leaves the detent at its last setting.
- **Pointer, Needle and ResetSlide.** A damped black pointer follows shaft deflection. The red follower retains its peak. A two-track face cam on the red spindle sets the sprung peg’s lost motion. A pawl indexes it on full return after a successful trip. The pickup depends on the track and spindle angle. A catch retains the active shoulder during the press. The fork adds stiffness at pickup and arms the needle catch within its elastic range. The pawl’s return spring comes to bear as the catch arms. The needle drops on return. Excess travel sets the fork and disables further resets.
- **Dial warnings.** Two strain switches monitor tangential load on each unsupported dog lip and side load on the engaged tab. The amber lens indicates lip load and the blue lens indicates tab load. A violet strain lamp responds to flex in any one adjusting-pocket wall. All three lamps hold until the needle resets. A separate fork window turns yellow at pickup and white when the pawl is armed. The white witness stays visible until the next press. The lenses have no contact surfaces.

## Work order and acceptance

| Stage | Evidence |
|---|---|
| Initial breakaway measured | An unloaded-to-unloaded stroke at the original released setting drives the drum at least 5° ahead of the shaft. Unloaded means within 0.05 N·m of zero. |
| Adjustment proved and locked | A fresh unlocked reading at the changed setting falls in the 0.78–0.86 N·m band. The lock seats in a notch. |
| Done | Both fresh locked proofs pass at that notch. The last second is unloaded and still, vacuum off, with hand and tool clear. All parts retain gravity and their declared joints. |

## Service limits

Each limit uses a sliding 0.1 s median. Separate jaw loads add. More than 16 N downward on the drum sets its thrust washer. More than 13 N tangentially chips a dog lip. The lip warning comes on at 7 N. The steel tab bends above 11 N sideways against a notch. Its warning comes on at 6 N. The lock carrier's brass ear folds above 15 N of contact load. An upward pull more than 0.45 mm past keeper contact strips its keeper. Excess tangential load on any one adjusting-pocket wall rolls the liner. Excess loaded travel past pickup sets the reset fork. The violet lamp and white witness show reversible strain before those parts reach their individual ratings. These are permanent service failures. The rigid surface meshes retain their shape.

## Assets and licences

The authored bench and tester geometry are CC-BY-4.0. The maintenance bay uses the platform's SimReady props, floor and wall textures and Poly Haven warehouse HDRI (CC0). The Franka Panda and printer station come from the platform.
