# Pull the chip out of its socket

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench in a service cell; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 hooked finger pair `extractor`); 1 tool change |
| Hidden property | how hard the pins grip the socket (pull-out force 10–20 N) |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the reset task: aluminium profile frame, grey-green
ESD mat, worktop z = 0.78; the robot on a riser plate). A circuit board (160 × 110 × 1.6 mm, static) stands on four
10 mm standoffs at (0.46, 0.06) ± 20 / 30 mm, turned ± 15°. Along its x axis, ± 12 mm from its centre, a DIP-28
microcontroller (35.6 × 7.6 × 3.5 mm; mass raised to 10 g and inertia to 1e-6 kg m² for solver stability; μ 0.5) sits
in its socket (38.6 × 10 × 4 mm, with a notch under each end of the chip: 8 mm wide, 3 mm deep, reaching 2 mm under
it). Two more chips in sockets stand 13 mm either side (5.4 mm gaps between the chips), and an electrolytic capacitor
(8 mm across, 12 mm tall) 5 mm beyond each end of the chip. A black anti-static foam pad (80 × 60 × 10 mm) lies at
(0.40, −0.24) ± 20 / 30 mm, turned ± 10°. Tool station at (−0.02, −0.60). The bay around is visual only.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the pins' grip is a breakable D6 joint (world →
chip at its seated pose; transX and transY locked, transZ limit [−0.001, 0], rotations free): it holds the chip's centre
sideways and resists lifting; a chip lifted at one end pivots about its centre; PhysX breaks the joint when the pull
exceeds the hidden force. The pins themselves are visual; "pins bent" is judged from the chip's tilt while it is less
than 3 mm out.

## 2. Goal sentence
"Pull the microcontroller chip out of its socket on the circuit board, straight and level so that no pin bends, and
lay it on the anti-static foam."

## 3. Design intent
A part in a crowded place that must come out level: the tool must fit 5 mm gaps, reach under the chip at both ends at
once (the socket's notches) and lift it evenly against an unknown pull-out force; prying it up at one end bends the
pins.

## 4. Why the stock gripper fails
The fingertips (9 mm thick, 26 mm wide) fit neither the 5.4 mm gaps beside the chip nor the 5 mm gaps at its ends:
lowered across the chip they land on the neighbouring chips (`controls/stock_only.py`). Hooked plates 3.5 mm thick
(`controls/wrong_tool.py`, `extractor_thick`), open far enough for their lips to clear the chip's ends, land on the
capacitors.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `extractor` (PA12
finger pair: on each finger a 16 × 8 mm stem, a neck and a thin plate 5 × 1.5 mm standing 1.5 mm outward of the
gripping plane, 40 mm long, with a lip at its tip that reaches back inward 1.5 mm, 1.5 mm tall; TCP = the middle of the
lips). Open 37 mm the lips clear the chip's ends and the plates the capacitors (1.3 mm); closed gently on the chip, the plates
sit on its ends (about 5 N) and the lips are 1.5 mm under them. One tool change, one print. Wrong designs: anything
thicker than about 3 mm at the ends, a single blade that pries one end.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `out_of_socket` | the chip's underside at least 4 mm above the socket at some time |
| `pins_straight` | it never tilts more than 8° while its centre is within 10 mm of the socket's and its underside less than 3 mm above it |
| `on_foam` | its centre inside the foam's top, tilted < 10°, its underside within 2 mm of the foam's top |
| `released` | no robot/tool contact with it (> 5 mN) in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no chip–floor contact > 0.5 N |
| `physics_integrity` | the chip dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Chip out of the socket → chip on the foam → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(29000 + seed)`): the board's place (± 20 / 30 mm) and yaw (± 15°), the socket's place
along the board (± 12 mm), the foam's place (± 20 / 30 mm) and yaw (± 10°). Hidden: the pull-out force U(10, 20) N.

## 10. Assets and licences
The board, the sockets, the chips, the capacitors and the foam are authored by the scene (this repository, CC-BY-4.0);
the bay and the ESD bench are those of the electronics tasks (SimReady shelving, totes and drums from the image); Poly
Haven warehouse HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The pins' grip is a breakable joint (PhysX measures its constraint force each step); the chip's mass and inertia are
raised; bent pins are judged from the tilt, not simulated.
