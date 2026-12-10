# Unplug the charger behind the desk

| Field | Value |
|---|---|
| Setting / robot | Home: a home office, a wooden desk against the wall; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (long TPU fingers `longfinger`); 1 tool change |
| Hidden property | the charger's pull-out force (20–30 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A home office (visual: oak floor, bookcase, window, chair). The robot stands on an 8 mm riser plate on a wooden desk
(top z = 0.78, 30 mm thick; x −0.40…0.62, y −0.45…0.75); under the desk's back edge a back panel (x 0.602…0.62, z
0.30…0.75). The wall's face is the plane x = 0.68: the gap between the desk and the wall is 60 mm. On the wall behind
the desk, 150 ± 10 mm below the desk top, a white double socket plate (152 × 86 mm, 10 mm proud of the wall) at y = 0.06
± 80 mm has two outlets 76 mm apart: in one a plug-in phone charger (26 deep × 44 wide × 56 mm tall, 90 g; soft-touch
plastic μ 0.9 with friction combine mode min, so a pad grips with the lower of the two materials' frictions; its two
pins visual), in the other the desk lamp's plug (34 × 36 × 40 mm, static) whose cable runs down the wall. A cork mat
(150 × 150 × 4 mm) lies on the desk at (0.40, −0.24) ± 20 / 30 mm; a monitor, a keyboard, a mug and a desk lamp stand on
the desk (visual). Tool station at (−0.02, −0.60), beyond the desk's −y end.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Retention/`; both world → charger at its plugged pose, the
frame's x axis = the wall's normal): `plug_grip`, a breakable D6 joint that resists only the pull-out (transX limit
[0, 0.02]; the other axes free); PhysX breaks it when its constraint force exceeds the hidden pull-out force.
`plug_pins`, the pins in the outlet: transX [−0.016, 0], every other axis locked; once the charger is 16 mm out the
scene switches it off (one declared joint state change, listed in `audit.json`) and the charger is free.

## 2. Goal sentence
"Unplug the phone charger from the wall socket behind the desk and set it down on the cork mat on the desk."

## 3. Design intent
Reach through a narrow gap: the hand is wider than the gap and the stock fingers are far too short, so the tool must be
long and thin, and must keep the hand clear of the wall while its pads are on the charger (an offset along the finger's
width); its grip, derated by the printer for long fingers (70 N × 60 / tcp_z), must still carry an unknown pull, which
asks for a high-friction material.

## 4. Why the stock gripper fails
The hand (63 mm wide) does not fit the 60 mm gap, and the stock fingers reach only 47 mm below the hand: with the hand
on the desk's edge their tips stay about 90 mm above the charger, so they close on nothing (`controls/stock_only.py`).
The same long fingers printed in PA12 (`controls/wrong_tool.py`, `longfinger_pa12`, μ 0.4) reach the charger but carry
only about 17.5 N of pull: less than the socket holds on any seed; the pads slide off and the charger stays in.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `longfinger`
(TPU95A finger pair: a short stem under the hand, a dogleg that moves the finger 22 mm along its width, then a 16 × 6 mm
bar down to 206 mm below the clamp; TCP at 192 mm on the hand's axis; 21.9 N per jaw). One tool change, one print. Wrong
designs: fingers shorter than ~185 mm (the hand or the dogleg would hit the desk), fingers on the hand's axis (the hand
hits the wall), PA12 (its grip does not carry the pull), bars thicker than ~25 mm along x.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `charger_unplugged` | the charger's pins left the outlet (it came 16 mm out) at some time |
| `charger_on_mat` | its centre inside the mat's footprint and above it; its lowest point within 3 mm of the mat's top |
| `released` | no robot/tool contact with the charger (> 5 mN), no vacuum hold, in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no charger–floor contact > 0.5 N |
| `physics_integrity` | the charger dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Charger out of the socket → charger above the desk (its lowest point 5 mm above the desk top) → charger on the mat →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(24000 + seed)`): the socket plate's place along the wall (± 80 mm) and its height
(± 10 mm), which outlet holds the charger (the lamp's plug in the other), the mat's place (± 20 / 30 mm). Hidden: the
pull-out force U(20, 30) N.

## 10. Assets and licences
The room, the desk, the socket, the charger and the mat are authored by the scene (this repository, CC-BY-4.0); the
station is the platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The socket's grip is a breakable joint (PhysX measures its constraint force each step) and the pins are a sliding
joint switched off at their end; the pins and the outlet's contacts are not modelled as geometry; the cable of the
lamp's plug is visual.
