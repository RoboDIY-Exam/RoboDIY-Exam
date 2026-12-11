# Pry the back cover off the phone

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench in a service cell; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `spudger`); 2 tool changes |
| Hidden property | the snap clips: how many pairs (3–4), where along the phone, how strong each (15–22 N) |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the chip, reset and memory-module tasks; worktop z =
0.78; the robot on a riser plate). An orange silicone repair pad (200 × 110 × 3 mm, static) at (0.47, 0.06) ± 20 / 30
mm, turned ± 8°, holds a phone face down (static): a frame 151 × 76 mm (corner radius 11.5 mm) with a base 5 mm tall, a
side wall 2 mm thick round the back cover (0.5 mm seam, its top flush with the cover's top) and inside a rim 3 mm wide
and 4 mm tall. The back cover (146 × 71 × 2.5 mm, 30 g, glass μ 0.12 with friction combine `min`, a free rigid body)
sits on the rim; a skirt (3 mm tall, 1.5 mm wall, 0.4 mm inside the rim) locates it sideways, and on its top a camera
island (26 × 26 mm, 6 mm tall) stands 45 mm from its middle. All round, the cover's edge overhangs the rim by 3 mm over a
4 mm slot, reached only through five pry windows in each long side of the side wall (16 mm wide, from 0.2 mm above the
base to 0.8 mm above the cover's underside, at 0, ±25 and ±50 mm along the phone). A grey parts tray (inside 165 × 95
mm, 15 mm deep, static) stands at (0.36, −0.24) ± 20 mm, turned ± 8°. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Clips/`): each snap clip is a breakable D6 joint world → cover
at a point on the rim's top (its middle line, 31 mm out from the phone's axis), which resists only pull-off (transZ
upper limit 0, lower −20 mm; every other axis free: the skirt and the rim carry the cover sideways and downward). PhysX
breaks a clip when its constraint force exceeds its break force.

## 2. Goal sentence
"Pry the snap-on back cover off the phone and put it in the parts tray."

## 3. Design intent
A thin blade that enters a slot the fingertips cannot reach, through small windows, used at every window (where the
clips are is unknown, and one pry frees only the clips near it), then a change back to the fingers to lift the freed
part by its camera island, and a careful placement.

## 4. Why the stock gripper fails
The cover is recessed in the side wall and the fingertips (9 mm thick, 26 mm wide) do not fit the windows; the slippery
glass gives a pinch of the camera island at most about 17 N of pull, less than a pair of clips holds. Pulled up
straight, peeled with the hand tilted, turned, pushed hard sideways and lifted, or pressed into a window, the cover does
not move (`controls/stock_only.py`). A sturdier spudger (`controls/wrong_tool.py`, `spudger_thick`: a 5 mm blade) does
not fit the 4.6 mm windows and never touches the cover.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `spudger` (PA12
flange tool: the mount pad, a 12 mm square shaft 136 mm long, a gusset and a blade 1.6 mm thick and 12 mm wide pointing
along the tool's +x; TCP (22, 0, 150) = the blade's tip, on its lower face) → T00. Two tool changes, one print; more
rounds (a re-mount, no new print) if the cover still holds.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `in_tray` | at the end, its whole footprint inside the tray's inner rectangle (tray frame), its lowest corner within −1…+4 mm of the floor |
| `flat` | at the end, tilted less than 6° |
| `touches_only_tray` | at the end, touching (> 5 mN) only the tray |
| `released_and_still_1s` | in the tray, touching only it and still (< 1 cm/s), nothing attached, for the last ≥ 1 s |
| `not_dropped` | it never touches the bench or the floor |
| `physics_integrity` | the cover dynamic with gravity at the end; every joint on it declared (the clips) |

## 8. Stages
Cover loosened (a snap clip has let go) → cover off the phone (not touching the phone; its lowest corner 10 mm above its
seat, or its centre 90 mm from the phone's) → in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(47000 + seed)`): the phone's place (± 20 / 30 mm) and yaw (± 8°), the tray's place (± 20
mm) and yaw (± 8°). Hidden: the clips: 3 or 4 pairs, spread over 110 mm of the phone's length (± 10 mm each), each clip
U(15, 22) N.

## 10. Assets and licences
The pad, the phone, the cover and the tray are authored by the scene (this repository, CC-BY-4.0); the bay and the ESD
bench are those of the electronics tasks (SimReady shelving, totes and drums); Poly Haven HDRI (CC0). The Franka Panda
is the robot of the platform.

## 11. Risks
The clips are declared breakable joints (they hold only against pull-off), not modelled snap hooks. The windows, the blade
and the cover are thin (4.6, 1.6 and 2.5 mm) against 0.8 to 1.2 mm contact offsets. Two earlier layouts failed in dev
and shaped this one: with the cover's edge exposed, a blade pushed hard against it lifted the cover by friction (a thick
blade then worked as well as a thin one), and closing the jaws on the edges of the thin slippery cover rotated it up and
flung it; hence the side wall with windows and the camera island to pinch.
