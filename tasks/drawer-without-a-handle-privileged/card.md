# Open the drawer without a handle

| Field | Value |
|---|---|
| Setting / robot | Home: a home office, a handle-less cabinet on the desk; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 drawer hook `drawhook`); 1 tool change |
| Hidden property | the drawer's break-away force (12–28 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A home office (visual: oak floor, bookcase, window, chair, a monitor, a mug, a desk lamp). The robot stands on an 8 mm
riser plate on a wooden desk (top z = 0.78). A white two-drawer cabinet (300 × 400 × 240 mm, 16 mm panels, static)
stands on the desk at (0.60, 0.02) ± 15 / 30 mm, turned ± 8°, its front toward the robot. The cabinet's top panel
starts 20 mm behind the front face. The top drawer (1.2 kg, 260 mm deep) has a lacquered front (μ 0.2) 18 mm thick and
112 mm high, its top 14 mm below the cabinet's top; along that top edge runs a J-pull groove 6 mm wide, 14 mm deep and
300 mm long, 6 mm behind the face (a 6 mm lip in front of it). Tool station at (−0.02, −0.60), beyond the desk's −y end.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the drawer is the link of a fixed-base articulation
`/World/Cell/Mech/DrawerArt`, on a prismatic slide along the cabinet's depth (0…180 mm out) with a damping drive (30 N
s/m: the runners' drag); its collisions with the cabinet are filtered (the slide guides it). The sticking is a breakable
D6 joint world → drawer outside the articulation (`/World/Cell/Mech/DrawerStick`) that holds the slide axis at closed;
PhysX breaks it when its constraint force exceeds the hidden break-away force (the event `drawer_freed` in the trace).

## 2. Goal sentence
"Pull the top drawer of the desk cabinet open, at least 120 mm, without forcing it."

## 3. Design intent
A narrow, recessed pull feature and a hidden stick-slip force: the tool must reach into a 6 mm groove and bear on its
lip, the pull must follow the cabinet's (turned) depth axis, and it must build up slowly past the break-away force
without a force spike; pressing hard on the slippery front instead counts as forcing.

## 4. Why the stock gripper fails
The stock fingertips are 9 mm thick and 26 mm wide: neither fits the 6 mm groove, open or closed. Dragging the front by
friction needs the pull to pass 12–28 N on a μ 0.2 lacquer, so a press of 60–140 N, above the 50 N allowed
(`not_forced`). `controls/stock_only.py` rests the closed fingertips on the lip (5 N) and drags back: the drawer stays
shut. A hook with a 7 mm blade (`controls/wrong_tool.py`, `drawhook_thick`) stops on the groove's mouth.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `drawhook` (PA12
flange tool: a mount pad, a 10 × 10 mm stem, and at its foot a flat blade 3 mm thick along the tool's x, 30 mm wide
along y, 18.5 mm long; TCP = the middle of the blade's lower edge, 60 mm below the flange). One tool change, one print.
Wrong designs: a blade thicker than ~5 mm, one too short to stay behind the lip (< ~6 mm in), a hook that pushes on the
front face.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `drawer_open` | the drawer ≥ 120 mm out at the end |
| `not_forced` | robot/tool contact force on the drawer, median over any 0.1 s of the 30 Hz log, never > 50 N |
| `released` | no robot/tool contact with the drawer (> 5 mN), no vacuum hold, in the last row |
| `still` | the drawer: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above (and ≥ 120 mm out) for the last ≥ 1 s |
| `physics_integrity` | the drawer dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Drawer moving (5 mm out) → drawer open (120 mm) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(35000 + seed)`): the cabinet's place (± 15 / 30 mm) and yaw (± 8°). Hidden: the drawer's
break-away force U(12, 28) N.

## 10. Assets and licences
The room, the desk, the cabinet and its drawer are authored by the scene (this repository, CC-BY-4.0); the station is
the platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The sticking is a breakable joint (static friction is not modelled on the runners, their drag is a damping drive); the
drawer's collisions with the carcass are filtered, so the slide alone guides it; a stock fingertip tilted on edge might
catch a corner in the groove (not seen in the controls).
