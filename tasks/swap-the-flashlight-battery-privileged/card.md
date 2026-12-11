# Swap the flashlight battery

| Field | Value |
|---|---|
| Setting / robot | Electronics service bench in a warehouse bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `cell_cup`); 1 tool change |
| Hidden property | how hard the corrosion holds the dead cell (1.5–4.0 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench of the CPU task (worktop z = 0.78). A flashlight (static) stands head down in a stand (90 × 90 × 15 mm)
at (0.50, 0.04) ± 12 mm, its tail cap off: the head (38 mm across, 45 mm tall), with the contact 40 mm up in it, and the
body tube (24 mm across) up to the rim at z = 0.930; the bore, 17 mm across, runs 95 mm from the rim to the contact
(16 convex sectors; a lead-in widening to 20 mm in the last 2 mm). In it the dead AA cell (a rigid body: 14.5 × 50.5 mm,
23 g, μ 0.45; its + nub 5.5 × 1 mm down on the contact; its flat − end 44.5 mm below the rim). The new cell stands − end
up in a stand (a plate and a ring 18 mm tall, 17 mm across) at (0.46, −0.14) ± 10 mm; a bin (70 × 60 × 45 mm, open)
at (0.62, −0.12) ± 10 mm. All of it is real PhysX colliders.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the corrosion, a fixed joint world → dead cell at its
pose (`/Mech/Corrosion`), breakForce = the hidden hold U(1.5, 4.0) N, breakTorque = the hold × 20 mm.

## 2. Goal sentence
"Take the dead cell out of the flashlight into the bin, then put the new cell in, its + end down."

## 3. Design intent
A deep narrow bore and a stuck part: the cell's top is 44.5 mm down a 17 mm bore, so whatever takes it must be
slender and long; it only offers its flat 14.5 mm end, so a suction cup must fit within that end, yet its lip must be
large enough to hold more than the corrosion (a 13 mm lip holds 8.0 N, a 9 mm lip only 3.8 N).

## 4. Why the stock gripper fails
The closed fingertips are an 18 × 26 mm block: lowered over the bore they stop on the rim; opened round the tube they
reach only its outside (`controls/stock_only.py`). A cup 20 mm across on a 12 mm stem (`controls/wrong_tool.py`,
`wide_cup`) does not go into the bore (and its lip would not fit the cell's end).

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cell_cup`
(TPU95A flange tool: a stem 8 mm across down to 140 mm below the flange, at its foot a cup 13 mm across, its lip 150
mm below the flange, a hollow 9.8 mm across and 6 mm deep; TCP (0, 0, 150) = the lip's centre; it holds about 8.0 N).
At the dead cell's top the hand is 40 mm above the rim. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `dead_cell_in_bin` | at the end the dead cell lies in the bin |
| `new_cell_in` | at the end the new cell's nub within 1.5 mm of the contact, its axis within 1 mm of the bore's axis, tilt ≤ 3° with its − end up |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with either cell (> 5 mN), nothing attached, the new cell moves ≤ 1 mm |
| `nothing_dropped` | neither cell ever falls below the bench's top |
| `physics_integrity` | both cells dynamic with gravity at the end; every joint on them declared; no suction joint left on |

## 8. Stages
Dead cell out (its lower end above the rim) → dead cell in the bin → new cell in → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(97000 + seed)`): the flashlight's place (± 12 mm), the new cell's stand's and the bin's
places (± 10 mm). Hidden: the corrosion's hold U(1.5, 4.0) N.

## 10. Assets and licences
The flashlight, the cells, the stands and the bin are authored by the scene (this repository, CC-BY-4.0); the bay and
the bench are those of the CPU task (Poly Haven CC0 textures and HDRI, SimReady props). The Franka Panda arm is the
robot of the platform.

## 11. Risks
The cells' contacts are not electrical: "+ end down on the contact" is the cell's pose. The corrosion is a breakable
joint: pulled straight up, it gives way at the hidden force; the cup's own suction joint lets go at its holding force
(60 kPa over the lip's area), so a lip under about 9.5 mm lets go before the stronger corrosions do. The suction
joint's torque limit is low (the holding force x the lip's radius, 0.05 N m for 13 mm): a cell pulled up the bore off
its axis rubs the wall and the cup lets go (the first version, with a 15.2 mm bore, lost the cell 6 mm up); the bore
is 17 mm, and the reference lifts slowly, straight up from where the cup sealed (re-centring it on the bore's axis
while the corrosion still held levered the cup off at once). The cells' frames are at their middles (their centres of
mass): the suction joint's frame is the part's, and with it at the nub the hanging cell's own inertia levered the cup
off on the way up the bore.
