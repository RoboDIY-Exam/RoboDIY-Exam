# Dispense tablets from a blister pack

| Field | Value |
|---|---|
| Setting | Hospital pharmacy training bench |
| Robot | One Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, TGS at 240 Hz |
| Author | Yunbei Zhang |

## Scenario

Press the two marked placebo tablets whole into their matching cups and return the cups and press to their marks.

A press above a single chute serves two colour-coded orders. The silver pocket between them
must stay sealed. Each cup is a thin thermoformed shell with fragile inner corners.

## What varies

The press and nests move between scenes. Tablet seating, rib slip, dome collapse, foil
strength and the pull of the folded backing vary independently between pockets.
A crease can change the direction of the pull even if the tablet still looks centred.
A buckled dome can cover intact foil. The chute is visible from the side.

## Instruments and risks

The window shows the tablet centre and die line, total punch load, dome collapse,
backing tension and permanent creasing. Tension exposes a violet mark on the second
fold. Its position against the die line shows the approximate offset after the pull.
Each amber lamp indicates load on one ledge. The bar below it lights at half the
damage limit. Both can light during a single movement.
The wrist reads the combined force on the hand and tool.

The damage limits are training assumptions for pressed chalk, perforated PVC and
thin polystyrene. Damage persists even when no fragments are visible.

## Success and stages

1. A sealed marked pocket and its matching cup are registered at the press.
2. The first whole tablet is collected in that cup at the landing.
3. The second is collected there. The first filled cup is parked at both the second opening and collection.
4. Both filled cups are parked, the middle pocket is intact and the press is reset. All conditions hold.

Either colour can come first. Each opening requires registration. A tablet in the
wrong cup or a torn middle foil spoils the order. The instruction gives the placement
and load limits. The final arrangement must remain still for one second with the hand
and tool clear and suction off.

## Scoring allowances

The instruction gives the working limits. Scoring allows a small margin for
settling and rounding.

| Measurement | Allowance used in scoring |
|---|---|
| Registration, cup position, silver tablet position and both resets | An extra 0.1 mm on each stated tolerance |
| Cup tilt | An extra 0.1° from upright |
| Whole tablet inside a cup | 0.5 mm at the inner walls, floor and rim height, including when the tablet tilts |
| All five damage limits | An extra 0.0005 N |
| Final hold | At least 0.9999 s |
| Motion during the hold | Up to 10.5 mm/s and 0.105 rad/s for each part |

## Physical model

All workpieces are dynamic under gravity. The declared D6 joints under
`/World/Cell/Mech/` model the strip detents, die slide and sprung ledges, return
punch, tilting domes, tablet guides and foil supports. Contact and spring travel
change the detent and packing seats, soften the dome and tension or crease the
backing. Vertical tablet load on the foil releases the guide and retracts the
supports. Gravity and contact govern the drop. The display has no mechanical effect.
The record includes changes to the joints. All parts must remain present with
their original constraints and no active suction joint.

## Assets and licences

Bench, room, press and consumables are original procedural geometry, CC BY 4.0.
The platform supplies the Franka via RoboDojo (Apache-2.0), tool station and
Poly Haven lighting map `empty_warehouse_01_2k.hdr` (CC0).
