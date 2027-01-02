# Open and plate an oyster

| Field | Value |
|---|---|
| Setting | Kitchen preparation station |
| Robot | Two Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics |
| Print allowance | Three prints shared between the arms |
| Author | Yunbei Zhang |

## Scenario

A dry training oyster sits cup-down in a wooden block. The shell bin and the plate nest receive the two valves.
The block and plate positions vary. Inside, a pale muscle attaches to each shell. The attachment sites and
their resistance vary independently. The far end of the lower scar is hidden.

## Goal

Serve the oyster loose and intact in its cupped lower shell, with the lid in the shell bin.

## Mechanics and risks

The five moving bodies are the cup, lid, meat and two white scar edges. The declared joints under
`/World/Cell/Mech/` model the ligament and muscle attachments.

- `Hinge` lets the ligament peel when the lid opens far enough.
- `upperLink` and `lowerLink` join the meat to the shells until their respective cuts finish.
- `upperShear` and `lowerShear` guide the white edges. A partly cut edge springs back. The cut holds its
  progress. The lower edge jumps free at release. Its guide also supplies the resistance of the thin pocket
  beyond the cut.

The fragile bill lips can chip under an opening load. The wrist feels the reaction as a lip takes the load.
The amber flakes and the exposed pocket can also chip. The long sides of the cup can split under a squeeze
even when the jaw forces balance at the wrist. The meat bruises under pressure and tears if stretched.
The dark fringe can catch either end of the cup during handling. The narrowing gap is visible.
Damage is permanent. The rigid replica retains its shape.

## Acceptance

Open the bill on the block. Support the lid during the upper cut. The freed lid must open farther while
the meat stays down, then rest in the bin. After the lower cut, the meat must slide in the seated cup.
Serve it intact in the nest. All five parts must settle clear of both arms and tools.
The work order and load limits appear in the [instruction](instruction.md).

## Stages

Bill open on block → lid released into bin → meat slides free → done.

## Assets and licences

Procedural room, fixtures and surrogates by Yunbei Zhang, CC-BY-4.0.
The Panda models and tool stations come from the platform. Lighting uses
the NVIDIA Indoor/surgery_4k.hdr sky supplied with Isaac Sim under the
NVIDIA assets licence.
