# Cleave a silicon coupon

| Field | Value |
|---|---|
| Setting | Materials laboratory |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 |
| Fabrication | Open set, three prints |
| Author | Yunbei Zhang |

## Scenario

A failure analyst needs a clean fracture through a blistered test via. The silicon coupon lies flush in a covered shipping nest, with polished ends. A raised ring marks the blister, gold ticks mark the streets and green lines bound the solid web. A retaining lip and cover limit clearance. The other stations are a scribing bed, a guarded breaker with compliant rests, and two rimmed trays with hard inserts.

## Declared mechanisms

The three street joints and the two joints of the captive diamond slide are declared under `/World/Cell/Mech/`.

- Four dynamic strips represent the coupon. Opening moments come from gravity and contact forces on both sides of each street, including support reactions. A complete starter weakens that street. Fracture releases its joint permanently.
- The slide and the point have separate physical spring drives. A cam changes the point spring rate along the stroke. The wrist feels the reaction at the drive. A preloaded leaf on the existing barrel drive snaps over when the point bites and resets at lift-off. Its real change in reaction reaches the wrist. White shows locating pressure, green remembers the bite until lift-off and amber records overload. Glints show the length of the starter and the exposed facet.
- The nest light follows section height before withdrawal. It lights just below the physical lip and clears after the coupon lowers or leaves. The cassette accepts a deep or shallow keeper. The breaker rib, rests, sight marks and exposed index move together when the insert is fitted.
- A loaded diamond can slip sideways as the slide settles on a straight-down touch. This can scratch the silicon before the green bite light comes on. Edge chips and cap cracks depend on contact loads. A contact across a web boundary counts in proportion to the pressure borne outside. A hard landing can damage a section or either lower corner of a fresh edge, including during rocking on an insert. The inserts, rims and shields have physical contact surfaces. The platform handles suction.

## Stages and acceptance

1. **Coupon on bed.** Withdraw the coupon flat and release it fully on the bed.
2. **Starter on blister street.** Complete the inward cut on the selected street and expose it on the bed.
3. **Cleave over rib.** Open only the blister street while supported over the rib. Relieve the load in time.
4. **done.** Leave both pieces intact apart from the intended cleavage, seated face up and free in their assigned trays.

The work order gives the operating limits. All six moving bodies remain under gravity. The record must retain the intact street joints and show no undeclared joint, residual suction or direct repositioning of a part.

## Variation and limitations

Fixture positions, blister location, solid web location, keeper and cover clearance, cutting band, spring response, rib setting and scored breaking strength vary by episode. Each tray insert is shimmed independently. Fracture is confined to the streets. The model represents damage by measured contact and motion. It does not resolve individual membrane stresses, microscopic spalls or crack propagation. The strip inertias and tip footprint support stable contact at the seams.

## Assets and licences

Procedural task geometry and laboratory furniture, CC BY 4.0. The platform supplies the Franka, tool station, NVIDIA SimReady stool and bin, and the Poly Haven surgery HDRI (CC0).
