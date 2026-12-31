# Set and prove the guarded DIP switches

| Field | Value |
|---|---|
| Setting | Electronics service bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX CPU, 240 Hz |
| Print allowance | Two prints |
| Stages | Guard open, address seated, guard parked, two-pole proof, done |
| Author | Yunbei Zhang |

## Commissioning fixture

The loose aluminium stepper drive carries a guarded DIP address bank and a two-channel service header. The shutter has a handed push-to-release catch and a run interlock. The header models a service adaptor with individually shimmed spring contacts. Each row has a make pilot. A separate lamp records a simultaneous test with the address seated and the guard parked. The fixture uses representative engineering limits.

## Declared mechanisms and indications

The six switch knobs, the shutter and all six header caps are rigid bodies. Thirteen captive D6 slides under `/World/Cell/Mech/` join them to the drive. Robot and tool contact moves them. Each switch slide has a spring detent and an electrical latch. A worn index pawl can hold its knob near an end without changing the contact. Its green lamp shows pawl relief.

The shutter slide models the heart cam, keeper, follower and open detent. Its bearing faces give different wrist reactions. A green lens shows the cam click. The header models spring-return contacts and stamped connector leaves that bend against a backing shoulder. Each cap has its own initial spring rate. When a leaf lands on its shoulder, its unsupported length shortens and its incremental stiffness rises. Each row has two shoulder clearances. The calibrated limit of 0.45 to 0.55 mm applies to further bending after contact with the shoulder. Working plungers keep their initial spring rate and light the row pilot at make. These properties, the guard hand and the worn pawl vary by assembly.

Catch, guide, pawl and header strain are measured relative to the drive. Amber warns at 55% of the respective travel rating. Excess travel can leave a permanent red fault and open the proof circuit. The knob load indicator at the terminal edge responds to the net push from each contacting robot body or tool, adding both jaws. It lights amber at 11 N. A steady overload, or two brief peaks above 20 N within 0.1 s, can break a knob before a move returns. Its red lamp stays lit after release. The knob stays on its slide. This mechanical failure is independent of the address proof circuit.

The drive, shutter and test block must be released and stable at the end. The operator can see the marks and lamps in the cell cameras and feel contact through the wrist. Privileged observation also gives visible geometry and indicator states. The catch stroke, internal contact settings and individual strain limits are hidden in both modes.

Authored drive, fixture and programs by Yunbei Zhang, CC-BY-4.0. Bay shelving, totes and drums use SimReady assets. The warehouse HDRI is from Poly Haven, CC0.
