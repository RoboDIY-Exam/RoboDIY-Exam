# Adjust a wheelchair brake

| Field | Value |
|---|---|
| Setting | Hospital equipment workshop |
| Robot | One fixed Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 CPU dynamics, TGS at 240 Hz |
| Printing | Up to two designs in PA12 or TPU95A, 60 s per print |
| Author | Yunbei Zhang |

## Scenario

Set the parking brake on the raised wheel and prove that it holds and releases.

The wheel of a transit chair lies axle up on a stand. The solid tyre runs slightly off centre.
The same brake setting must hold the wheel at both tread extremes and clear it throughout a free turn.
Guards surround the clamp, lever and test handle.

The dial camera shows the wheel angle, two tread marks and nine scales. Each pink tab holds the
highest reading from the last action in which its scale took a reading. The wheel stripe, hub pointer,
lever index and shoe are visible on the stand. The wrist feels resistance at the controls.
The stand position, slot orientation and initial gap vary. Runout, phase, washer slope, clamp take-up,
thread drag, spring rates, helper pickup and rubber relaxation in each direction, and the toggle's crossing angle vary between chairs.

## Declared mechanisms

Seven moving parts belong to four fixed-base mechanisms. Gravity and contact remain active.

- **Hub.** A bearing carries the wheel. The handle loads a centring spring and a bonded rubber spring
  for each direction. Two cams model spring pickup. Rubber stress relaxes under load and the bond
  can come under tension during release. The torque scale reads the load transmitted by the springs.
  Shoe contact with the tyre supplies the braking force.
- **Gauge.** A sprung follower rides the tread. The two marks show its high and low points with ripple
  from the tyre facets filtered out. The clearance scale reads the gap between the tread and shoe.
- **Rail.** A sliding carrier supports the lever and spring-loaded shoe. Drives model the cam,
  its reaction and the over-centre return. A lever short of centre can spring open.
  A damper on the cam can develop pressure before the shoe touches the tyre.
- **Screw.** A friction drive models the thread. The clamp spring takes load as the screw closes.
  The washer can shift the carrier, and pressure across its diaphragm can differ during adjustment.

## Acceptance and stages

| Stage | Requirement |
|---|---|
| Tread surveyed | A full turn with the brake off registers both tread marks. |
| Brake set | At 60–85 N clamp thrust the lever stays latched, the hub unloaded and the arm and tool clear. |
| Both marks proved | Four complete strokes at one setting, one per direction at each mark. |
| Free turn | A further full turn with the brake off and at least 1 mm clearance throughout. |
| Done | All checks pass. During the last second the clamp stays in band and the brake stays off with clearance maintained. All parts are still, the arm and tool are clear, vacuum is off and nothing is attached. |

The instruction gives the operating tolerances. A change of setting invalidates the proofs and free turn.

## Damage and safety

| Part | Warning | Permanent damage above |
|---|---|---|
| Pressure diaphragm | 5 N | 10 N differential |
| Lever damper seal | 6 N | 12 N piston load |
| Rubber-to-metal hub bonds | 7 N | 14 N tension on either face |
| Hub pin | 1.10 N·m | 1.45 N·m in either direction |
| Zinc slot lip | 9 N | 17 N net sideways load on one lip |
| Polyurethane tyre | 32 N | 50 N shoe load |
| Aluminium rail | Green working band | 135 N clamp thrust |

Damage and the 0.5 N floor limit apply when most readings on one surface in any 0.1 s exceed its limit. All seven parts must
remain dynamic under gravity on their original joints.

The thread, toggle, damper, cartridge and washer are reduced models. Damage is permanent in the result without visible
deformation. The diaphragm, damper, bond and pin have latching red lamps. The lip has a persistent yellow warning.

## Assets and licences

Procedural scene geometry is released under CC BY 4.0. The platform supplies the RoboDojo Franka
(Apache 2.0) and NVIDIA Skies `surgery_4k.hdr` (NVIDIA Isaac Sim additional software and materials terms).
