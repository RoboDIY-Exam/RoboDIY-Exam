# Robot vacuum service

| Field | Value |
|---|---|
| Setting | Household worktable with an inverted vacuum, roller stand, mat and debris bin |
| Robot | Fixed-base Franka Panda with a tool station and 3D printer |
| Simulator | Isaac Sim 5.1, PhysX 5 |
| Print budget | Five designs |
| Author | Yunbei Zhang |

Remove the hair ring from the brush roller and the pebble from the front wheel socket. Bin both pieces of debris and refit the roller, wheel and guard. The guard buttons sit in narrow slots. The wheel is flush with the body, and the pebble is recessed beneath it. These access constraints limit what the stock fingers can reach.

## What the operator can tell

The two guard catches look alike but clear at different hidden strokes. One raised edge means the other catch still holds. An amber mark shows load on a bottomed button. A pale line shows strain on the retained lip. The marks fade when unloaded. Even a guarded move can overshoot its force setting and split a guide before the next view.

The hair ring may cant on the shaft. Its grip, the latch springs, the wheel's snap force and the seating forces vary. Resistance and release show up as wrist load and part motion. The drive socket stays fixed. The square changes angle when the hair clears. A mismatch stops travel and produces axial load. Wheel tilt is visible at the edges and felt as wrist torque. Even a brief tilt past the limit can break a hook while the wheel is snapped in or pressed back into its socket.

## Declared mechanisms

| Joints | Physical behaviour represented |
|---|---|
| `LatchA`, `LatchB` | Two independently sprung sliders with mechanical stops |
| `GuardLock`, `GuardEdge` | A seated guard and a released edge that can rest on the opposite catch or return flat |
| `GuardSpring`, `GuardPress` | Lift on release and resistance as the guard seats again |
| `WheelSnap`, `WheelPress` | A compliant wheel snap that can rock, release and click home |
| `HairGrip`, `HairSlide` | A tight ring that can bind, then slide along the shaft once loose |
| `SpindleIndex`, `SocketDrag` | Stored twist in the shaft and sliding resistance in the drive |

The scene switches these joints from measured part motion and contact. Loads act through real colliders. The bristles and hair ring are rigid approximations. Damage is permanent for grading. The collision shapes still support later service stages.

## Grading

The guard must catch, the square must engage the drive and the wheel must click in. Both debris centres belong in the bin. The final fit must hold with every part released and still. The work order gives the fit tolerances, load and tilt limits, drop rule and settling time. The physics audit checks eight dynamic bodies under gravity, declared joints and released suction.

The brush stages are guard off, roller out, hair in bin, roller in and guard on. The independent wheel stages are wheel out, pebble in bin and wheel in. Each earns credit once its prerequisite is met. Full success also requires the safety and final-state checks.

## Variation and assets

The vacuum and stand vary in position and yaw. The bin follows the stand. The mat and pebble vary in position. The drive angle, shaft twist and mechanical settings are hidden in both observation modes.

The scene geometry is authored for this task under CC-BY-4.0. The platform supplies the Franka Panda and the NVIDIA environment lighting.
