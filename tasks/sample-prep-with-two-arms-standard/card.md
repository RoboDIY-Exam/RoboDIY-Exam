# Sample prep with two arms

| Field | Value |
|---|---|
| Setting | Molecular-biology lab bench |
| Robot | Two Franka Panda arms with separate print stations |
| Simulator | Isaac Sim 5.1, PhysX 5 |
| DIY | Three prints and four tool changes in the reference |
| Author | Yunbei Zhang |

## 1. Scenario

A blue rack holds a clear sample tube with an orange cap. The four uncapped neighbours are solid obstacles. Nearby are a cap tray and a clamped glass cylinder containing a white, jacketed magnetic stir bar. The sample tube holds a porous glass insert.

The declared mechanisms are the rack anchor, the joint that lets the tube spin, the thread joint, the coupling between the cap and thread link, and the spring-loaded entry collar. The thread joint provides friction and a factory stop with a little play. The coupling opens at runout. After removal, a turn of the cap seated squarely on the shoulder closes it at the matching thread angle. The thread has no axial rise. The collar indexes on first clearance and locks at its working position. Permanent contact faces on its lead and on the cap tabs determine whether the cap sits high or drops onto the shoulder.

The liner takes load before the factory stop on reclosure. Thread travel beds its foam backing and compresses the facing. The facing loads the thread drive and changes the window from dark to yellow to green. Under sustained pressure the backing takes a permanent set until it reaches its support. The window can fade during a stationary hold. The indicator also stays green if the facing splits. The slack sensor wire has no tension cue. A red stripe turns with the tube past the fixed white rack tick.

## 2. Goal

Unscrew the cap, transfer the bar from the cylinder onto the insert and close the tube with an intact seal.

## 3. Design intent

The tube can follow the cap when torque is applied. The bar is slippery, its jacket is soft and the glass at both ends of the transfer is fragile. The neck supports the cap skirt only while it is centred and overlaps the neck.

## 4. Stock gripper limitations

The neighbouring tubes restrict access to the sample tube. The cylinder rim limits how far the stock hand can reach. Contact, slip and the wrist load are observable.

## 5. Tools

Open design set. The print allowance is shared by both arms.

## 6. Reference solution

The program and designs are in the private maintainer package.

## 7. Success

The bar rests inside the tube on the insert, the tube stands upright in its original hole, and the cap has released and re-engaged with its liner sealed. The liner, wire, thread start, skirt, jacket, insert and cylinder must survive. The parts stay off the floor. At the finish both hands and tools clear all workpieces, including the insert and lead, all suction holds are released, and the parts stay still under gravity. The instruction gives the working limits.

## 8. Stages

Progress is reported for cap release, bar out of the cylinder, bar on the insert, cap reclosed and completion. The bar is out once its centre is above the rim or outside the cylinder's outer radius. These milestones report progress. The final state and handling history determine success.

## 9. Variation

Fixture placement, target hole, initial tube angle, cylinder dimensions and the stir bar vary. Thread hand and friction show through relative motion and resistance. The insert depth shows through sight and contact. The collar's starting and return angles show at the open neck and in the cap's resting height. The liner’s first contact and the end of bedding show in the window and the change in resistance during a hold.

## 10. Assets and licences

The task-authored bench, lab fixtures, workpieces and stations use CC-BY-4.0. The scene also uses NVIDIA SimReady backdrop props and an NVIDIA indoor sky. The platform supplies the Franka arms.

## 11. Model limits

Contacts transmit grip and turning forces. Wire extension and liner squeeze are inferred from joint travel. The backing’s finite compression set is modelled over simulated time. Visible marks record irreversible damage while the parts remain rigid. Exceeding the cylinder load is recorded without shattering its collision mesh. The bar's mass and inertia are increased for stable contact.
