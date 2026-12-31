# Replace the weak terminal

| Field | Value |
|---|---|
| Setting | Electronics repair bench with two Franka Panda arms |
| Simulator | Isaac Sim 5.1, PhysX 5 CPU dynamics at 240 Hz |
| DIY | Up to three prints shared between two stations |
| Hidden property | Weak cavity, leaf preload, unloaded lance height and individual crimp waist widths and blade-stop setbacks |
| Author | Yunbei Zhang |

## 1. Scenario

Four identical tin socket mouths face a guided steel service blade. Each 38 g terminal assembly has a folded box, two spring leaves, a retaining lance and a rigid lead with a formed insulation-support crimp. Marks on the blade show mating depth and the draw band. A spare sits beside a red scrap tray.

**Declared mechanisms.** The blade rides on two slides. Each leaf slides on its own spring and rubs on the blade. The secondary lock has two spring detents. Each lance pad rides on a vertical spring joint relative to its terminal. A compliant seat holds each terminal. Adequate pad travel under downward load with the lock open frees the terminal for withdrawal. The lance can catch again before the shoulder clears. A separate seat catches the spare when it enters from behind and seats in alignment. Contact and gravity carry the loose parts.

The blade scale reads insertion depth from the fixture face. Each box has a stamped insertion stop at its own depth beyond the witness line. The draw gauge’s ready lamp signals first contact of the blade tip with the stop at full mating. A sustained axial tip load over 2.5 N folds the tab against the box floor and clears the blade path. The gauge holds the moving pull from a completed draw. A second reading sums the inward contact load across each barrel waist and shows the highest. Over 9 N buckles the thin insulation wings and leaves that barrel narrower. The guard on either hand also senses rearward load on an engaged tail. Excess side load on the blade spreads a mouth. Excess rearward load folds a shoulder. The damaged mouth loses spring pressure. The damaged shoulder loses retention. Overtravel gives the lance spring a permanent set. Pressing the lock eye into a stop under excess axial load tears the loaded wall from its two notched roots. A set lance stays low when unloaded. A torn wall breaks away.

## 2. Goal sentence

Diagnose and replace the weak contact in the four-way harness connector.

## 3. Design intent

The sockets look alike. Blade drag reveals a weak contact. The wrist feels spring resistance at the tongue and can also bear against the housing. A seated spare must carry a proof load.

## 4. Why the stock gripper fails

The connector and the blade carriage have recessed working surfaces. The stock fingers have limited access.

## 5. Tool structure

The stations accept open designs. Each print costs 60 s of the 900 s episode.

## 6. Reference solution

The private reference package contains the procedure, designs and controls.

In the reference video a joint holds the spare terminal still in its nest until the arm picks it up, because the recording mode lets it creep. In the live task it rests freely.

## 7. Success predicates

| Stage | Acceptance |
|---|---|
| Diagnose | All four originals give the specified draw readings with the lock flush. |
| Extract | The lock reaches service. The lance is depressed while a hand or its tool draws directly on the crimp tail at the start of withdrawal. The weak terminal rests inside the tray and the other originals stay latched. |
| Proof | The seated spare withstands 5–7 N for 0.30 s at the service stop. |
| Retest | The replacement gives a sound draw with the lock flush. The blade, hands and parts meet the final one-second hold. |
| Integrity | The blade stops, mouths, shoulders, lances, lock eye and crimp barrels survive. Workpieces stay off the room floor, move under gravity and use only declared joints. |

## 8. Stages

Four contacts measured → weak terminal scrapped → replacement proofed → done.

## 9. What varies between seeds

The stand, spare nest and scrap tray shift. The weak cavity, leaf pressures and unloaded lance height vary between harnesses. Each lead’s insulation determines its crimp width independently. Stop setbacks vary independently even within one harness.

## 10. Assets and licences

The bench and connector are procedural. The platform supplies the Frankas and warehouse props. The warehouse HDRI and concrete textures are Poly Haven CC0 assets. Task content is CC-BY-4.0.

## 11. Risks

A wrist reading can fall when the blade stops. Moving one arm can deepen a held press or load a crimp held by the other arm. The rigid lead ends model only the short section at the connector.
