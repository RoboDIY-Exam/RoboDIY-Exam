# Debone a salmon fillet

| Field | Value |
|---|---|
| Setting and robot | Kitchen counter, two fixed Franka Pandas |
| Simulator | Isaac Sim 5.1, PhysX 5 CPU dynamics, 240 Hz TGS |
| DIY | Open set. The reference uses two prints and two tool changes. Returning to stock is allowed. |
| Hidden properties | Neck inclination and rake, root bend, sliding resistance and buried length at each site |
| Author | Yunbei Zhang |

## 1. Scenario

A loose, skin-on training portion rests on a non-slip board. Three white tips stand between raised banks of flesh. The dark eyes and banks move with their local patches. A blue bowl receives the bones. The white platter is for service.

Nine declared slides model three tissue connections. At each site one sprung slide lets the patch rise. Two successive guides follow the silver neck and the deeper leg of the curved pin. The second guide begins at the end of the neck with matching axial preload. Until the sliding drag engages, falling below 1.85 mm reseats the neck with 0.15 mm of play at the elbow. The root guide takes load progressively, then yields with sliding drag and opens at the dark root band. Connected bodies have filtered mutual contact. Both arms handle the pieces through contact.

## 2. Goal sentence

Remove all three pin bones intact into the bowl and serve the unmarked salmon skin down on the platter.

## 3. Design intent

The upright tips conceal the shaft angles. The flesh can rise and a wet grip can slip. Friction may barely register at the wrist. A parked arm still contributes to the load. Picking up the portion across its cut sides can leave a pressure mark even when the wrist reads little.

## 4. Stock control

The stock fingers retain no bone in any of the three trials.

## 5. Tool design

Both stations accept original designs. The wrong-tool control tests a pair of prints that fails to extract a bone. A separate control repeats a stock serving grip across the flanks.

## 6. Reference solution

The private package contains the designs, procedure and control programs.

## 7. Success predicates

The silver band appears at 2 mm of draw relative to the eye. All three bones must be free, whole and inside the bowl below the lip, with 0.5 mm allowed for settling into its floor. Any injury up to that point voids the bowl stage. Plating first, even briefly, fails the order rule.

All four skin corners must lie inside the rim within 2 mm of the platter surface, skin down. For the final 1 s the bones and salmon must remain in place and clear of both arms and tools, with no attachment. Each skin corner, outer top bank corner and point on a bone may move at most 1 mm from its initial position that second. Pieces must stay off the room floor. All seven bodies must remain enabled and dynamic under gravity, with only declared joints and no active suction joint.

The limits apply over 0.1 s. A net force above 3.6 N across a guided shaft snaps the bone. Lift over 2.4 mm tears the patch. More than 13 N downward on either bank bruises the flesh. The inward normal pushes on the two long outer flanks add. A combined load above 12 N bruises the serving flesh. Each flank reading is the inward component of the net contact impulse from either arm over the sample. These are permanent injuries in the record. The rigid shapes stay whole.

The pointers show one transverse force vector including friction. The red dial lamp warns at 2 N combined. The outside blue-dial lamps warn at 7 N on the corresponding bank. Its centre lamp warns at 5 N on the outer flanks together. A yellow border marks 1.2 mm of lift. A guarded hand move stops on the first shaft reading at or above the warning, independently of the usual contact guard. The arm yields at its current joints and keeps its grip. Hand and jaw replies include flank pressure, warnings and permanent damage.

## 8. Stages

Silver band exposed → three whole bones in the bowl → done.

## 9. What varies between seeds

The board, bowl and platter positions vary. The visible projection, buried direction, length and resistance vary at each eye. After 2 mm the deeper leg turns 15–25° toward or away from vertical and stays within 65° of vertical, independently at each site. Its course shows through actual relative travel and force.

## 10. Assets and licences

Procedural kitchen and workpieces under CC-BY-4.0. The platform supplies the RoboDojo Franka models, tool stations and NVIDIA indoor hospital room HDR sky under their respective asset licences.

## 11. Risks

The pins have increased inertia for stable small contacts. A hand can obscure a tip, and early travel can be smaller than depth noise. Loads can grow during settling. A sudden load can overshoot even during a guarded stop. The pressure and lift warnings do not stop motion.
