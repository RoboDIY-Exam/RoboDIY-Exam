# Desktop PC upgrade: side panel, graphics card and SSD

| Field | Value |
|---|---|
| Setting | Electronics service bench |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1 with PhysX CPU dynamics at 240 Hz |
| Print allowance | Five prints |
| Author | Yunbei Zhang |

A steel case lies open-side up on the bench. Two captive slotted cams hold its panel on a ledge. Paper interrupts the smooth metal surface. A mark on the mat outlines the parking place. The old card covers the SSD socket. Its red stripe and the green stripe on the replacement show the orientation of the shrouds. The red tray has two shroud rests. The open SSD tray and the blue card carrier support the new parts.

## Declared mechanisms

The panel, both cards, the SSD and the retention button are rigid bodies under gravity. The following mechanisms act alongside their physical contact surfaces.

- **Screw0, Screw1 and PanelClamp.** A spring follower resists each head until it clears the panel, then draws it into an open pocket. Its yellow index shows the snap. Each cam has its own travel and stops. Excess turning torque shears the drive dog. The head then spins free and shows a dark fracture line. Both intact cams must open to free the panel. Closing both over the seated panel secures it. The paper label can interrupt a suction seal.
- **LatchSlide and OldLatch.** The model is a spring-loaded bayonet plunger in a sliding expansion-card hold-down. A pierced keeper strip has blind pilot pockets and one opening through its backing, concealed by a flexible dust seal. The carriage and pin move on a two-axis spring slide. The first over-centre detent can hold the carriage down while OldLatch still carries the card. Physical contact with the stamping controls where the plunger can reach the release lever. The cross-pin then bears on a spring tongue below the sheet. The handed undercut admits travel to one side. Moving the tongue over centre frees the card and shifts its flag on the service scale. The replacement returns the tongue to the mouth before the plunger rises. The two amber bench indicators show approaching axial and transverse overload. A red indicator identifies permanent damage. A buckled stem or split guide prevents the replacement from latching.
- **SlotFriction.** The connector resists extraction and binds when tilted. An outward pull with one end high can peel the end contacts. The difference in height shows at the ends of the stripe.
- **M2Socket and SSDClip.** The socket supports the inclined SSD at its gold edge. Its spring resists downward rotation. The fitted spring is sized for the insert and its distance from the socket. The tail clip holds the board flat. The raised brass shoe marks the standoff. Near flat, the unsupported board can crack under pressure. After the click, the shoe bears on the standoff. Its bonded insert trips a peak strain flag before it debonds. Either failure exposes a seam beside the shoe.
- **NewContacts, NewLatch and ButtonDetent.** The slot spring resists insertion near seated height. A square, fully seated card latches and the button returns to its upper detent. A second peak strain flag records vertical load transmitted through its edge carrier. The wrist caps the reading when opposing vertical jaw forces balance. Overload leaves a fracture line across the crown. The two blue flags on the cooler turn white independently and hold their indication briefly after unloading.

- **OldPads/Slide0–2 and NewPads/Slide0–2.** Each shroud has three spring tabs attached to its crown. A concealed cross-member stops one tab early on the old card. The replacement’s folded bracket presents a roof lug and a lower flange under different caps. The lug stops one cap almost immediately. The flange arrests another partway through its travel and supports the side walls there. The remaining spring has its full stroke. The three caps look alike. Squeezing the thin housing elsewhere can split it on either card and expose a seam.

Cam hands, release angles, friction, spring forces and the support positions in the SSD and both cards vary. The keeper strengths, pressure-insert bond and edge-carrier strength also vary. The cameras show part movement and surface marks. The wrist feels resistance and clicks. Opposing jaw forces can cancel at the wrist. A force-guarded hand move also monitors turning load on either cam. At the torque stop the arm backs off and reports the measured moment. The damage model continues to measure contact during the stop.

## Verification

The eight service operations must occur in order. The verifier checks tray support, assembly poses, loads, floor contact and damage to the cam drives, button, slot, SSD and both shrouds. The completed assembly must stay released and still for the final second. The standard and privileged versions use the same physics and limits.
