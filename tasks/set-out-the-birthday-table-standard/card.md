# Birthday table: cake, candle, wine and muffins

| Field | Value |
|---|---|
| Setting | Kitchen counter |
| Robot | One fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX, gravity on |
| Author | Yunbei Zhang |

## 1. Scenario

A clear cover locks onto a cake board. A thin steel baking ring surrounds the cake. A box of coloured candles and a greeting card stand beside it. A full wine bottle stands near a saucer. A muffin tray rests on the rack of an open toaster oven.

## 2. Goal sentence

Set out the birthday table. Leave the cover on its mat, the ring in the sink tray, the birthday candle in the flower, the cork on the saucer and the muffin tray on the oven door.

## 3. Design intent

- Two acrylic ears bear against a sliding plate. The slide's release direction, free play and release position vary. Windows show whether the plate overlaps the ears.
- The cream seat stretches under axial tension. The ring has two opposed reinforced shoes. Their orientation varies. The rim coating shows when either the whole ring or the unsupported sheet is under strain.
- The card identifies the birthday candle. Its moulded foot and the sugar slot in the flower have independently varying orientations. The wax and the sugar each show strain.
- The cork has visible flats and a hidden fault. The seat yields under axial pull. A turquoise ring around the stamp shows tension across the fault.
- The tray rides on a rack that is solid between the wires. Folded foil and a steel carrier share the tray's front margin. Their edges can be seen or felt. An outward load can tear the worn crimp while the wrist guard still reads low. Its strain line stays orange after the load comes off.

**Declared mechanisms**

The carrier's slide guide limits motion to the track. The plate and ears meet through contact. The ring and cork each have an axial spring seat that releases under tension while handled. The tray's rack guide keeps it square and adds capped drag to friction until its back clears the rack. The scene declares these four joints. The remaining handling and support loads come from contact.

## 4. Why the stock gripper fails

The cover and ring are wider than the stock opening. The candle box is crowded, the glass lip leaves little clearance around the cork, and the arm and stock fingers must stay off the hot tray.

## 5. Tool structure

The station prints and mounts custom tools. The work order gives the print and time budgets.

## 6. Reference solution

The program, designs, and control programs are in the private task package.

## 7. Success predicates

The work order gives the placement tolerances and load ratings. Either rim of the baking ring can rest on the sink tray floor. The cover and ring heights refer to the centre of the lower rim. The tray corners count along the direction out of the oven.

The carrier, sheet, wax, sugar lips, cork and foil must survive handling. Both ears share the upward load rating. Outward loads on the tray count toward the crimp except on the steel strip, its end and its guides. The colour warnings appear at 55% of the relevant material rating. Damage is permanent.

The cake and holder have a combined limit on direct robot and tool pressure. The robot must avoid the tray and hot oven surfaces, and the printed tool must avoid the hot walls and rack. The bottle stays standing. Drops and spills fail the task. At the end all five deliveries must be in place, released and still. All seven moving parts must remain dynamic under gravity with only declared mechanisms and suction off.

## 8. Stages

The progress report lists cover, ring, candle, cork, tray and completion. A delivery made earlier counts while the placement holds.

## 9. What varies between seeds

The tool station stays fixed. The settings on the counter, the sticker, the birthday colour and candle position vary. So do the carrier registration, the orientation of the ring shoes and cork flats, the candle foot and socket angles, the tray folds and steel position, the adhesion of the seats, the grease drag and the strengths of the sheet, wax, sugar and foil.

## 10. Assets and licences

The task's kitchen assets are authored in the scene under CC-BY-4.0. The backdrop uses the supplied NVIDIA indoor HDRI. The Franka Panda comes from the platform.

## 11. Risks

Cracked parts retain their rigid contact shapes and visible damage marks. The cake is rigid and the bottle tilt represents spillage. Printed tools are rigid and the freed cork slides without further seat drag. A long movement can span both the warning and damage loads before the next picture.
