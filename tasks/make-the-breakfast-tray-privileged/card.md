# Breakfast tray: toast, tea, egg and juice

Yunbei Zhang

A Franka arm serves breakfast on a kitchen counter. The tray holds a plate and an egg cup. A teapot, toaster, egg box, juice bottle and full glass carafe stand nearby. The robot starts with stock fingers and can print six tools.

## Handling the parts

Three feet on the pouring lid engage a spring-steel band. The passages are hidden. A level or flush lid may still be loose. A blue pointer shows the motion of the shared band. Amber marks warn before it bends or its anti-rotation leaf kinks. The pointer cannot identify individual feet.

Wet leaves and a folded shoe hold the infuser. The basket conceals the shoe's opening and engagement length. Rim marks show basket motion. An amber ring on the pot shoulder warns of strain at the stud, which can exceed the load felt at the wrist. Overload tears the shoe.

The width of the toast below the crust varies. The brown egg has a fragile wet shell. Jaw opening can show when the food bears load. Excessive squeeze splits the toast or cracks the shell. The crimped bottle cap can come free abruptly. Tipping the carafe spills the water.

## What counts

Serve the intact basket in the drip bowl, the secured lid on the pot, the toast on the plate, the egg in the cup, the loose cap in the bin and the teaspoon on the tray. The placements can be made in any physically possible order. Keep the loose items off the counter and floor. Leave the carafe upright and the parts released and still. The public instructions give the handling and placement limits. [Instructions](instruction.md)

## Physical model

All eight movable bodies use gravity and rigid contact. Breakaway joints model the steam, wet leaves, toaster wires and cap crimp. One spring joint represents the band's three leaf mounts and its resistance to twist. The feet bear on the band through contact. Yield shifts the spring's neutral position permanently.

The infuser shoe bears directly against a fixed T-headed stud. The shoulder ring represents a load pin with a brief peak hold. It displays the measured contact load in either observation mode. The shoe's lips lose contact and a tear appears when they fail. The model uses an abrupt tear and omits loose fragments. The damage loads are engineering estimates.

Tool contacts supply the squeeze on the egg and toast. The split crust stays in one piece. Water is visual and carafe tilt records a spill. The cap has a thicker collision surface and extra mass to maintain edge contact.

The task geometry is authored for this scene under CC-BY-4.0. The robot and NVIDIA indoor backdrop come from the simulation platform.
