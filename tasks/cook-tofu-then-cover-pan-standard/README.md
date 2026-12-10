# Tofu dinner

In a BEHAVIOR-1K restaurant kitchen (OmniGibson), a four-stage chain in which each stage uses the previous one's result:
oil the frying pan, move a block of silken tofu into the oiled pan without crushing it, cut it there into three equal
pieces, and cover the pan with its lid. Oil, the tofu's fragility and cutting are declared models (only printed TPU
surfaces carry oil, the block crumbles above a contact pressure, a thin printed edge cuts it at the nearest slice
boundary). The block's wetness and strength are hidden, so the grip is found by contact, and a cook bumps the pan once
after the tofu is in it (a declared disturbance), so the knife and the lid must use the pan's current pose. The reference
solution prints a TPU oil pad, wide soft TPU tongs and a 1.4 mm knife, and changes back to the stock fingers for the lid.

DIY ×3 · Kitchen · OmniGibson 3.9.2 (Isaac Sim 5.1)
