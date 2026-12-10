# Movie night

In a BEHAVIOR-1K living room (OmniGibson), three stages that feed each other: get the TV remote out from under the sofa
(the hand does not fit the ~60 mm gap), put it in the rimmed tray on the coffee table, and switch the TV on with the
remote's power key, which sits 5 mm deep in a 6 mm well that the stock fingertips cannot reach. Two disturbances the
robot cannot plan for (both declared): a cat paw may bat the remote back under the sofa once, at a hidden moment and to a
hidden depth; and the key's switch is either soft or stiff, with non-overlapping windows between the force that switches
it and the force that breaks it, so the press force must be found by contact. The reference solution prints a low rake
(re-raking whenever the cat struck) and a 4 mm probe that presses the key in small steps until the TV comes on.

DIY ×2 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
