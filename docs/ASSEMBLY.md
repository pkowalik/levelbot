# Assembly

Allow a relaxed weekend, not counting printing.

> **Status:** nobody has built one yet. These steps come from the 3D model. If something doesn't fit, please open an issue.

> **Read [Safety](../README.md#safety) first.** Have someone qualified check the wiring before you power it up.

Print settings are in the [README](../README.md#print-settings). Software steps are in [Setup](SETUP.md).

**Tools:** 3D printer, 1.5, 2, 2.5 and 3 mm hex keys, Small screwdriver, Soldering iron, Multimeter, Wire strippers and cutters, Small wrench or pliers, Small square, Steel ruler, 300 mm, Safety glasses.

## Before you start

1. **Measure your power bank and marker**
   - The power bank must be 152 × 72 × 21 mm or smaller, give 9 V at 20 W, and have its USB-C port on a short side.
   - The marker's barrel can be 8 to 14 mm across. The holder is set for 12 mm.
   - If either differs, change those sizes before you print.

2. **Put the software on the memory card**
   - Follow the software guide to load the Raspberry Pi's memory card and the Pico.
   - It's easier now than when they're bolted in.

## Put it together

3. **Melt in the eight inserts**
   - Set the iron to about 220 °C and work somewhere airy, with safety glasses on.
   - M4 goes in the four tall pillars, M3 in the four thin posts.
   - The pillars set the reader's height, so stop each insert just below the plastic.
   - It must never stand proud.

4. **Melt in the reader's inserts**
   - M4 goes in the four holes in the floor.
   - M3 goes in the four ears and the three holes at the back.
   - Stop each just below the plastic.

5. **Melt in the handle's inserts**
   - One M4 insert goes in each foot.
   - Stop just below the plastic.

6. **Melt in the holder's inserts**
   - Two M3 inserts go in the front, either side of the V.

7. **Bolt the caster cup under the chassis**
   - Turn the chassis upside down.
   - Push two M3 × 10 screws up through the cup.
   - Add a nut to each on the other side.

8. **Snap in the caster ball**
   - Press until it clicks. It should spin freely, and not pull out by hand.
   - If it drags, sand the cup's lip lightly.
   - The ball could choke a small child. Check it before each use.

9. **Bolt the rail to the tall wall**
   - Stand the chassis upright.
   - Use four M3 × 12 screws, with a nut behind each.
   - The rail's lowest hole stays empty.
   - Keep the tape on the rail so the block can't slide off.
   - Tighten once the rail stands square to the floor plate.

10. **Screw the left motor to its wall**
   - Point its cable up.
   - Lower it in, so that the shaft drops down the wall's open slot.
   - Use four M3 × 6 screws from the wheel side.

11. **Screw the right motor to its wall**
   - Do the same on the other side.
   - The servo's plate sits close by, so lower the motor straight down.

12. **Screw in the servo**
   - Slide it in from the front, shaft toward the top.
   - Use the two long screws that came with it.
   - Leave its arm off for now.

13. **Screw the pen holder to the block**
   - Take the tape off the rail and hold the block.
   - Use four M3 × 6 screws.
   - Slide it up and down. It must drop under its own weight.

14. **Bolt on the camera bracket and skid**
   - Put the bracket above the floor plate and the skid below it.
   - Push two M3 × 16 screws up through all three.
   - Add a nut to each on top.

15. **Screw the camera to its bracket**
   - Clip the Pi Zero camera cable into the camera first.
   - The cable end points down.
   - Use four M2 × 5 screws, just snug.
   - Don't touch the lens.

16. **Push on the wheels**
   - Slide an M3 nut into each hub's slot.
   - Line up the flat of the shaft with the flat in the hub.
   - Leave about 1.5 mm between the hub and the motor wall.

17. **Lock the wheels to the shafts**
   - Reach through the small hole in the rim.
   - Tighten an M3 × 8 set screw onto the shaft's flat.
   - Spin each wheel. It should run true.

18. **Stretch on the tires**
   - Roll an O-ring into each groove, and check it isn't twisted.

19. **Set the converter to 5.1 V**
   - Set the trigger board's switches to 9 V while it's unplugged.
   - Plug it into the power bank and measure its output. Go on only if it reads 8.5 to 9.5 V.
   - Unplug it, then wire it to the converter's IN + and IN −.
   - Plug it in again, and turn the converter's small screw until OUT reads 5.1 V.
   - Unplug it. Do all this before the converter touches the Pi.

20. **Tie both power boards to the back wall**
   - The converter goes on the left, and the 9 V trigger board on the right with its USB-C socket up.
   - Use two small zip ties for each, through the slots.
   - Keep their bare solder points off any metal.

21. **Solder the control board**
   - On the 60 × 40 mm board, fit sockets for the Pico and both drivers.
   - Put a 100 µF, 25 V capacitor across each driver's VM and GND. Its stripe goes to GND.
   - Join every GND together.

22. **Wire the control board's signals**
   - Pico GP2 to left STEP, GP3 to left DIR.
   - GP4 to right STEP, GP5 to right DIR.
   - GP6 to EN on both drivers.
   - Pico 3V3 to VIO, MS1 and MS2 on both.
   - GP15 to the servo's signal pin.
   - GP14 to the stop signal: 20 kΩ up to driver VM, 10 kΩ down to GND.

23. **Check it, then plug in the boards**
   - With a meter, check there's no short between VM, 5 V, 3V3 and GND.
   - Then plug in the Pico and the drivers. Match EN to EN.
   - A driver put in backwards burns out.
   - Set each driver's current to about 0.5 A, half the motor's rating, following its maker's guide.

24. **Mount the control board**
   - Use four M2 × 5 screws into the posts.

25. **Mount the Raspberry Pi**
   - Put in the prepared memory card first.
   - Use four M2.5 × 6 screws.
   - Clip in the camera cable, contacts facing the board.

26. **Plug in the motors and servo**
   - Left motor to the left driver, right motor to the right.
   - Each coil's two wires go side by side: A1 A2, then B1 B2.
   - The servo takes 5 V from the converter, not from the Pico.

27. **Wire the 5 V power**
   - Converter OUT + to Pi pin 2, OUT − to Pi pin 6.
   - Join OUT − to the control board's GND too.
   - Plug the USB hub into the Pi's inner USB port, and tie it flat to the floor plate.

28. **Fit the stop button in the shell**
   - Take off its nut, push it in from above, then tighten the nut underneath.
   - Solder two 200 mm wires to its normally closed pair.

29. **Wire the 9 V power**
   - Trigger board + to the converter's IN + and to one button wire.
   - The other button wire goes to the drivers' VM.
   - Trigger board − goes to IN − and GND.
   - Put a plug in the button wires, with the socket half on the 9 V side, so that the shell lifts off.
   - Never bridge this plug. The button is the only thing meant to cut the motors.

30. **Lower in the power bank**
   - Slide it into the rear bay with its ports to the right.
   - Hold it in with a hook-and-loop strap round the bank and the back wall. Nothing else stops it falling out.
   - Plug the trigger board's cable in. Tie its slack to the back wall, then turn the right wheel by hand to check it stays clear.
   - To charge, always lift the bank out. Charge it on a hard surface while you're there.
   - Unplug it after every use, and take it out before you turn the robot over.

31. **Test it with the wheels in the air**
   - Rest the chassis on a box so that both wheels hang free. Lay the shell beside it and join the stop button's plug.
   - Plug in the power bank, and run the motor test in the software guide.
   - Press the stop button. Both wheels should go limp at once. The computer and pen servo stay on.
   - Leave the motors on for 30 minutes. They must stay under 45 °C, since hot motors soften PLA.
   - If they get hotter, turn each driver down.

32. **Fit the servo arm**
   - Run the software's pen-down test, so that the servo stops there.
   - Push the arm on so that it points under the holder's ledge, just clear of it.
   - Add the servo's small center screw.

33. **Lower the shell on**
   - Join the stop button's plug.
   - Feed the four pillars through their openings. They must not touch the shell.
   - Keep every wire clear of the wheels and the pen holder.
   - Test the stop button again now, and before every use.

34. **Clamp in the marker**
   - Run the pen-down test again.
   - Rest the marker in the V with its tip on the floor.
   - Screw the clamp bar on with two M3 × 12 screws, evenly and gently.
   - To change it, take the bar off, lift the marker 20 mm, slide it forward, then lift it out.

35. **Bolt the reader body to the bridge**
   - The end with ears faces the front.
   - Push the four M4 × 16 screws up from below the plate.
   - Tighten evenly.

36. **Screw on the carry handle**
   - Reach in through the open reader.
   - Push two M4 × 20 screws up through its roof, into the handle's feet.
   - Tighten firmly, since they carry the robot.
   - Before you first carry it, lift it 50 mm over something soft and shake it.

37. **Fit the camera and back plate**
   - Screw the camera to the plate first, with four M2 × 16 screws and a 6 mm spacer on each.
   - Turn the board so that its picture is taller than wide, and feed the cable out through the hole.
   - Then screw the plate to the reader with three M3 × 10 screws.
   - Seal the cable hole with black tape.

38. **Fit the frosted sheet and front frame**
   - Peel off the sheet's film and lay it in the frame.
   - Hold the frame to the reader and add four M3 × 10 screws.
   - Tighten until the sheet can't slide.
   - Use matte sheet only. A shiny one could throw the laser into someone's eyes.

39. **Bolt the bridge to the pillars**
   - Lift the whole reader by its handle. Wipe the pillar tops and the bridge's feet clean. A crumb here tilts the reader.
   - Set the plate's long open side to the front.
   - Tighten the four M4 × 14 screws a little at a time, corner to corner.

40. **Join the camera to the Pi**
   - Run the reader camera's cable down inside the bridge and through the pen opening.
   - Plug it into the USB hub, next to the Pico's cable.
   - Tie it to a side panel, clear of the marker.

41. **Focus and calibrate the reader**
   - Hold a steel ruler upright against the frosted sheet, in a bright room.
   - Turn the lens until the software's picture is sharp, then lock its ring.
   - Mark the ruler's 20, 50 and 80 mm lines in the software, which sets its scale.
   - With the laser on, run the software's reader check. It asks you to put a 5 mm shim under all three contact points.
   - Don't skip it: if the camera is upside down, high spots show as low ones.

42. **Print and glue the wall tags**
   - Print the tag sheet at 100%, with no scaling.
   - Measure the black square, and enter its real size in the software.
   - Cut out the tag and glue it flat in the board's recess.

43. **Slide each board into two feet**
   - Push it down until it sits flat.
   - Stands are only for rooms where you can't tape tags to the wall. A room takes eight, two on each wall.
   - With the feet against a wall, the tag's face stands 60 mm from it.

44. **Block every drop**
   - LevelBot can't see stairs or holes. It will drive off them.
   - Block each stair and floor opening with a fixed board at least 100 mm high, and stay with the robot.
   - Keep people out while it runs, since it's low, quiet and easy to trip on.

45. **Set up the laser**
   - Use a class 2 laser only. Its line is level with the eyes of a small child or a pet.
   - Close the room, and keep everyone's eyes above the line. Turn it on only while mapping.
   - Stand it at a clear spot, with its level line on and the others off.
   - Set that line 217 mm above the floor, within 30 mm. Check the height on a card, never by looking toward the laser.
   - Take shiny things off the floor, since they can reflect it.

46. **Check it against itself**
   - Let the robot read one spot ten times, driving off and back each time.
   - Then turn the laser half a turn on its tripod and read three far spots again.
   - If they shift by more than 2 mm, the laser needs service.
   - Check one high and one low spot with a straightedge before you grind or pour anything.
