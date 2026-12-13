# PROMISE FDM kit

For swiveling front and rear wheels, see the [four-wheel steering version](https://pastord.github.io/promise-rover-models/#steering). It uses the same A-Chassis plate and wheels. This guide covers the straight-wheel version.

The assembled rover measures 268 × 226.3 × 169.2 mm with the drill down on the deck. This nominal 1:12 model uses 19 printed units. Six wheels, the camera mast, the drill hinge and the auger have captive joints. The side frames stay fixed and the wheels roll straight. The hinge has no position lock or linear feed.

[Interactive assembly guide](https://pastord.github.io/promise-rover-models/#view) · [Fit test](Plates/00-Check-fit.3mf) · [Individual parts](STL/)

For less play at the camera mast, [test the 0.20 and 0.30 mm gaps](https://pastord.github.io/promise-rover-models/#mast-fit). You can replace just part 06.

## Print the fit test first

Import the 3MF files as geometry in your own slicer profile. The target bed is 256 × 256 mm on an Elegoo Centauri Carbon. Use millimeters and keep the saved orientations at 100%. Do not split the nested bearing shells into separate objects.

1. Print [00-Check-fit.3mf](Plates/00-Check-fit.3mf) in the production filament. The plate includes two bearings and one key.
2. Let the parts cool. Insert the key into each hub, hold it still and turn the outside ring.
3. Choose **one row** below. A and B together make one rover. If both rings stick, check first-layer spread and extrusion flow, then repeat the test. Both versions use the same hex fit.

| Result | Gap | Plate A · 11 units | Plate B · 8 units |
| --- | --- | --- | --- |
| Flat tab turns freely | 0.40 mm | [Chassis](Plates/A-Chassis.3mf) | [Running gear](Plates/B-Running-gear.3mf) |
| Only raised tab turns freely | 0.50 mm | [Chassis](Loose-fit/A-Chassis.3mf) | [Running gear](Loose-fit/B-Running-gear.3mf) |

Start with PLA, a 0.4 mm nozzle, 0.16 mm layers, a 0.20 mm first layer, 3–4 walls, five solid layers top and bottom, and 12–18% infill. Use four walls around the posts and drill bracket. Disable supports, rafts, inner brims and gap-closing repairs. Check the socket bridges and gaps around each moving part in the slice preview. If the first layer spreads, try 0.15 mm of elephant-foot compensation and repeat the test.

For a different color or a replacement part, print the numbered STL. The loose set replaces **05, 06, 09 and 10** only. Use the other parts from `STL/`. The separate 00 test pieces stay off the rover. The assembled GLB is a visual reference.

| Plate | Parts |
| --- | --- |
| A | 01 chassis, 02 power pod, four 04 frame keys, 06 mast, 07 camera, 08 drill seat, 09 drill rail, 10 auger |
| B | 03 left frame, 03 right frame, six 05 wheels |

## Assembly

Free each joint and dry-fit all parts before bonding. Use a small amount of gel adhesive compatible with the filament on fixed faces only. Keep the circular bearing gaps clean. No metal axles or screws are needed.

1. **Orient the chassis.** The low square lights mark the front. Left and right are as seen from behind, looking forward.
2. **Fit the power pod.** Slide its square tenons into the rear sockets. Face the circular recess backward and slope the ribs up toward the rear. Bond the tenons.
3. **Attach the frames.** Face the smooth sides inward. Point the three hex posts out, with the higher key hole toward the nose. Insert two keys per frame from the outside into the chassis. Seat the heads flush and keep the chassis level as the glue cures.
4. **Mount the wheels.** Point the deep open rims outward. Press the central inserts onto the posts from the flat bed side until they meet the raised shoulders. A small dot of gel on one hex flat holds each insert. Verify each wheel clears its frame.
5. **Install the mast.** Glue the camera to its square peg with the lenses facing forward. Fit the foot in the circular recess. Bond only its outer edge so the spindle can turn in the pocket.
6. **Fit the drill rail.** Slide its central hex insert onto the drill seat post. Bond the insert to the post, keeping the outer ring free. The long arm points rearward over the stops and the post points away from the mast. Check the swing before bonding the seat to the deck.
7. **Attach the auger.** Center the stationary outer ring over the relief on the front of the rail and bond that ring only. Let the adhesive cure. Check that the tip spins and the rail swings through about 90°.

Geometry, clearances and sampled motion have been checked digitally. Physical fit depends on the printer and material. A test print is still needed.
