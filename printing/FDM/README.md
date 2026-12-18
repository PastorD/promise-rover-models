# Print the PROMISE rover · 1:12 FDM

Choose one manual. Page 2 lists its files, colors and quantities. Each following page shows the pieces to add, where they go and a check before continuing. The kit includes **Guide.html** for offline use. Open it in a browser to try the controls and select files by clearance.

| Build | Pieces | Joints | Colors | What moves | Illustrated manual |
| --- | ---: | ---: | ---: | --- | --- |
| **One piece** | 1 | 0 | 1 | Fixed body, wheels, mast and drill | [3 steps · PDF](Manuals/PROMISE-One-piece.pdf) |
| **Rolling** | 9 | 6 | 3 | Six wheels roll. Everything else is fixed. | [6 steps · PDF](Manuals/PROMISE-Rolling.pdf) |
| **Straight** | 19 | 9 | 4 | Six wheels roll, mast turns, drill folds and auger spins | [14 steps · PDF](Manuals/PROMISE-Straight.pdf) |
| **Steering** | 27 | 13 | 4 | Straight motions plus four steering pivots | [20 steps · PDF](Manuals/PROMISE-Steering.pdf) |
| **Rocker-bogie** | 34 | 19 | 4 | Steering motions plus linked rockers, two bogies, a balance beam and a sliding drill | [30 steps · PDF](Manuals/PROMISE-Rocker-bogie.pdf) |

Count one piece per printed unit, including a captive wheel with its hub. Count each rotating pivot or slide as one joint. Colors are suggested filament colors. The test plate, temporary gauge and supports are excluded.

The rocker-bogie build has **19 joints**. Six wheels, four steering pivots, mast yaw, drill lift and auger spin account for 13. Two rocker shafts, two bogie pivots, the center beam and the drill slide add six. The two rockers and beam move together, giving **17 independent motions** in the ideal linkage. The removable pin selects a stop.

## One piece

Print [Display.3mf](Common/Display.3mf) in a single color. The fused body, braced drill, solid wheels and thick mast have no running gaps. Use uniform scaling. Keep the flat patches under all six tires on the bed.

| Scale | Slicer size | Length × width × height |
| --- | ---: | --- |
| 1:12 | 100% | 241.1 × 208.8 × 167.3 mm |
| 1:24 | 50% | 120.5 × 104.4 × 83.6 mm |
| 1:48 | 25% | 60.3 × 52.2 × 41.8 mm |

Start at 50% for a small display. Enable automatic supports from the bed. For a 0.4 mm nozzle, try 0.16 mm layers, a 0.20 mm first layer, a 48° PrusaSlicer overhang threshold, three interface layers and a 0.20 mm top contact distance. Check under the chassis, axle ends, pod and nose. Let the print cool. Support the body and clip the scaffolding away in small sections.

These three sizes were sliced digitally. For another size, divide 12 by the target scale denominator and multiply by 100 for the slicer percentage. Check bed and brim clearance when enlarging. At small sizes, inspect the mast, tread and drill in layer preview.

## Moving builds

Use a 256 × 256 mm bed, millimeters and 100% scale. Keep the saved orientations and the two nested shells of each moving part together. The 3MF files contain geometry and placement. Select your own machine and material settings. Start with a 0.4 mm nozzle, 0.20 mm first layer, 0.16 mm layers, four walls, five top and bottom layers and 15–18% infill. Disable supports, rafts, internal brims and gap-closing mesh repairs. Preview the empty rings around the spindles.

Print [00-Fit-tests.3mf](00-Fit-tests.3mf) once. The first four rows test the captive bearings. Save the three-hole bar for axle alignment. The last row tests the sliding drill.

The five columns run left to right in order of **radial gap per side**. Use the same filament, cooling and seam settings you intend to use on the rover. A 0.30 mm gap is a good first try. The 0.10 mm samples may fuse. Let all samples cool, then test by hand without forcing a stuck joint.

| From the front edge of the plate | What to do | Part to select |
| --- | --- | --- |
| 1 · Mast | Hold the wide foot and turn the numbered grip. Check wobble. | 06 |
| 2 · Hex hub | Insert the hex key and turn the tab through a full revolution. | 05, 09 and the hinge in 24 |
| 3 · Swivel | Seat the rectangular tongue in its gauge. Fit the carrier over the diamond peg. Turn the carrier while applying light upward pressure. | 11 for steering |
| 4 · Auger | Hold the tab and gently turn the shaft. | 10 |
| 5 · Fixed joints | Try the square key through the round frame gauge and into the blind block. The hex key, carrier and rectangular socket serve the rows above. | Shared parts |
| 6 · Axle gauge | Save this bar to align the three axles on each side. Its arrow points forward. | All moving builds |
| Back edge · Five slide pairs | Slide each short channel over its matching dovetail. Check for binding or wobble along the whole track. | 24 and 25 |

Select the smallest gap that turns smoothly for each joint. For wheels, favor free rolling. For the mast, check lateral play. A tight spot once per turn can come from a seam or an out-of-round surface. Inspect the seam in the slicer preview and check for a raised ridge before changing clearances.

[0.10 mm](0.10mm/) · [0.20 mm](0.20mm/) · [0.30 mm](0.30mm/) · [0.40 mm](0.40mm/) · [0.50 mm](0.50mm/)

## Print by color

Print each row in **your build** once. The 3MF plates already include the quantities shown. A loose STL in a table is an additional single piece. Other STLs are for individual parts or for mixing bearing fits. Use one clearance for the linkage and feed plates. The fixed pieces are in [Common](Common/). Each Gap link below opens the 0.30 mm file. Substitute the equivalent file in your chosen folder as needed.

Use **matte black** for all six wheels. Keep each tire and its insert together. Use white for the body, silver gray for the structural parts and orange for the listed hardware. The same six 05 wheel assemblies fit all four moving rovers. Keep adhesive and paint away from moving surfaces.

### Rolling · 9 pieces

[Open the 6-step illustrated manual](Manuals/PROMISE-Rolling.pdf)

| Filament | Folder | File | Contents | Units |
| --- | --- | --- | --- | ---: |
| White | Common | [Rolling-white.3mf](Common/Rolling-white.3mf) | 14 body | 1 |
| Silver gray | Common | [Rolling-gray.3mf](Common/Rolling-gray.3mf) | 15 runner ×2 | 2 |
| Matte black | Gap | [05-Matte-black.3mf](0.30mm/05-Matte-black.3mf) | 05 wheel ×6 | 6 |

### Straight · 19 pieces

[Open the 14-step illustrated manual](Manuals/PROMISE-Straight.pdf)

| Filament | Folder | File | Contents | Units |
| --- | --- | --- | --- | ---: |
| White | Common | [White.3mf](Common/White.3mf) | 01 chassis · 07 camera | 2 |
| Orange | Common | [Orange.3mf](Common/Orange.3mf) | 04 frame key ×4 · 08 drill seat | 5 |
| Silver gray | Common | [Gray-straight.3mf](Common/Gray-straight.3mf) | 03 side frame ×2 · 02 power pod | 3 |
| Matte black | Gap | [05-Matte-black.3mf](0.30mm/05-Matte-black.3mf) | 05 wheel ×6 | 6 |
| Silver gray | Gap | [06-09-Gray.3mf](0.30mm/06-09-Gray.3mf) | 06 mast · 09 drill rail | 2 |
| Orange | Gap | [10-Auger.stl](0.30mm/10-Auger.stl) | 10 auger | 1 |

### Steering · 27 pieces

[Open the 20-step illustrated manual](Manuals/PROMISE-Steering.pdf)

| Filament | Folder | File | Contents | Units |
| --- | --- | --- | --- | ---: |
| White | Common | [White.3mf](Common/White.3mf) | 01 chassis · 07 camera | 2 |
| Orange | Common | [Orange.3mf](Common/Orange.3mf) | 04 frame key ×4 · 08 drill seat | 5 |
| Silver gray | Common | [Gray-steering.3mf](Common/Gray-steering.3mf) | 03 side frame ×2 · 02 power pod · 12 carrier ×4 | 7 |
| Matte black | Gap | [05-Matte-black.3mf](0.30mm/05-Matte-black.3mf) | 05 wheel ×6 | 6 |
| Silver gray | Gap | [06-09-Gray.3mf](0.30mm/06-09-Gray.3mf) | 06 mast · 09 drill rail | 2 |
| Orange | Gap | [10-Auger.stl](0.30mm/10-Auger.stl) | 10 auger | 1 |
| Silver gray | Gap | [11-Gray.3mf](0.30mm/11-Gray.3mf) | 11 swivel ×4 | 4 |

### Rocker-bogie · 34 pieces

[Open the 30-step illustrated manual](Manuals/PROMISE-Rocker-bogie.pdf)

| Filament | Folder | File | Contents | Units |
| --- | --- | --- | --- | ---: |
| White | Common | [Tub-white.3mf](Common/Tub-white.3mf) | 16 tub | 1 |
| White | Common | [Deck-white.3mf](Common/Deck-white.3mf) | 17 deck · 07 camera | 2 |
| Silver gray | Common | [Terrain-gray.3mf](Common/Terrain-gray.3mf) | 22 bogie ×2 · 02 power pod · 12 carrier ×4 | 7 |
| Orange | Common | [Terrain-orange.3mf](Common/Terrain-orange.3mf) | 18 crank ×2 · 08 drill seat · 20 keeper · 26 lock pin | 5 |
| Orange | Gap | [Linkage-orange.3mf](0.30mm/Linkage-orange.3mf) | 19 equalizer · 23 bogie pin ×2 | 3 |
| Silver gray | Gap | [Feed-gray.3mf](0.30mm/Feed-gray.3mf) | 21 rocker ×2 · 24 guide · 25 slide | 4 |
| Silver gray | Gap | [11-Gray.3mf](0.30mm/11-Gray.3mf) | 11 swivel ×4 | 4 |
| Matte black | Gap | [05-Matte-black.3mf](0.30mm/05-Matte-black.3mf) | 05 wheel ×6 | 6 |
| Silver gray | Gap | [06-Mast.stl](0.30mm/06-Mast.stl) | 06 mast | 1 |
| Orange | Gap | [10-Auger.stl](0.30mm/10-Auger.stl) | 10 auger | 1 |

## Assembly notes

Work on a flat surface. The two light arrays mark the front. Name left and right from behind the rover. Dry-fit every joint. Use small dots of compatible gel adhesive on fixed faces only. See the manual for each insertion direction and the order of the two sides.

### Rolling

1. Place the white body upright. Line up the right runner on the two shaped side lugs, higher hole forward. The three hex posts face out. Check them with the arrow gauge, remove the gauge and bond the mounting flats. Repeat on the left.
2. Push three wheels per side onto the posts, deep rim outward. Press on the insert. Use one dot of adhesive on a stationary hex flat. Spin every wheel and check all six treads touch the table.

### Straight and steering

1. Dry-fit all joints. The two square light arrays mark the front. Left and right are as seen from behind. Seat the 02 pod at the rear with its ribs sloping up toward the back. Bond its two tabs.
2. Point the higher key hole of each 03 frame toward the front. Axles face out. For steering, push each 11 tongue in until the shoulder touches the frame and the flat top bears against the roof of the socket. The circular cap faces up. Slide a 12 carrier onto each downward diamond peg. Seat the broad face of the carrier against the circular bearing surface. The post points out and the long leg is inboard. Straight frames already have three axles.
3. Before mounting wheels, slide the arrow bar over the three bare posts with its arrow toward the front. Flip it over for the opposite side. All shoulders should meet the same flat face of the bar without forcing it. Check the fit, then remove the bar. If the middle post sits low, check for a tilted tongue or a carrier that rocks on a burr.
4. Bond the rectangular tongues and fixed diamond flats sparingly. Hold the alignment while curing. Keep glue off the sliding circular land, the bearing gap and the gauge. Mount the frames with two 04 keys per side, pressing the heads flat. Keep the chassis level.
5. Slide each 05 wheel onto its post from the bed side, deep rim outward. Press on the hex insert until it meets the shoulder. Use a tiny dot of compatible gel adhesive on a hex flat only. Verify all six wheels touch a flat surface and turn freely.
6. Set the 06 mast into the deck and bond the stationary outer edge. Keep the spindle clear. Bond the 07 camera to the square peg with the lenses forward.
7. Seat 08 in the front deck slot with the hex post pointing away from the mast. Slide the 09 rail onto 08 and rest the arm on the rear stops. Check the swing, then bond only the fixed insert and the seat base. Attach the stationary ring of 10 over the round relief on the front of the rail. Let adhesive cure, then check both motions.

### Rocker-bogie

1. Couple the two 18 cranks to the forks of 19 before lowering all three into tub 16. Start 10 mm forward, slide back into the bearing and secure keeper 20 only at its tongue. Leave the deck open.
2. On the right side, overlap 21 and 22. Install 23 from outside. Bond only the square tip to 22. Fit the two 11 swivels and 12 carriers. Hold the arms level and check the three bare posts with the gauge before bonding the fixed flats.
3. Support the crank from the open top. Insert the shaft on 21 from outside. Bond its square end inside 18 and leave the round shaft dry. Repeat on the left side. Raising one front axle should lower the other. Check each bogie swings independently.
4. Fit deck 17 after testing the linkage. Use removable adhesive dots at the outer rim for access. Seat 02 at the rear. Mount all six wheels and the mast and camera as shown in the manual.
5. Fit 08, place the 24 hinge on the hex post, then slide 25 onto the dovetail from the front. Pin the forward hole with 26. Bond only the stationary ring of 10 to the slide. Let the adhesive cure.
6. **Lower the drill** on a level surface. Raise the pinned rail 90° until the tip points down. Hold the slide, pull 26 and lower the carriage 70.1 mm. Pin the upper hole. Retract and pin before folding or rolling. The drill is a hand-operated display mechanism.

## Joint dimensions

The gap folders change rotating and sliding clearances. All fixed sockets and pegs use the same dimensions across folders. Press shoulders fully home. Avoid using a thick glue layer to set axle height.

| Joint | Peg → socket, mm | Per face | Engagement |
| --- | --- | --- | --- |
| 04 key through 03 and into 01 | 6.16 → 6.44 / 6.46 | 0.14 / 0.15 | 11.20 through frame plus 9.70 into chassis. 0.30 left in blind recess. |
| 11 tongue into 03, 21 or 22 | 9.20 × 8.20 → 9.48 × 8.48 | 0.14 centered | 10.40 through. Seat against the roof. |
| 11 diamond into 12 | 7.02 → 7.30 across flats | 0.14 | 8.20 through |
| Wheel and drill hex | 7.10 → 7.40 across flats | 0.15 | 12.40 through |
| 06 peg into 07 | 6.14 → 6.42 | 0.14 | 4.60 in a 4.87 blind socket |
| 21 square into 18 | 7.04 → 7.34 | 0.15 | Bond only the square in the crank |
| 23 square into 22 | 6.38 → 6.68 | 0.15 | Keep the round shoulder free |

A small bevel at a tip can leave a visible line. The flat bearing faces set the height. CAD checks cover the moving builds and all five gaps. Real fit still depends on the machine, filament and assembly.

Geometry derived from NASA/JPL-Caltech PROMISE visualization assets. No NASA endorsement is implied.
