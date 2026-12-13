# Print the PROMISE rover · 1:12 FDM

**[Print the fit plate first](00-Fit-tests.3mf)** · [Common parts](Common/) · [Illustrated guide](https://pastord.github.io/promise-rover-models/#fdm) · [Download a preview](https://github.com/PastorD/promise-rover-models/actions/workflows/printing-pages.yml)

In the downloaded kit, open **Guide.html** for the interactive assembly and color list.

Choose straight wheels (19 printed units) or four-wheel steering (27 units). All six wheels roll. The mast swivels, the drill folds and the auger spins. The side frames are rigid. In the straight-ahead pose with the drill stowed, both builds measure 268 × 204.4 × 169.2 mm.

## Choose the clearances

Use a 256 × 256 mm bed, millimeters and 100% scale. Keep the saved orientations and the two nested shells of each moving part together. The 3MF files contain geometry and placement. Select your own machine and material settings. Start with a 0.4 mm nozzle, 0.20 mm first layer, 0.16 mm layers, four walls, five top and bottom layers and 15–18% infill. Disable supports, rafts, internal brims and gap-closing mesh repairs. Preview the empty rings around the spindles.

The five columns run left to right in order of **radial gap per side**. Use the same filament, cooling and seam settings you intend to use on the rover. A 0.30 mm gap is a good first try. The 0.10 mm samples may fuse. Let all samples cool, then test by hand without forcing a stuck joint.

| From the front edge of the plate | What to do | Part to select |
| --- | --- | --- |
| 1 · Mast | Hold the wide foot and turn the numbered grip. Check wobble. | 06 |
| 2 · Hex hub | Insert the hex key and turn the tab through a full revolution. | 05 and 09 |
| 3 · Swivel | Seat the rectangular tongue in its gauge. Fit the carrier over the diamond peg. Turn the carrier while applying light upward pressure. | 11 for steering |
| 4 · Auger | Hold the tab and gently turn the shaft. | 10 |
| 5 · Fixed joints | Try the square key through the round frame gauge and into the blind block. The hex key, carrier and rectangular socket serve the rows above. | Shared parts |
| Back edge · Axle gauge | Save this bar to align the three axles on each side. Its arrow points forward. | Both frame styles |

Select the smallest gap that turns smoothly for each joint. For wheels, favor free rolling. For the mast, check lateral play. A tight spot once per turn can come from a seam or an out-of-round surface. Inspect the seam in the slicer preview and check for a raised ridge before changing clearances.

[0.10 mm](0.10mm/) · [0.20 mm](0.20mm/) · [0.30 mm](0.30mm/) · [0.40 mm](0.40mm/) · [0.50 mm](0.50mm/)

## Print by color

Use one row per print. Choose **one** of the two frame plates. Each 3MF already has the right quantities. Individual STLs let you split colors or use different gaps for the mast and drill. Do not also print duplicate STLs.

| Color and finish | Folder | File | Pieces |
| --- | --- | --- | --- |
| White | Common | White.3mf | 01 chassis, 07 camera |
| Orange | Common | Orange.3mf | Four 04 keys, 08 drill seat |
| Silver gray · steering | Common | Gray-steering.3mf | 02 power pod, left and right 03 steering frames, four 12 carriers |
| Silver gray · straight | Common | Gray-straight.3mf | 02 power pod, left and right 03 straight frames |
| **Matte black** | Selected gap | 05-Matte-black.3mf | Six 05 wheels, including hub inserts |
| Silver gray | Selected gap | 06-09-Gray.3mf | 06 mast and 09 rail |
| Orange | Selected gap | 10-Auger.stl | One 10 auger |
| Silver gray · steering only | Selected gap | 11-Gray.3mf | Four 11 swivels |

The colors are filament suggestions. Use a matte black spool for the wheels. Keep the hub and tire together in the same print. Avoid paint or adhesive on rotating faces.

## Assemble on a flat surface

1. Dry-fit all joints. The two square light arrays mark the front. Left and right are as seen from behind. Seat the 02 pod at the rear with its ribs sloping up toward the back. Bond its two tabs.
2. Point the higher key hole of each 03 frame toward the front. Axles face out. For steering, push each 11 tongue in until the shoulder touches the frame and the flat top bears against the roof of the socket. The circular cap faces up. Slide a 12 carrier onto each downward diamond peg. Seat the broad face of the carrier against the circular bearing surface. The post points out and the long leg is inboard. Straight frames already have three axles.
3. Before mounting wheels, slide the arrow bar over the three bare posts with its arrow toward the front. Flip it over for the opposite side. All shoulders should meet the same flat face of the bar without forcing it. Check the fit, then remove the bar. If the middle post sits low, check for a tilted tongue or a carrier that rocks on a burr.
4. Bond the rectangular tongues and fixed diamond flats sparingly. Hold the alignment while curing. Keep glue off the sliding circular land, the bearing gap and the gauge. Mount the frames with two 04 keys per side, pressing the heads flat. Keep the chassis level.
5. Slide each 05 wheel onto its post from the bed side, deep rim outward. Press on the hex insert until it meets the shoulder. Use a tiny dot of compatible gel adhesive on a hex flat only. Verify all six wheels touch a flat surface and turn freely.
6. Bond the 07 camera to the 06 square peg with the lenses forward. Bond only the stationary outer edge of the foot into the deck. Keep the spindle clear.
7. Slide the 09 rail onto 08. The seat post points away from the mast. Seat the rectangular foot in the front deck slot and rest the arm on the rear stops. Check the swing, then bond only the fixed insert and the seat base. Attach the stationary ring of 10 over the round relief on the front of the rail. Let adhesive cure, then check both motions.

## Joint dimensions

The gap folders change rotating clearances. All fixed sockets and pegs use the same dimensions across folders. Press shoulders fully home. Avoid using a thick glue layer to set axle height.

| Joint | Peg → socket, mm | Per face | Engagement |
| --- | --- | --- | --- |
| 04 key through 03 and into 01 | 6.16 → 6.44 / 6.46 | 0.14 / 0.15 | 11.20 through frame plus 9.70 into chassis. 0.30 left in blind recess. |
| 11 tongue into 03 | 9.20 × 8.20 → 9.48 × 8.48 | 0.14 centered | 10.40 through. Seat against the roof. |
| 11 diamond into 12 | 7.02 → 7.30 across flats | 0.14 | 8.20 through |
| Wheel and drill hex | 7.10 → 7.40 across flats | 0.15 | 12.40 through |
| 06 peg into 07 | 6.14 → 6.42 | 0.14 | 4.60 in a 4.87 blind socket |

A small bevel at a tip can leave a visible line. The flat bearing faces set the height. CAD checks cover both frames and all five gaps. Real fit still depends on the machine, filament and assembly.

Geometry derived from NASA/JPL-Caltech PROMISE visualization assets. No NASA endorsement is implied.
