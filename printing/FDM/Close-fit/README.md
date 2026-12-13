# PROMISE 1:12 · 0.20 and 0.30 mm bearing fits

**For a loose camera turret, start with [00-Mast-fit.3mf](Tests/00-Mast-fit.3mf).** Both short grips reproduce the complete rotating joint in part 06. Each foot fits the same circular seat in the original chassis. The numbers give the nominal radial gap on one side. They correspond to 0.40 and 0.60 mm of total diametral clearance.

![Two short test masts with 0.2 and 0.3 raised on the grips](test.jpg)

The colors show which part moves. Each sample prints in one material. The pair occupies 56.4 × 22.4 mm on the bed and stands 24.84 mm tall.

## Check the mast you already have

Hold the wide outer foot still and turn the tall stem. If the **whole foot** turns in the deck, the fixed mount needs attention. The original 22.40 mm foot sits in a 22.96 mm recess. It is designed for bonding. If only the **spindle** feels loose, use the smaller gaps below. Tighter clearance can reduce wobble. It cannot guarantee a particular turning resistance.

## Print one small test plate

1. Use your usual Centauri Carbon profile, filament and cooling, with the original orientations at 100% in millimeters. A starting point is a 0.4 mm nozzle, 0.20 mm first layer, 0.16 mm layers, four walls and 15% infill.
2. Leave the two shells of each part together. Turn off supports, rafts, internal brims and gap-closing mesh repairs. Check the annular space in the layer preview, especially at the first layer and the sloping retaining shoulders. Use the same settings for the final part.
3. Let the parts cool. Hold the base and turn the numbered grip gently through one full revolution. Check for binding, drag and sideways play. Skip a sample if it needs force. Try the 0.3 first, then the 0.2. The 0.2 is more likely to fuse.
4. Print just the chosen full-height 06. Dry-fit your existing 07 camera and check the play at the top. The long mast makes any small wobble easier to feel. If the old camera is permanently glued on, use the spare 07 file in the download.
5. Once the fit is right, bond the head to the square peg. Use a small dot of thick adhesive on the outer edge of the stationary foot in the deck. Keep the spindle, its gap and the central relief free of adhesive. Avoid prying out a permanently bonded foot.

| Choice | Replacement mast | Individual moving parts and full plates |
| --- | --- | --- |
| 0.20 mm · smallest gap | [06-Mast.3mf](0.20mm/06-Mast.3mf) · [STL](0.20mm/06-Mast.stl) | [0.20mm](0.20mm/) |
| 0.30 mm · intermediate gap | [06-Mast.3mf](0.30mm/06-Mast.3mf) · [STL](0.30mm/06-Mast.stl) | [0.30mm](0.30mm/) |

If both bind, keep the original 0.40 mm bearing. The original 0.40 and 0.50 mm parts are still available in the standard and loose-fit kits.

## Optional full builds and other joints

You can mix fits by part. Keep wheels that already roll freely. The chassis, camera, keys, hex posts and sockets are unchanged. Only the bearings need to be tested. The 3MF files contain geometry and positions. Select the machine and filament in your slicer.

| Goal | What to print |
| --- | --- |
| Replace the camera turret | Just 06-Mast from the chosen folder. No new plate A or B is needed. |
| Compare hub fits | [00-Hub-fit.3mf](Tests/00-Hub-fit.3mf) has two numbered rings and one hex key. Hold the key still and turn the rings. |
| Compare steering pivots | [00-Swivel-fit.3mf](Tests/00-Swivel-fit.3mf) has two numbered pivots, one carrier and a socket gauge. Seat the carrier on each diamond peg to test yaw. |
| Straight-wheel rover | One A-Chassis and one B-Running-gear. The six wheels roll. |
| Four-wheel steering rover | One A-Chassis and one B-Steering. All six wheels roll and all four corner wheels swivel. |
| Separate wheel color or fit | Replace B-Steering with Retrofit plus Wheels-only. Skip Wheels-only if six loose wheels are available. |

The two complete builds each apply the selected gap to every captive bearing on that plate. The 0.20 mm auger and steering pivots may bind even if the mast turns. Test each joint before gluing. If only the mast needs a smaller gap, use your existing set for the other parts.

The numbered STL files cover the five moving assemblies. They are alternatives to printing full plates. Use six 05 wheels, one 06 mast, one 09 drill rail, one 10 auger and, only for steering, four 11 swivels. The downloadable ZIP also includes the unchanged parts under STL-common. Use either pair of 03 frames with its corresponding assembly. Only the steering version needs four 12 carriers. Both versions use four 04 keys. Print one each of 01, 02, 07 and 08.

See the [original assembly guide](https://pastord.github.io/promise-rover-models/#build) or the steering guide included in the ZIP. Use these instructions for the smaller fits and the main guides for assembly. See [Checks.txt](Checks.txt) for the digital results. Physical fit and friction depend on the printer and material.
