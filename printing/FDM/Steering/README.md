# PROMISE 1:12 · Four-wheel steering

Open **PROMISE-Steering.html** in the downloaded kit for the interactive model, exploded corner view and assembly steps. Try **Top view** and **Pivot stance**. The front and rear wheels swivel independently by hand. The middle wheels point straight ahead. All six wheels roll. The side frames remain rigid.

In a checkout, open `printing/FDM/Steering/index.html` for the same guide. The original A plates are under `printing/FDM/Plates/` and `printing/FDM/Loose-fit/`. To build the ZIP files from the repository root, run `python3 printing/build.py`. Both ZIPs appear under `.build-printing/`.

The [0.20 and 0.30 mm mast options](https://pastord.github.io/promise-rover-models/#mast-fit) also work with this kit. You can keep the original wheels, steering and drill.

## Start with the tests

- **Test/00-Steering-fit.3mf** has two real captive pivots, a carrier and a rectangular socket gauge. Try the tongue in the gauge. Slip the carrier’s diamond socket onto each downward peg and rotate it while holding the housing. One raised bar identifies Standard (0.40 mm radial gap). Two bars identify Loose-fit (0.50 mm). Start with Standard if it turns smoothly.
- **Test/00-Check-fit.3mf** in the complete kit tests the original rolling bearings. Use the flat tab for Standard and raised tab for Loose-fit. If both tests bind, tune the first layer and flow before printing the rover.
- Use the intended filament and nozzle for each test. The loose option increases the running clearance. It leaves the fixed sockets unchanged. Leave captive shells grouped.

## Choose one route

| Starting point | Print |
| --- | --- |
| New rover | One A-Chassis and one B-Steering from the selected fit folder. This makes 27 units. |
| Original plate A is ready | One B-Steering. It replaces B-Running-gear. |
| Original plate A and six unglued wheels are ready | One Retrofit. It makes two 03 frames, four 11 pivots and four 12 carriers. |
| Different wheel color or bearing fit | Use A plus Retrofit and Wheels-only from the Separate folder instead of B. |

The **retrofit ZIP** contains only the steering test, ten replacement parts, instructions and checks. Select one Retrofit plate from Standard or Loose-fit. The **full ZIP** includes both routes, the assembled reference GLB and generator source. In the full kit, shared STLs are under STL and clearance-dependent parts are in its Standard and Loose-fit subfolders. When printing individual STLs, choose one fit per part. Use six wheels, four keys, four pivots and four carriers. Print one of each remaining part, including one left and one right frame.

Start with 0.4 mm nozzle, PLA, 0.20 mm first layer, 0.16 mm layers, four walls, five top and bottom layers and 15–18% infill. Use 100% scale and the saved orientations. Disable supports, rafts, inner brims and automatic gap repairs. Inspect the empty ring around each spindle in the slice preview. The 3MF files contain geometry and placement. Select your own Centauri Carbon machine and material profiles.

## Assemble the steering

1. Dry-fit everything before applying adhesive. Orient the side frames with the single center post facing out and the higher key hole forward. The side names are as seen from behind.
2. Push each pivot tongue into a frame socket. The broad flat cap faces up. Bond the rectangular tongue only. The round pin must turn freely.
3. Seat a carrier on the downward diamond peg. When straight, the long leg is inboard and the horizontal hex post points out. Bond only the peg tip.
4. Mount a wheel with the deep open rim outward. Put gel only on a hex flat touching the stationary hub insert. Let it cure and check both rotations. Keep glue well clear of all circular gaps.
5. Push the four keys through the frames into the chassis and bond the fixed faces. Use the same rolling wheels on the center posts. The HTML guide covers the pod, mast, drill and auger.

A bonded straight-wheel rover may need new keys, wheels or a chassis. Avoid forcing glued joints apart. The pivots have no linkage or steering lock. Each carrier can turn through 360 degrees in the digital model. These parts have been checked geometrically and await a physical print.

Based on NASA/JPL-Caltech visualization assets. The [Morethan3D Perseverance assembly guide](https://morethan3d.com/how-to-print-assemble-the-perseverance/) inspired the separate steering units. The captured bearings, connectors and carriers are original PROMISE geometry.
