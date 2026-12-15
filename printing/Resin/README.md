# PROMISE resin model

[Resin guide and STL downloads](https://pastord.github.io/promise-rover-models/printing/#resin) · [Repaired 1:30 GLB in meters](PROMISE-1-30-repaired.glb.zip) · [Mesh checks](Checks/meshes.txt) · [Layer checks](Checks/layers.txt)

The model is a single rigid piece. Thin wires and detached fragments were removed or integrated. Reinforced wheel spokes, hubs and the camera housing replace fragile details. Gaps around the suspension and between spokes are intentional.

## Choose one file

| File | Bounds in mm | Volume | When to use |
| --- | --- | --- | --- |
| [1:30 supported](https://pastord.github.io/promise-rover-models/printing/Resin/PROMISE-1-30-supported.stl) | 125.16 × 69.92 × 125.06 | 89.5 mL | First choice for the Phrozen Sonic Mini 8K. Raft and supports included. |
| [1:30 angled](https://pastord.github.io/promise-rover-models/printing/Resin/PROMISE-1-30-angled.stl) | 121.24 × 68.09 × 118.06 | 64.2 mL | Add your own supports. |
| [1:32 angled](https://pastord.github.io/promise-rover-models/printing/Resin/PROMISE-1-32-angled.stl) | 113.67 × 66.58 × 110.48 | 52.9 mL | More space for your own raft and supports. |
| [1:30 level](https://pastord.github.io/promise-rover-models/printing/Resin/PROMISE-1-30-level.stl) | 100.54 × 90.67 × 67.67 | 64.2 mL | Editing or display. Rotate before slicing. |

For an unpublished branch or an offline build, run `python3 printing/build.py` from the repository root. The STL files appear in `.build-printing/Resin/`. The compressed binary PLY files in [meshes](meshes/) preserve the millimeter coordinates, triangle order and winding. The exporter recomputes the normals. The GLB uses Y up and meters.

## Slice on a Sonic Mini 8K

1. Use the actual machine profile and import in **millimeters at 100%**. Use a calibrated exposure for your resin. A starting point is 0.05 mm layers with a tough or ABS-like resin.
2. For the supported model, preserve the rotation, center on the plate and set the raft flat at Z = 0. Disable additional supports, rafts and hollowing. The 69.92 mm footprint leaves about **1.04 mm per side** across a 72 mm bed. Check the usable width of your profile.
3. If the raft clips, choose 1:32 angled. For either bare angled version, lift about 7 mm and create a new raft and supports. Recheck the footprint after adding them.
4. Inspect the sliced layers for islands and clipped pixels, especially at the rims, mast, drill and power pod. Follow the resin manufacturer's cleaning and curing instructions. Clip outside braces in sections, support the body and cut delicate contacts individually. Check inside each rim.

These are digital geometry checks. Resin behavior, exposure, peel forces and support removal still need a physical test. The estimated volumes exclude handling losses.

To repeat the supported layer scan on Linux, run the following from the repository root after building the downloads.

```sh
g++ -O3 -std=c++17 printing/Resin/Checks/layercheck.cpp -o .build-layercheck
./.build-layercheck .build-printing/Resin/PROMISE-1-30-supported.stl 0.05 0.5
```
