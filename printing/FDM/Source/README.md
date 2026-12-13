# Rebuild the FDM parts

The generators create the printable parts from their dimensions in millimeters. They run independently of Blender, the simulation GLB and ROS. From the repository root with Python 3.12, use a separate working directory.

```sh
python3.12 -m venv .build-fdm-env
. .build-fdm-env/bin/activate
python -m pip install -r printing/FDM/Source/requirements.txt
mkdir -p .build-fdm
cd .build-fdm
python ../printing/FDM/Source/package_fdm.py
python ../printing/FDM/Source/assembly.py
python ../printing/FDM/Source/layers.py
```

- `package_fdm.py` writes the STL files, fit test and both 3MF sets under `kit/FDM/`. It checks solid counts, plate bounds, part spacing and the lib3mf import.
- `assembly.py` assembles the parts, reports collisions and samples the hinge, mast and wheel motion. It saves individual meshes under `models/` and their positions and colors in `scene.json`. Positive X points forward, Y points left and Z points up.
- `layers.py` checks the standard parts in their bed orientations at 0.16 mm. Review reported islands and bridges in your own slicer.

## Four-wheel steering

Run these commands from the same `.build-fdm` directory after installing the dependencies. The steering generator imports the common dimensions and builds its own assembly. It does not need a previous export.

```sh
python ../printing/FDM/Source/build_steering.py steering
python ../printing/FDM/Source/verify_steering.py steering
```

From an extracted steering kit, use the following commands in a Python 3.12 virtual environment at the top level of the kit.

```sh
python -m pip install -r Source/requirements.txt
python Source/build_steering.py regenerated
python Source/verify_steering.py regenerated
```

Edit `steering.py` for the replacement frames, pivot and carrier. The steering export includes seven 3MF plates, five STLs, the assembled GLB and the viewer geometry. The chassis and rolling wheel source remains common to both kits. The verifier checks plate layout, mesh integrity, layer starts, assembly collisions, the corner swept volumes and both bearing gaps. See `Checks.txt` for the supplied results. The illustrated images are separate renders.

## 0.20 and 0.30 mm fits

From the repository checkout, use the same Python environment and the `.build-fdm` working directory. The two commands read the five original plate layouts in `printing/FDM` to preserve the fixed objects and placements. When running outside the checkout, pass `--base` with the path to that directory. The original steering ZIP alone does not include all five layouts.

```sh
python ../printing/FDM/Source/build_close_fit.py closer
python ../printing/FDM/Source/verify_close_fit.py closer
```

The mast coupon uses the full part 06 bearing and replaces the upper post with a numbered grip. The hub coupon keeps the hex interface. The steering sample uses the production pivot. Tests compare the lower 15.9 mm of the mast with the sample, verify the actual meshes and transforms in every plate, and check free starts, moving clearances and assembled poses. The closer wheel fits have a larger entry bevel to clear the original axle shoulder.

## Shared parts

Edit `moving.py` for the captive joints, `structure.py` for the body and frames, and `common.py` for the solid primitives. Keep each hub and its rotor grouped. Compare the generated files with the committed plates before replacing them. Renders, plate diagrams, viewer data and the reference GLB are snapshots of the supplied design and need updating separately after geometry changes.
