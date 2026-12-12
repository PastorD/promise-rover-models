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

Edit `moving.py` for the captive joints, `structure.py` for the body and frames, and `common.py` for the solid primitives. Keep each hub and its rotor grouped. Compare the generated files with the committed plates before replacing them. Renders, plate diagrams, viewer data and the reference GLB are snapshots of the supplied design and need updating separately after geometry changes.
