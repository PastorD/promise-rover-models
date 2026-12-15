# Generate and verify the 1:12 FDM kit

Use Python 3.12 from the repository root. The geometry is dimensioned in millimeters with +X forward, +Y left and +Z up. Run in a fresh output directory.

```sh
python3.12 -m venv .build-fdm-env
. .build-fdm-env/bin/activate
python -m pip install -r printing/Source/requirements.txt
python printing/Source/generate.py .build-fdm
python printing/Source/verify.py .build-fdm/FDM
```

The generator writes production STLs, grouped 3MFs, one calibration plate and both reference scenes. Move verified print files into `printing/FDM/` and the generated viewer files into `printing/assets/`. Keep the Markdown guide with the kit. Static photographs and renderings are separate from the generated geometry. The site builder runs with Python alone.

- `common.py`, `structure.py` and `moving.py` define solid primitives, fixed interfaces and bearings. `steering.py` defines the frame, thrust land, carrier and steering motions.
- `samples.py` and `marks.py` define the samples, numeric labels and axle alignment gauge. `generate.py` selects each gap and defines every plate layout.
- `assembly.py` and `build_steering.py` place solids and assign viewer properties. The browser and reference GLBs show the 0.30 mm geometry.
- `verify.py` reopens 3MFs with lib3mf and trimesh, compares plate placements and mesh data to the generator, checks shell count, winding and self-intersections, and samples layers at 0.16 mm after a 0.20 mm first layer. It checks the intended sliding contact, bare-axle gauge, wheel heights, track widths and moving clearances. Run with Python assertions enabled. See [Checks.txt](Checks.txt).

The cross-section scan flags free starts. A nonzero area outside the preceding layer offset may indicate a short bridge or overhang. Inspect socket roofs in the slicer. CAD contact and gap measurements do not predict friction, shrinkage or glue thickness.
