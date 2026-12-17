# Generate and verify the five PROMISE FDM builds

Run from the repository root with Python 3.12, assertions enabled, and a fresh target directory. The geometry uses millimeters with +X forward, +Y left and +Z up. Only regenerating the illustrations needs a C++ compiler, Pillow, ReportLab and TrueType fonts. Use DejaVu Sans in `/usr/share/fonts/truetype/dejavu` or point `DM_SANS` at a directory containing `DMSans_400Regular.ttf` and `DMSans_700Bold.ttf`.

```sh
python3.12 -m venv .build-fdm-env
. .build-fdm-env/bin/activate
python -m pip install -r printing/Source/requirements.txt
python printing/Source/generate.py .build-fdm
python printing/Source/verify.py .build-fdm/FDM
python printing/Source/exercise.py
```

The generator writes 76 STL files, 37 plates including one calibration plate, the shared WebGL parts and two GLB reference scenes. After verification, copy the contents of `.build-fdm/FDM/` to `printing/FDM/` and `.build-fdm/assets/` to `printing/assets/`. Retain the Markdown guide. Then regenerate the five browser inventories, additional viewer meshes, gallery and illustrated manuals in place.

```sh
python printing/Source/publish.py
python printing/Source/gallery.py
python printing/Source/manuals.py
python printing/build.py
```

The last command uses the checked-in assets and the Python standard library. It works without the CAD environment. Open `.build-printing/index.html` or extract `.build-printing/PROMISE-FDM.zip` and open `Guide.html`. The site builder checks the plate counts and part selections and includes the five PDFs in the offline guide.

## Model sources

- `common.py`, `structure.py` and `moving.py` define solids, fixed sockets and bearings. `steering.py` defines the steering frame, thrust land and carrier.
- `compact.py` defines the fused body, runners and single solid. `suspension.py` defines the split case, rocker shafts, cranks, equalizer and bogies. `feed.py` defines the captive hinge, dovetail, sliding carriage and removable pin.
- `samples.py` and `marks.py` define the coupons, numeric labels and axle gauge. `generate.py` and `levels.py` define the plates, running gaps, slide coupons and installed inventory.
- `assembly.py` and `build_steering.py` place the shared solids. `publish.py` maps the additional solids and motion groups onto the shared data. The browser and reference GLBs use the 0.30 mm geometry.
- `plans.py` lists the plates and the sequence of operations. Each printed piece enters the sequence once. `manuals.py` and `gallery.py` render the solids with `illustrate.py` and `illustrate.cpp`. The drawing code builds a temporary shared library using `c++` on Linux.

## Checks

`verify.py` reopens the 3MF files with lib3mf and trimesh, checks placements against the generator, verifies closed oriented solids and tests for self-intersections. It samples the moving kits and test parts at 0.16 mm after a 0.20 mm first layer. It checks the wheel heights, track width, fixed frame alignment, steering poses and bearing clearances. The one-piece model needs slicer-generated bed supports and is excluded from the unsupported-island scan.

`exercise.py` checks neutral assembly, crank and shaft insertion, dovetail assembly, drill lift and slide, level contact, coupled rockers and bogies at five clearances. Poses include ±7° rocker and ±12° bogie angles. The tested poses do not establish physical travel limits. The drill tip reaches Z = 0 after 70.1 mm of vertical travel in the level pose.

See [Checks.txt](Checks.txt) for the geometric checks. A nonzero area beyond the preceding layer offset can indicate a short bridge or overhang. Inspect socket roofs and the clearances around captive parts in the slicer. The one-piece display was sliced at 100%, 50% and 25% with bed-only supports. These checks cannot measure actual friction, shrinkage, glue thickness or print strength.
