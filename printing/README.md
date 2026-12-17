# Print the PROMISE rover

[Open the illustrated guide](https://pastord.github.io/promise-rover-models/printing/) · [Explore all five builds in 3D](https://pastord.github.io/promise-rover-models/printing/#view)

![PROMISE with a linked suspension, a lowered drill and matte black wheels](assets/terrain.jpg)

## Choose a filament model

| Build | Pieces | Joints | Colors | What moves | Illustrated manual |
| --- | ---: | ---: | ---: | --- | --- |
| **One piece** | 1 | 0 | 1 | Fixed body, wheels, mast and drill | [3 steps · PDF](FDM/Manuals/PROMISE-One-piece.pdf) |
| **Rolling** | 9 | 6 | 3 | Six wheels roll. Everything else is fixed. | [6 steps · PDF](FDM/Manuals/PROMISE-Rolling.pdf) |
| **Straight** | 19 | 9 | 4 | Six wheels roll, mast turns, drill folds and auger spins | [14 steps · PDF](FDM/Manuals/PROMISE-Straight.pdf) |
| **Steering** | 27 | 13 | 4 | Straight motions plus four steering pivots | [20 steps · PDF](FDM/Manuals/PROMISE-Steering.pdf) |
| **Rocker-bogie** | 34 | 19 | 4 | Steering motions plus linked rockers, two bogies, a balance beam and a sliding drill | [30 steps · PDF](FDM/Manuals/PROMISE-Rocker-bogie.pdf) |

Count one piece per printed unit, including a captive wheel with its hub. Count each rotating pivot or slide as one joint. Colors are suggested filament colors. The test plate, temporary gauge and supports are excluded.

Use the [printing and assembly instructions](FDM/README.md) for filament choices, bed orientation and joint dimensions.

## First prints

| Build | First print | Guide |
| --- | --- | --- |
| One-piece FDM · 1:12, 1:24 or 1:48 | [Display plate](FDM/Common/Display.3mf) | [Scaling and support removal](FDM/Manuals/PROMISE-One-piece.pdf) |
| Moving FDM · 1:12 | [One calibration plate](FDM/00-Fit-tests.3mf) | [Select a gap, print by color and assemble](FDM/README.md) |
| 1:30 resin · Phrozen Sonic Mini 8K | [Supported STL](https://pastord.github.io/promise-rover-models/printing/Resin/PROMISE-1-30-supported.stl) | [Resin settings and other orientations](Resin/README.md) |
| Tree ornament | [3MF](Ornament/PROMISE-Ornament-Right.3mf) | [STL](Ornament/PROMISE-Ornament-Right.stl) · Print flat, letters up. For two colors change after 2.6 mm. |

The moving kits use [Common](FDM/Common/) plus a choice of [0.10](FDM/0.10mm/), [0.20](FDM/0.20mm/), [0.30](FDM/0.30mm/), [0.40](FDM/0.40mm/) or [0.50 mm](FDM/0.50mm/) running clearance per side. Choose the gap for each moving joint from the numbered samples. Use white for the body, silver gray for the structure, orange for the keys, drill seat and auger, and **matte black for the six wheels**.

### Match the numbered samples

![Fit plate with slide pairs at the back, an axle bar, fixed gauges, augers, swivels, hubs and mast samples](assets/tests.jpg)

Read each row from **0.10 mm on the left to 0.50 mm on the right**. Try 0.30 mm first. Check for a full turn without binding. The [color list](FDM/README.md#print-by-color) gives the required plates and quantities. Save the bar to check both sides before attaching the wheels.

![Three-post check with the arrow toward the front of the rover](assets/bar.jpg)

## Preview and download

Open **3D printing** in the [rover explorer](https://pastord.github.io/promise-rover-models/). For a branch preview, download **PROMISE-explorer** from the [Pages workflow](https://github.com/PastorD/promise-rover-models/actions/workflows/pages.yml). Extract the archive and [serve the combined site locally](../web/README.md). The guide opens at `/printing/`. Preview artifacts expire after 14 days.

To work offline, extract [PROMISE-FDM.zip](https://pastord.github.io/promise-rover-models/printing/PROMISE-FDM.zip) and open **Guide.html**. The preview archive contains the same kit under `printing/`. The viewer uses WebGL 2 and includes an image fallback.

## Build the guide

For the guide alone, run `python3 printing/build.py` from the repository root with Python 3.10 or newer. Open `.build-printing/index.html`. This build needs no CAD packages or LFS downloads. See [source and full geometry checks](Source/README.md) to regenerate the meshes.

The [combined site build](../web/README.md) runs the same checks and exports under `.build-pages/printing/`. The [Pages workflow](../.github/workflows/pages.yml) publishes all tabs together. The `feature/print-levels` branch builds a preview.

Based on NASA/JPL-Caltech PROMISE visualization assets. See [NOTICE.md](../NOTICE.md) and [LICENSE](../LICENSE).
