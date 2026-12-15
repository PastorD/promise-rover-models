# Print the PROMISE rover

[Open the illustrated guide](https://pastord.github.io/promise-rover-models/printing/) · [Explore both frames in 3D](https://pastord.github.io/promise-rover-models/printing/#view)

![PROMISE in a pivot stance with matte black wheels](assets/rover.jpg)

| Build | First print | Guide |
| --- | --- | --- |
| 1:12 FDM · straight or four-wheel steering | [One calibration plate](FDM/00-Fit-tests.3mf) | [Select a gap, print by color and assemble](FDM/README.md) |
| 1:30 resin · Phrozen Sonic Mini 8K | [Supported STL](https://pastord.github.io/promise-rover-models/printing/Resin/PROMISE-1-30-supported.stl) | [Resin settings and other orientations](Resin/README.md) |
| Tree ornament | [3MF](Ornament/PROMISE-Ornament-Right.3mf) | [STL](Ornament/PROMISE-Ornament-Right.stl) · Print flat, letters up. For two colors change after 2.6 mm. |

The FDM kit uses [Common](FDM/Common/) plus a choice of [0.10](FDM/0.10mm/), [0.20](FDM/0.20mm/), [0.30](FDM/0.30mm/), [0.40](FDM/0.40mm/) or [0.50 mm](FDM/0.50mm/) running clearance per side. Choose the gap for each moving joint from the numbered samples. Use white for the body, silver gray for the structure, orange for the keys, drill seat and auger, and **matte black for the six wheels**.

### Match the numbered samples

![One fit plate with the bar at the back, followed by fixed gauges, augers, swivels, hubs and mast samples](assets/tests.jpg)

Read each row from **0.10 mm on the left to 0.50 mm on the right**. Try 0.30 mm first. Check for a full turn without binding. The [color list](FDM/README.md#print-by-color) gives the required plates and quantities. Save the bar to check both sides before attaching the wheels.

![Three-post check with the arrow toward the front of the rover](assets/bar.jpg)

## Preview and download

Open **3D printing** in the [rover explorer](https://pastord.github.io/promise-rover-models/). For a branch preview, download **PROMISE-explorer** from the [Pages workflow](https://github.com/PastorD/promise-rover-models/actions/workflows/pages.yml). Extract the archive and [serve the combined site locally](../web/README.md). The guide opens at `/printing/`. Preview artifacts expire after 14 days.

To work offline, extract [PROMISE-FDM.zip](https://pastord.github.io/promise-rover-models/printing/PROMISE-FDM.zip) and open **Guide.html**. The preview archive contains the same kit under `printing/`. The viewer uses WebGL 2 and includes an image fallback.

## Build the guide

For the guide alone, run `python3 printing/build.py` from the repository root with Python 3.10 or newer. Open `.build-printing/index.html`. This build needs no CAD packages or LFS downloads. See [source and full geometry checks](Source/README.md) to regenerate the meshes.

The [combined site build](../web/README.md) runs the same checks and exports under `.build-pages/printing/`. The [Pages workflow](../.github/workflows/pages.yml) publishes all tabs together. Pushes to `feature/3d-printing` build a preview.

Based on NASA/JPL-Caltech PROMISE visualization assets. See [NOTICE.md](../NOTICE.md) and [LICENSE](../LICENSE).
