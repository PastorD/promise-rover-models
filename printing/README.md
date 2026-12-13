# Print the PROMISE rover

**[Open the illustrated guide and download the models](https://pastord.github.io/promise-rover-models/)** · [Explore the FDM assembly in 3D](https://pastord.github.io/promise-rover-models/#view)

![Assembled FDM rover alongside the smaller single-piece resin print](assets/pair.jpg)

| Build | Start here | What you get |
| --- | --- | --- |
| [1:30 resin](Resin/README.md) | [Supported STL](https://pastord.github.io/promise-rover-models/Resin/PROMISE-1-30-supported.stl) | One solid display model for a Phrozen Sonic Mini 8K. A bare 1:32 version gives extra clearance. |
| [1:12 FDM](FDM/README.md) | [Fit test](FDM/Plates/00-Check-fit.3mf) · [Complete kit](https://pastord.github.io/promise-rover-models/PROMISE-FDM.zip) | Two plates for an Elegoo Centauri Carbon. The wheels, mast, drill hinge and auger turn. |
| [1:12 FDM with steering](FDM/Steering/) | [Pivot test](FDM/Steering/00-Steering-fit.3mf) · [Complete kit](https://pastord.github.io/promise-rover-models/PROMISE-Steering-Kit.zip) · [Retrofit](https://pastord.github.io/promise-rover-models/PROMISE-Steering-Retrofit.zip) | Steer all four corner wheels by hand. Reuse plate A and any unglued wheels. |
| [Tree ornament](Ornament/) | [3MF](Ornament/PROMISE-Ornament-Right.3mf) · [STL](Ornament/PROMISE-Ornament-Right.stl) | A right-facing silhouette with raised lettering and a 4.8 mm hook hole. |

Select your own machine and material profile. These are geometry files in millimeters. Keep them at 100% and check the final layer preview. The print models have passed digital checks and still need physical test prints. The simulation models elsewhere in the repository use different geometry.

For a loose camera mast on either FDM version, print the [0.20 and 0.30 mm test](FDM/Close-fit/Tests/00-Mast-fit.3mf). The [replacement masts and full builds](FDM/Close-fit/) use the same chassis and camera. The site build also creates `PROMISE-FDM-020-030.zip`.

## Before publication or offline

The hosted links above point to the version published from `main`. For a branch preview, open the latest successful [Printing guide run](https://github.com/PastorD/promise-rover-models/actions/workflows/printing-pages.yml) for that branch. Download the **PROMISE-printing** artifact, extract the whole ZIP and open **index.html**. The models and interactive viewer work offline. A static image appears if WebGL 2 is unavailable.

Alternatively, from the root of a checkout run the following with Python 3.10 or newer. No extra packages, LFS downloads or simulation tools are required for the print guide.

```sh
python3 printing/build.py
```

Open `.build-printing/index.html` in a browser. The resin STL files are in `.build-printing/Resin/`, the FDM kit is in `.build-printing/PROMISE-FDM.zip`, and both reference GLBs are expanded alongside the printable files. You can also open [index.html](index.html) directly in a local checkout to read the guide and use the viewer without building the STL downloads.

Open `.build-printing/FDM/Steering/index.html` for the interactive steering guide. The build also creates `PROMISE-Steering-Kit.zip` and `PROMISE-Steering-Retrofit.zip`. Each includes a standalone copy of the steering guide.

## Printing tips

- **Resin** — Center the supported model with its raft flat on the plate. Keep the original rotation. The 69.92 mm footprint leaves about 1.04 mm on each side across a 72 mm bed. Skip automatic supports. If the slicer clips the raft, use the bare 1:32 model with your own supports.
- **FDM** — Print the clearance test, then choose one matching A/B pair. Keep each captive assembly grouped and turn off automatic supports. See the [assembly steps](FDM/README.md#assembly) for which surfaces to glue. [Parametric source and regeneration instructions](FDM/Source/README.md) are included.
- **Steering** — Print the pivot test in your chosen material. Pair A-Chassis with B-Steering or reuse six unglued rolling wheels and print just the ten-part Retrofit plate. See [corner assembly and clearance checks](FDM/Steering/README.md).
- **Ornament** — Print flat with the text facing up and supports off. For two colors, change filament after the 2.6 mm base. With a uniform 0.20 mm layer height, switch before layer 14. The relief adds 0.6 mm. Add a wire hook through the hole.

## Publishing the guide

In [Settings → Pages](https://github.com/PastorD/promise-rover-models/settings/pages), choose **GitHub Actions** as the source. The [workflow](../.github/workflows/printing-pages.yml) checks viewer syntax, mesh exports, 3MF units and item counts, local links and downloads. It publishes only the generated printing site on `main`. Preview ZIP files from other branches expire after seven days. To publish again, run **Printing guide** manually on `main`.

The build uses relative links so the guide works under the project path and from a local folder. [Resin checks](Resin/Checks/) and [FDM checks](FDM/Checks/) record the more detailed geometry tests for these models. Regenerate those checks if the geometry changes.

Models are based on NASA/JPL-Caltech PROMISE visualization assets. See [NOTICE.md](../NOTICE.md) and the [code and documentation license](../LICENSE). The render colors are illustrative.
