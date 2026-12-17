"""Export the selector, assembly steps and additional WebGL solids."""

import base64
import json
import tempfile
from pathlib import Path

import moving
import numpy as np
import plans
from build_steering import viewer
from feed import BIT_HEIGHT
from levels import NAMES, TITLES, inventory
from structure import DRILL

DEST = Path(__file__).resolve().parents[1] / "assets"


def parts(path):
    return json.loads(
        path.read_text(encoding="ascii").split(" = ", 1)[1].strip().removesuffix(";")
    )


def export():
    moving.GAP = 0.30
    data = {}
    additions = []
    for mode in TITLES:
        data[mode] = plans.manifest(mode)
        data[mode]["steps"] = [
            {field: s[field] for field in ("title", "text", "check", "new")}
            for s in plans.steps(mode)
        ]
        pieces = inventory(mode)
        data[mode]["labels"] = {k[:2]: NAMES[int(k[:2])] for k in pieces}
        for k, (models, color, delta) in pieces.items():
            if int(k[:2]) < 13 and not (mode == "terrain" and k == "10"):
                continue
            for i, model in enumerate(models):
                joint = ""
                if k in ("25", "26", "10") or (k == "24" and i):
                    joint = "drill" if k == "10" and i else "rail"
                additions.append(((k, color, model, joint, delta), mode))

    with tempfile.TemporaryDirectory() as d:
        tmp = Path(d) / "extra.js"
        viewer(additions, tmp)
        extra = parts(tmp)
    for p in extra:
        if p["j"] in ("rail", "drill"):
            p["p"] = [DRILL[0], DRILL[1] + BIT_HEIGHT, DRILL[2]]
    # Use the same wheel, mast, camera, carrier and swivel data as the two
    # fixed-suspension models. Map the swivel cases as well as their moving pins.
    allparts = parts(DEST / "parts.js") + extra
    for mode, item in data.items():
        records = []
        for i, p in enumerate(allparts):
            part = p["id"]
            if part not in item["labels"]:
                continue
            group = {"roll": "straight", "terrain": "steer"}.get(mode, mode)
            if p["frame"] != mode and (
                p["frame"] not in ("both", group)
                or (mode == "terrain" and part == "10")
            ):
                continue
            rec = dict(index=i)
            if mode == "terrain" and part in ("05", "11", "12", "18", "21", "22", "23"):
                rec["side"] = 1 if p["e"][1] > 0 else -1
                x = (
                    np.frombuffer(base64.b64decode(p["v"]), dtype="<i2")
                    .reshape(-1, 3)[:, 0]
                    .mean()
                    / 100
                )
                rec["bogie"] = part in ("22", "23") or (
                    part in ("05", "11", "12") and bool(x < 40)
                )
            records.append(rec)
        assert len(records) == sum(len(v[0]) for v in inventory(mode).values()), mode
        item["components"] = records
    (DEST / "builds.js").write_text(
        "const buildPlans = " + json.dumps(data, indent=2) + ";\n", encoding="ascii"
    )
    (DEST / "extra.js").write_text(
        "const moreParts = " + json.dumps(extra, separators=(",", ":")) + ";\n",
        encoding="ascii",
    )


if __name__ == "__main__":
    export()
