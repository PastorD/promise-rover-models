"""Assemble the individual printed pieces and sample clearances in model space."""

import itertools
import json
from pathlib import Path

import numpy as np
from common import cyl, to_t, union
from moving import bit, boom, bracket, camera, mast, wheel
from structure import AXLES, DRILL, MAST, PADS, R, arm, chassis, framekey, generator

# Material palette is illustrative. All dimensions are millimetres.
white = (0.79, 0.805, 0.81)
dark = (0.075, 0.092, 0.121)
charcoal = (0.16, 0.205, 0.26)
silver = (0.40, 0.487, 0.565)
amber = (0.88, 0.38, 0.055)
kitparts = {}
scene = []
objs = {}


def add(
    name,
    models,
    colors,
    place=lambda t: t,
    bed=lambda t: t,
    explode=(0, 0, 0),
    group="",
    num=1,
    joints=None,
):
    if name not in kitparts:
        kitparts[name] = [bed(t) for t in models]
    for idx, t in enumerate(models):
        key = name + "_" + str(num) + "_" + str(idx)
        item = place(t)
        objs[key] = item
        scene.append(
            {
                "name": name,
                "key": key,
                "file": f"models/{key}.stl",
                "color": colors[idx],
                "explode": explode,
                "group": group,
                "joints": joints[idx] if joints else "",
            }
        )


def build():
    kitparts.clear()
    scene.clear()
    objs.clear()
    add("01-Chassis", chassis(), [white], group="Hull")
    add(
        "02-Power-pod",
        generator(),
        [silver],
        bed=lambda t: t.rotate((0, -90, 0)).rotate((0, 0, 90)),
        explode=(-34, 0, 0),
        group="Pod",
    )
    w = wheel()
    for side in [1, -1]:
        title = "L" if side == 1 else "R"
        add(
            "03-Frame-" + title,
            arm(side),
            [charcoal],
            lambda t, side=side: t.rotate((-90 * side, 0, 0)).translate(
                (0, 60 * side, 0)
            ),
            explode=(0, 28 * side, 0),
            group="Frame" + title,
        )
        for i, (x, z) in enumerate(PADS):
            add(
                "04-Frame-key",
                framekey(),
                [amber],
                lambda t, side=side, x=x, z=z: t.rotate((-90 * side, 0, 0)).translate(
                    (x, 51.2 * side, z)
                ),
                bed=lambda t: t.rotate((180, 0, 0)),
                explode=(0, 63 * side, 0),
                group="Key" + title,
                num=i + (2 if side < 0 else 0) + 1,
            )
        for i, (x, y) in enumerate(AXLES):
            add(
                "05-Wheel",
                w,
                [silver, dark],
                lambda t, side=side, x=x, y=y: t.rotate((-90 * side, 0, 0)).translate(
                    (x, y * side, R)
                ),
                explode=(0, 78 * side, 0),
                group="Wheel" + title + str(i),
                num=i + (3 if side < 0 else 0) + 1,
                joints=["", "wheel"],
            )
    add(
        "06-Mast",
        mast(),
        [silver, charcoal],
        lambda t: t.translate(MAST),
        explode=(0, -4, 33),
        group="Mast",
        joints=["", "mast"],
    )
    add(
        "07-Camera",
        camera(),
        [white],
        lambda t: t.translate((56.5, -14.5, 157)),
        bed=lambda t: t.rotate((0, -90, 0)),
        explode=(0, -4, 57),
        group="Camera",
        joints=["mast"],
    )
    add(
        "08-Drill-seat",
        bracket(),
        [amber],
        lambda t: t.rotate((-90, 0, 0)).translate((93, 1.8, 107.5)),
        explode=(0, 0, 27),
        group="Seat",
    )
    add(
        "09-Drill-rail",
        boom(),
        [silver, charcoal],
        lambda t: t.rotate((-90, 0, 0)).translate(DRILL),
        explode=(0, 28, 46),
        group="Rail",
        joints=["", "rail"],
    )
    add(
        "10-Auger",
        bit(),
        [silver, amber],
        lambda t: t.rotate((0, 90, 0)).translate((106.2, 16.7, 107.5)),
        explode=(22, 28, 46),
        group="Auger",
        joints=["rail", "drill"],
    )


def collision_report():
    problems = []
    for (k, a), (l, b) in itertools.combinations(objs.items(), 2):
        bo = np.array([a.bounding_box(), b.bounding_box()])
        if np.any(bo[:, :3].max(axis=0) > bo[:, 3:].min(axis=0)):
            continue
        inter = a ^ b
        if inter.volume() > 1e-6:
            print(
                "interference", k, l, inter.volume(), np.round(inter.bounding_box(), 3)
            )
            problems.append((k, l))
    print(len(problems), "positive volume collisions")
    if problems:
        raise ValueError(f"Interfering parts: {problems}")
    print(
        "bbox",
        np.min([a.bounding_box()[:3] for a in objs.values()], axis=0),
        np.max([a.bounding_box()[3:] for a in objs.values()], axis=0),
    )


def save_model():
    Path("models").mkdir(exist_ok=True)
    for item in scene:
        to_t(objs[item["key"]]).export(item["file"])
    Path("scene.json").write_text(json.dumps(scene, indent=2) + "\n")


def move(t, c, angles):
    return t.translate(-np.array(c)).rotate(angles).translate(c)


def kinematics():
    fixed = union(
        *[
            objs[z["key"]]
            for z in scene
            if z["joints"] == "" and z["group"] not in ["KeyL", "KeyR"]
        ]
    )
    drill = union(*[objs[z["key"]] for z in scene if z["joints"] in ["rail", "drill"]])
    mastg = union(*[objs[z["key"]] for z in scene if z["joints"] == "mast"])
    mast_sweep = union(
        cyl(56.5, -14.5, 157, 169.2, 21.95, 96), cyl(56.5, -14.5, 107, 157, 6.95, 64)
    )
    # Compute separation during deployment against fixed parts and the full mast envelope.
    fixed2 = union(fixed, mast_sweep)
    print("moving boom")
    for a in range(0, 91, 5):
        q = move(drill, DRILL, (0, a, 0))
        gap = q.min_gap(fixed2, 2)
        print(
            a,
            round(gap, 3),
            round((q ^ fixed2).volume(), 4) if gap < 0.01 else "",
            flush=True,
        )
    for a in range(0, 360, 30):
        q = move(mastg, MAST, (0, 0, a))
        print("mast", a, round(q.min_gap(fixed, 2), 4))
    for item in scene:
        if item["joints"] == "wheel":
            q = objs[item["key"]]
            v = np.array(q.bounding_box())
            c = (v[:3] + v[3:]) / 2
            print(
                "wheel",
                item["group"],
                [
                    round(move(q, c, (0, a, 0)).min_gap(fixed, 2), 4)
                    for a in range(0, 60, 10)
                ],
            )


if __name__ == "__main__":
    build()
    collision_report()
    save_model()
    kinematics()
