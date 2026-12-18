"""Assembly and motion tests for the additional three FDM kits."""

from itertools import combinations

import feed
import numpy as np
import steering
import suspension as s
from assembly import move
from generate import fit
from levels import COUNTS, TITLES, inventory
from structure import AXLES, DRILL, MAST, R


def spin(t, center, axis, angle):
    if not angle:
        return t
    return move(t, center, tuple(angle if j == axis else 0 for j in range(3)))


def pose(
    parts,
    rock=0,
    left=0,
    right=0,
    yaw=0,
    steer=0,
    pitch=0,
    advance=0,
    lock=True,
    roll=0,
):
    """Rotate the bogie in rocker space, then rotate both about the chassis."""
    res = {}
    for k, (models, *_) in parts.items():
        p = k[:2]
        if not lock and p == "26":
            continue
        for i, t in enumerate(models):
            if p in ("18", "21", "22", "23", "11", "12", "05"):
                side = 1 if k[-1] == "L" else -1
                if p == "05" and i:
                    t = spin(t, (AXLES["FMR".index(k[-2])][0], 0, R), 1, roll)
                if (
                    p in ("11", "12", "05")
                    and k[-2] != "M"
                    and not (p == "11" and i == 0)
                ):
                    x, d = steering.STATIONS[k[-2:]]
                    t = spin(t, (x, d * steering.PIVOT, R), 2, steer * d)
                if p in ("22", "23") or (p in ("05", "11", "12") and k[-2] != "F"):
                    t = spin(t, s.KNEE, 1, left if side > 0 else right)
                t = spin(t, s.CENTER, 1, rock * side)
            if p == "19":
                t = spin(t, s.BEAM, 0, s.angle(rock))
            if p == "07" or (p == "06" and i):
                t = spin(t, MAST, 2, yaw)
            if p in ("10", "25", "26") or (p == "24" and i):
                if p == "10" and i:
                    t = spin(t, (93, 10.5 + feed.BIT_HEIGHT, 107.5), 0, roll)
                if p in ("10", "25"):
                    t = t.translate((advance, 0, 0))
                t = spin(t, DRILL, 1, pitch)
            res[k + "_" + str(i)] = t
    return res


def check(res, focus=None):
    bounds = {k: np.array(t.bounding_box()) for k, t in res.items()}
    for k, j in combinations(res, 2):
        if focus and k[:2] not in focus and j[:2] not in focus:
            continue
        l, r = bounds[k], bounds[j]
        if np.any(np.maximum(l[:3], r[:3]) >= np.minimum(l[3:], r[3:]) - 1e-6):
            continue
        t = res[k] ^ res[j]
        assert t.volume() < 1e-6, (k, j, t.volume(), t.bounding_box())


def insertion(items):
    zero = pose(items)

    def part(*keys):
        return {k + "_0": zero[k + "_0"] for k in keys}

    core = part("18L", "18R", "19")
    # Slide both crank ends into the open jaws on the bench.
    for x in np.linspace(24, 0, 13):
        check(
            {
                k: t.translate((x, 0, 0)) if k.startswith("18") else t
                for k, t in core.items()
            }
        )
    for x, z in [(10.4, d) for d in range(26, -1, -1)] + [
        (d, 0) for d in np.linspace(10.4, 0, 14)
    ]:
        check(part("16") | {k: t.translate((x, 0, z)) for k, t in core.items()})
    for y in range(35, -1, -1):
        check(
            core
            | part("16", "20")
            | {
                "21" + h: zero["21" + h + "_0"].translate((0, y * d, 0))
                for h, d in [("L", 1), ("R", -1)]
            }
        )
    for x in range(100, -1, -2):
        check(
            {
                "24": zero["24_1"],
                "24p": zero["24_0"],
                "25": zero["25_0"].translate((x, 0, 0)),
            },
            ["25"],
        )
    print("Checked crank loading, open tub entry, shaft insertion and rail assembly.")


def check_all():
    for n in range(1, 6):
        with fit(n):
            for mode in TITLES:
                items = inventory(mode)
                assert len(items) == COUNTS[mode][0]
                if mode in ("steer", "straight", "display"):
                    continue
                data = pose(items)
                check(data)
                for k, t in data.items():
                    if k.startswith("05") and k.endswith("_1"):
                        lo = t.bounding_box()
                        assert (
                            abs(lo[2]) < 1e-6
                            and abs(abs((lo[1] + lo[4]) / 2) - 88.4) < 1e-6
                        )
            items = inventory("terrain")
            insertion(items)
            print(n, "neutral, no intersections. Six coplanar tire contacts.")
            # At either end, the index pin must pass through both parts.
            for a in range(0, 91, 5):
                check(
                    pose(items, pitch=a, yaw=a * 2),
                    ["24", "25", "26", "10", "06", "07"],
                )
            for x in np.linspace(0, feed.STROKE, 16):
                final = pose(
                    items, pitch=90, advance=x, lock=x in (0, feed.STROKE), roll=36 * x
                )
                check(final, ["25", "10", "26"])
            assert abs(final["10_1"].bounding_box()[2]) < 1e-6
            print(n, "drill upright, tip Z=0 after 70.1 mm feed")
            for q in [-7, -3.5, 0, 3.5, 7]:
                check(pose(items, rock=q), ["18", "19", "20", "16", "17"])
            for q, w in [(7, 12), (7, -12), (-7, 12), (-7, -12), (0, 12), (0, -12)]:
                for u in [0, 55, -55, 90, 180]:
                    try:
                        check(pose(items, rock=q, left=w, right=-w, steer=u, roll=17.5))
                    except AssertionError:
                        print("POSE", n, q, w, u)
                        raise
            print(n, "coupled rockers, independent bogies and steering clear")


if __name__ == "__main__":
    check_all()
