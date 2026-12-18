"""CAD previews for the five selections and the calibration plate."""

from pathlib import Path

import assembly as b
import exercise
from common import to_m
from generate import fit_plate
from illustrate import image
from levels import TITLES, inventory

folder = Path(__file__).resolve().parents[1] / "assets"


def gallery():
    coupons = {}
    for i, (name, t, x, y) in enumerate(fit_plate()):
        coupons[i] = (
            [to_m(t.copy().apply_translation([x, y, 0]))],
            (
                [b.silver, b.dark, b.silver, b.amber, b.amber, b.silver, b.silver][
                    min(i // 5, 6)
                ]
                if i < 27
                else [b.amber, b.silver][(i - 27) % 2]
            ),
        )
    image(coupons, (1100, 1110), -90, 76, margin=0.038).save(
        folder / "tests.jpg", quality=91, optimize=True
    )
    for mode in TITLES:
        items = inventory(mode)
        pose = {
            "terrain": dict(
                rock=5, left=10, right=-7, pitch=90, advance=70.1, steer=18
            ),
            "steer": dict(steer=28),
            "straight": dict(pitch=28),
        }.get(mode, {})
        moved = exercise.pose(items, **pose)
        view = {
            k: ([moved[k + "_" + str(j)] for j in range(len(v[0]))], *v[1:])
            for k, v in items.items()
        }
        image(view, (1120, 700), -50, 19, margin=0.07).save(
            folder / (mode + ".jpg"), quality=91, optimize=True
        )


if __name__ == "__main__":
    gallery()
