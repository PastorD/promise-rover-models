"""Render assembly drawings directly from the cut solids. No display server needed."""

import ctypes as ct
import subprocess
import tempfile
from functools import lru_cache
from math import cos, radians, sin
from pathlib import Path

import assembly as b
import numpy as np
from common import to_t
from PIL import Image, ImageDraw
from scipy.ndimage import maximum_filter, minimum_filter

COLORS = {
    b.white: (227, 236, 244),
    b.dark: (46, 57, 69),
    b.silver: (130, 155, 175),
    b.amber: (255, 135, 42),
}
BG = (246, 249, 251)
tmp = tempfile.TemporaryDirectory()
lib = Path(tmp.name) / "pic.so"
subprocess.run(
    [
        "c++",
        "-O3",
        "-fPIC",
        "-shared",
        str(Path(__file__).with_suffix(".cpp")),
        "-o",
        str(lib),
    ],
    check=True,
)
paint = ct.CDLL(str(lib)).paint
paint.restype = None


@lru_cache(230)
def arrays(m):
    t = to_t(m)
    return np.asarray(t.vertices), np.asarray(t.faces), np.asarray(t.face_normals)


def image(
    objects,
    wh=(1040, 675),
    az=-62,
    el=28,
    offsets=None,
    targets=None,
    bg=BG,
    margin=0.08,
    annotations=True,
):
    # Each offset moves one part away from its assembled location. The arrow is
    # attached to its contact point, staying on the projected insertion axis.
    W, H = wh
    aa = 2 if W < 800 else 1
    w, h = W * aa, H * aa
    a = radians(az)
    e = radians(el)
    M = np.array(
        [
            [-sin(a), cos(a), 0],
            [cos(a) * sin(e), sin(a) * sin(e), -cos(e)],
            [cos(a) * cos(e), sin(a) * cos(e), sin(e)],
        ]
    ).T
    offsets = offsets or {}
    targets = targets or {}
    paths = []
    tris = []
    colors = []
    for k, (ms, c, *_) in objects.items():
        color = np.array(COLORS.get(c, c))
        if offsets and k not in offsets:
            color = color * 0.42 + np.array((159, 183, 202)) * 0.58
        for m in ms:
            v, f, n = arrays(m)
            shift = np.asarray(offsets.get(k, [0, 0, 0]))
            u = (v + shift) @ M
            N = n @ M
            front = N[:, 2] > -1e-5
            q = N[front, :]
            light = (
                0.66
                + 0.31 * np.maximum(q @ [-0.42, -0.76, 0.49], 0)
                + 0.13 * np.maximum(q @ [0.80, -0.25, 0.44], 0)
                + 0.069 * q[:, 2]
            )
            colors.append(
                np.minimum(
                    255,
                    light[:, None] * color
                    + np.clip(q @ [-0.4, -0.47, 0.78], 0, 1)[:, None] ** 9 * 9,
                )
            )
            tris.append(u[f[front]])
        if k in offsets and annotations:
            bounds = np.array([m.bounding_box() for m in ms])
            target = targets.get(k, (bounds[:, :3].min(0) + bounds[:, 3:].max(0)) * 0.5)
            if target is not None:
                targets3 = [target] if np.ndim(target) == 1 else target
                for p in targets3:
                    paths.append((np.array(p) + shift, np.array(p)))
    t = np.concatenate(tris)
    p = t.reshape(-1, 3)[:, :2]
    hi = p.max(0)
    lo = p.min(0)
    scale = np.min([w, h] / np.maximum(hi - lo, 1)) * (1 - 2 * margin)
    mid = np.array([w, h]) / 2 - (hi + lo) * scale / 2
    t = t * scale
    t[:, :, :2] += mid
    data = np.ascontiguousarray(
        np.column_stack((t.reshape(-1, 9), np.concatenate(colors))), dtype="f"
    )
    depth = np.full((h, w), -1e6, dtype="f")
    col = np.full((h, w, 3), bg, dtype="uint8")
    paint(
        len(t),
        ct.c_void_p(data.ctypes.data),
        w,
        h,
        ct.c_void_p(depth.ctypes.data),
        ct.c_void_p(col.ctypes.data),
    )
    mask = depth > -1e5
    # Outline outside edges, darken occlusion at the junctions and mark creases.
    edge = maximum_filter(depth, 3) - minimum_filter(depth, 3)
    occ = np.clip((maximum_filter(depth, 11) - depth - 4) / 16, 0, 1)
    scale_light = 1 - 0.26 * occ - 0.26 * (edge > 3.75)
    a = col.astype("f") * scale_light[:, :, None]
    a[~mask] = bg
    a[(edge > 5e5) & ~mask] = (53, 79, 98)
    im = Image.fromarray(np.clip(a, 0, 255).astype("uint8"))
    draw = ImageDraw.Draw(im)
    for A, B in paths:
        A = (A @ M)[:2] * scale + mid
        B = (B @ M)[:2] * scale + mid
        size = np.linalg.norm(B - A)
        if size < 10 * aa:
            continue
        u = (B - A) / size
        v = np.array([-u[1], u[0]])
        start = A + u * size * 0.11
        tip = B - u * size * 0.065
        d = min(size * 0.30, w * 0.026, h * 0.048)
        for amt, fill in [(2.8 * aa, "white"), (0, "#e13b26")]:
            P = tip - (d + amt * 0.48) * u
            shoulder = (d * 0.56 + amt) * v
            stem = (d * 0.197 + amt) * v
            draw.polygon(
                [
                    tuple(q)
                    for q in [
                        start - u * amt + stem,
                        P + stem,
                        P + shoulder,
                        tip + amt * 1.5 * u,
                        P - shoulder,
                        P - stem,
                        start - u * amt - stem,
                    ]
                ],
                fill,
            )
    return im.resize((W, H), Image.Resampling.LANCZOS) if aa > 1 else im
