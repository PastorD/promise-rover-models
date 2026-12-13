"""Printed samples of all rotating joints and a three-axle assembly gauge."""

import moving
import steering
import structure
from common import box, cyl, extr, hull, union
from marks import mark


def mast_sample(tenths):
    # Keep the actual foot and the entire spindle below the upper collar.
    foot, stem = moving.mast()
    post = stem ^ cyl(0, 0, -1, 16.4, 10)
    grip = union(
        post,
        cyl(0, 0, 16.25, 17.1, 5.96, 12, 6.6),
        cyl(0, 0, 17, 23.65, 6.6, 12),
        cyl(0, 0, 23.6, 24.2, 6.6, 12, 6.0),
        mark(tenths).translate((0, 0, 24.2)),
    )
    return [foot, grip]


def hub_sample(tenths):
    # The hex insert and axial shoulders match the wheel hub.
    pin, tab = moving.coupon()
    return [
        pin,
        union(tab, box(16, 0, 2, 12, 7, 4), mark(tenths).translate((15.92, 0, 4))),
    ]


def auger_sample(tenths):
    ring, shaft = moving.bit()
    return [
        union(
            ring, box(11.425, 0, 2, 12.65, 7, 4), mark(tenths).translate((11.74, 0, 4))
        ),
        shaft,
    ]


def axle_guide():
    """Slide over the bare hex posts. Arrow cut goes toward the front on either side."""
    f, m, r = [x for x, _ in structure.AXLES]
    bar = hull(*[cyl(x, 0, 0, 4.8, 9, 48) for x in [f, r]])
    for x in (f, m, r):
        bar -= cyl(x, 0, -1, 6, 4.26, 80)
    arrow = extr(
        [(48, -1.7), (62, -1.7), (62, -5.4), (71, 0), (62, 5.4), (62, 1.7), (48, 1.7)],
        -1,
        6,
    )
    return [bar - arrow]


def gauges():
    # Upright through-hole and horizontal blind hole match the two socket
    # orientations on the bed. The posts and carrier are production parts.
    return {
        "Key": [k.rotate((180, 0, 0)) for k in structure.framekey()],
        "Through": [cyl(0, 0, 0, 11.2, 8.24, 56) - box(0, 0, 5, 6.44, 6.44, 15)],
        "Blind": [box(0, 0, 7, 14, 14, 14) - box(0, -3, 7, 6.46, 12, 6.46)],
        "Hex": moving.testkey(),
        "Carrier": steering.carrier(),
        "Socket": steering.test_socket(),
        "Axles": axle_guide(),
    }


def row(tenths):
    return {
        "Mast": mast_sample(tenths),
        "Hub": hub_sample(tenths),
        "Swivel": steering.swivel(),
        "Auger": auger_sample(tenths),
    }
