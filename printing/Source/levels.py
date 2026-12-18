"""Single inventory for the five FDM builds, assembly drawings and browser.

The keys are printed units. A wheel is one unit even though it has two shells.
Each item stores the exact installed solids, color and drawing separation vector.
"""

import assembly as b
import build_steering as steer
import compact
import feed
import moving
import steering
import suspension as s
from common import box

TITLES = {
    "display": "One piece",
    "roll": "Rolling",
    "straight": "Straight",
    "steer": "Steering",
    "terrain": "Rocker-bogie",
}
COUNTS = {
    "display": (1, 0, 1),
    "roll": (9, 6, 3),
    "straight": (19, 9, 4),
    "steer": (27, 13, 4),
    "terrain": (34, 19, 4),
}
NAMES = [
    "",
    "Chassis",
    "Power pod",
    "Side frame",
    "Frame key",
    "Wheel",
    "Mast",
    "Camera",
    "Drill seat",
    "Drill rail",
    "Auger",
    "Swivel",
    "Carrier",
    "Display",
    "Body",
    "Runner",
    "Tub",
    "Deck",
    "Crank",
    "Equalizer",
    "Keeper",
    "Rocker",
    "Bogie",
    "Bogie pin",
    "Guide",
    "Slide",
    "Lock pin",
]
COLORS = [
    None,
    b.white,
    b.silver,
    b.silver,
    b.amber,
    b.dark,
    b.silver,
    b.white,
    b.amber,
    b.silver,
    b.amber,
    b.silver,
    b.silver,
    b.white,
    b.white,
    b.silver,
    b.white,
    b.white,
    b.amber,
    b.amber,
    b.amber,
    b.silver,
    b.silver,
    b.amber,
    b.silver,
    b.silver,
    b.amber,
]


def inventory(mode):
    out = {}

    def add(k, t, delta=(0, 0, 0)):
        assert k not in out
        out[k] = (t if isinstance(t, list) else [t], COLORS[int(k[:2])], delta)

    if mode == "display":
        add("13", compact.display())
        return out
    st = mode in ("steer", "terrain")
    full = mode == "terrain"
    b.build()
    if mode == "roll":
        add("14", compact.body())
    else:
        if full:
            tub, deck = s.case()
            add("16", tub)
            add("17", deck, (0, 0, 45))
            add("19", s.equalizer(), (0, 0, 24))
            add("20", s.keeper(), (10, 0, 34))
        else:
            add("01", b.objs["01-Chassis_1_0"])
        for z in ["02", "06", "07", "08"] + ([] if full else ["09", "10"]):
            data = [q for q in b.scene if q["name"][:2] == z]
            add(z, [b.objs[q["key"]] for q in data], data[0]["explode"])
        if full:
            add("24", [feed.pose(t) for t in feed.guide()], (0, 20, 67))
            add("25", feed.pose(feed.slide()), (0, 53, 67))
            add("26", feed.pose(feed.key()), (0, 80, 67))
            add(
                "10",
                [
                    feed.pose(
                        t.rotate((0, 90, 0)).translate((13.2, 0, feed.BIT_HEIGHT))
                    )
                    for t in moving.bit()
                ],
                (25, 53, 67),
            )
    for d, h in [(1, "L"), (-1, "R")]:
        if mode == "roll":
            add("15" + h, compact.runner(d), (0, 32 * d, 0))
        elif full:
            add("18" + h, s.crank(d), (0, 15 * d, 0))
            add("21" + h, s.rocker(d), (0, 29 * d, 0))
            add("22" + h, s.bogie(d), (0, 19 * d, -12))
            add("23" + h, s.axle(d), (0, 52 * d, 0))
        else:
            if st:
                a = (
                    steering.steering_frame(d)[0]
                    .rotate((-90 * d, 0, 0))
                    .translate((0, d * 60, 0))
                )
            else:
                a = b.objs["03-Frame-" + h + "_1_0"]
            add("03" + h, a, (0, 28 * d, 0))
            for j, o in enumerate(["F", "B"]):
                add(
                    "04" + o + h,
                    b.objs["04-Frame-key_" + str(j + (2 if d < 0 else 0) + 1) + "_0"],
                    (0, 55 * d, 0),
                )
        for j, o in enumerate(["F", "M", "R"]):
            corner = o + h
            if st and j != 1:
                parts = steer.corner_parts()

                def place(*k):
                    return [steering.pose(parts[i], i, corner) for i in k]

                add("11" + corner, place("case", "pin"), (0, d * 45, 0))
                add("12" + corner, place("carrier"), (0, d * 45, -23))
                wheel = place("insert", "tire")
            else:
                wheel = [
                    b.objs[
                        "05-Wheel_" + str(j + (3 if d < 0 else 0) + 1) + "_" + str(i)
                    ]
                    for i in (0, 1)
                ]
            add("05" + corner, wheel, (0, d * 80, -23 if st and j != 1 else 0))
    assert (
        len(out) == COUNTS[mode][0]
        and len({v[1] for v in out.values()}) == COUNTS[mode][2]
    )
    return out


def fixed():
    tub, deck = s.case()
    parts = {
        "13-Display": [compact.display()],
        "14-Body": [compact.body()],
        "16-Tub": [tub],
        "17-Deck": [deck],
        "20-Keeper": [s.keeper().rotate((180, 0, 0))],
        "26-Lock-pin": [feed.key().rotate((180, 0, 0))],
    }
    for d, h in [(1, "L"), (-1, "R")]:
        parts["15-Runner-" + h] = [compact.runner(d).rotate((90 * d, 0, 0))]
        parts["18-Crank"] = [s.crank(1).rotate((90, 0, 0))]
        parts["22-Bogie-" + h] = [s.bogie(d).rotate((90 * d, 0, 0))]
    return parts


def variable():
    return {
        "21-Rocker-L": [s.rocker(1).rotate((-90, 0, 0))],
        "21-Rocker-R": [s.rocker(-1).rotate((90, 0, 0))],
        "19-Equalizer": [s.equalizer().rotate((0, 90, 0))],
        "23-Bogie-pin": [s.axle(1).rotate((-90, 0, 0))],
        "24-Guide": feed.guide(),
        "25-Slide": [feed.slide().rotate((180, 0, 0))],
    }


FIXED_PLATES = {
    "Display": [("13-Display", 128, 128)],
    "Rolling-white": [("14-Body", 128, 128)],
    "Rolling-gray": [("15-Runner-L", 128, 81), ("15-Runner-R", 128, 175)],
    "Tub-white": [("16-Tub", 128, 128)],
    "Deck-white": [("17-Deck", 105, 128), ("07-Camera", 216, 128)],
    "Terrain-gray": [
        ("22-Bogie-L", 65, 86),
        ("22-Bogie-R", 190, 86),
        ("02-Power-pod", 70, 166),
    ]
    + [("12-Carrier", 134 + 24 * i, 166) for i in range(4)],
    "Terrain-orange": [
        ("18-Crank", 94, 85),
        ("18-Crank", 160, 85),
        ("08-Drill-seat", 97, 128),
        ("20-Keeper", 139, 128),
        ("26-Lock-pin", 165, 128),
    ],
}
FIT_PLATES = {
    "Linkage-orange": [
        ("19-Equalizer", 107, 128),
        ("23-Bogie-pin", 146, 111),
        ("23-Bogie-pin", 146, 145),
    ],
    "Feed-gray": [
        ("21-Rocker-L", 128, 54),
        ("21-Rocker-R", 128, 106),
        ("24-Guide", 128, 157),
        ("25-Slide", 128, 196),
    ],
}


def slide_samples():
    # Matching male and female cross sections. The same flat faces touch the bed.
    guide = feed.guide()[1] ^ box(-65, 0, 10, 12, 20, 23)
    carriage = feed.slide() ^ box(-65, 0, 20, 12, 20, 24)
    return [guide], [carriage.rotate((180, 0, 0))]
