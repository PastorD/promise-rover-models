"""Bill of materials, placement and assembly sequence shared by PDF and browser."""

from collections import Counter

import assembly as b
import feed
import suspension as s
from generate import COMMON_PLATES, GAP_PLATES
from levels import COLORS, COUNTS, FIT_PLATES, FIXED_PLATES, NAMES, TITLES, inventory
from structure import AXLES, MAST, R

FILES = {
    "display": "Display",
    "roll": "Rolling-white Rolling-gray 05-Matte-black",
    "straight": "White Orange Gray-straight 05-Matte-black 06-09-Gray 10-Auger",
    "steer": "White Orange Gray-steering 05-Matte-black 06-09-Gray 10-Auger 11-Gray",
    "terrain": "Tub-white Deck-white Terrain-gray Terrain-orange Linkage-orange Feed-gray 11-Gray 05-Matte-black 06-Mast 10-Auger",
}
LABELS = {k: "PROMISE-" + TITLES[k].replace(" ", "-") + ".pdf" for k in TITLES}
DESC = {
    "display": "Fixed wheels, mast and drill. Uniform scaling changes no joint clearances.",
    "roll": "Six rolling wheels on a fixed chassis. The mast and drill are fused.",
    "straight": "Six wheels roll. Turn the mast, raise the drill and spin the auger.",
    "steer": "Four corners steer independently. The two middle wheels stay straight.",
    "terrain": "Coupled rockers, two bogies, four steering corners and a sliding drill.",
}


def manifest(mode):
    rows = []
    ids = Counter()
    for f in FILES[mode].split():
        fixed = f in COMMON_PLATES or f in FIXED_PLATES
        entries = (COMMON_PLATES | GAP_PLATES | FIXED_PLATES | FIT_PLATES).get(f)
        count = Counter([k[:2] for k, _, _ in entries] if entries else [f[:2]])
        ids.update(count)
        color = COLORS[int(next(iter(count)))]
        assert all(COLORS[int(k)] == color for k in count)
        filament = {
            b.dark: "Matte black",
            b.white: "White",
            b.amber: "Orange",
            b.silver: "Silver gray",
        }[color]
        rows.append(
            dict(
                file=f + (".3mf" if entries else ".stl"),
                folder="Common" if fixed else "Gap",
                color=filament,
                qty=sum(count.values()),
                parts=" · ".join(
                    k + " " + NAMES[int(k)].lower() + (" ×" + str(n) if n > 1 else "")
                    for k, n in count.items()
                ),
            )
        )
    pieces = inventory(mode)
    assert ids == Counter(k[:2] for k in pieces)
    return dict(
        name=TITLES[mode],
        counts=COUNTS[mode],
        blurb=DESC[mode],
        pdf=LABELS[mode],
        rows=rows,
    )


def steps(mode):
    records = []
    taken = []

    def add(
        name,
        text,
        check,
        items="",
        base="",
        delta=None,
        points=None,
        angle=(-57, 29),
        action="Fit",
        pose=None,
        sub=None,
    ):
        group = items.split()
        prior = base.split() if isinstance(base, str) else list(base)
        assert not (set(group) & set(taken)), (name, items)
        assert set(prior) <= set(taken), (name, prior, taken)
        if isinstance(delta, tuple):
            delta = {k: delta for k in group}
        records.append(
            dict(
                title=name,
                text=text,
                check=check,
                new=group,
                old=prior,
                offsets=delta or {},
                targets=points or {},
                view=angle,
                action=action,
                pose=pose or {},
                detail=sub,
            )
        )
        taken.extend(group)

    full = mode == "terrain"
    st = mode in ("steer", "terrain")
    if mode == "display":
        add(
            "Set down all six wheels",
            "Import Display.3mf. Keep the six flat tire patches on the plate. Use uniform scaling. The front drill points to the right in this view.",
            "At 100%, the footprint is 241.1 × 208.8 mm. At 50%, it is 120.5 × 104.4 mm.",
            "13",
            action="Orient",
            angle=(-73, 12),
        )
        add(
            "Support the belly",
            "Turn on supports from the build plate. Check the underside, the axle ends, nose and power pod in layer preview. Keep all six contact patches on the first layer.",
            "This underside view is for support inspection. Print upright as in step 1.",
            "",
            taken,
            angle=(-59, -39),
            action="Slice",
        )
        add(
            "Free the suspension openings",
            "Let the part cool. Cut supports into short sections and pull away from the wheel faces. Hold the body when cleaning around the mast.",
            "Stand the model on a flat surface. All six tires should touch. Every part is fixed.",
            "",
            taken,
            angle=(133, 24),
            action="Finish",
        )
        return records
    if mode == "roll":
        add(
            "Find the front",
            "The two light arrays and drill tip mark the nose. Set the body upright. Viewed from behind, the mast is on the right.",
            "Check the two integral mounting lugs on each side. Clear any brim or stringing.",
            "14",
            action="Orient",
        )
    elif full:
        add(
            "Pair the crank arms",
            "Slide the rounded end of each 18 into an open fork on 19. The arms point forward. The journal on the middle of 19 points aft.",
            "Keep both forks dry. The two square sockets face out along the same axis.",
            "19 18L 18R",
            delta={"18L": (27, 0, 0), "18R": (27, 0, 0)},
            points={"18L": (-12, 36.5, 75.5), "18R": (-12, -36.5, 75.5)},
            angle=(-68, 49),
            action="Dry fit",
        )
        add(
            "Lower the linked arms",
            "Place the tub with the two lights forward. Hold the three linked parts together. Lower them into 16 about 10 mm forward of their final location.",
            "The central stub must clear the raised rear bearing block. Leave the lid off.",
            "16",
            taken,
            delta={k: (10.4, 0, 53) for k in taken},
            points={
                "18L": (28.4, 36.5, 75.5),
                "18R": (28.4, -36.5, 75.5),
                "19": (-1.6, 0, 75.5),
            },
            angle=(-55, 52),
            action="Dry fit",
        )
        add(
            "Seat the center journal",
            "Slide the group toward the rear until the round journal enters the bearing block. Align both square sockets with the side bores.",
            "Look through the two round side holes. Both crank openings must be level.",
            "",
            taken,
            delta={k: (10.4, 0, 0) for k in ("19", "18L", "18R")},
            points={
                "19": (-16.5, 0, 75.5),
                "18L": (18, 36.5, 75.5),
                "18R": (18, -36.5, 75.5),
            },
            angle=(-88, 71),
            action="Slide",
        )
        add(
            "Trap the balance beam",
            "Press the narrow tongue of 20 into the floor socket just forward of the beam. Put a dot of gel adhesive on the tongue only.",
            "Leave a visible gap between 19 and 20. The beam must rock freely on its rear journal.",
            "20",
            taken,
            (0, 0, 48),
            {"20": (-3.2, 0, 60)},
            (-48, 60),
            "Bond",
        )
    else:
        add(
            "Identify the chassis",
            "Set 01 on its flat belly. The two light arrays mark the front. The two rectangular sockets at the opposite end take the power pod.",
            "Left and right are named from behind the rover looking toward the lights.",
            "01",
            action="Orient",
        )

    def power():
        add(
            "Seat the rear power pod",
            "Point both rectangular tabs forward. Line up the tabs with the rear sockets. Press the pod in with its ribbed end rising away from the box.",
            "Dry-fit first. Apply gel adhesive only on the tabs. Both shoulders should seat evenly.",
            "02",
            taken,
            (-56, 0, 0),
            {"02": [(-86, 19, 78), (-86, -19, 78)]},
            (-139, 28),
            "Bond",
        )

    if mode not in ("roll", "terrain"):
        power()
    for h, d, side in [("R", -1, "right"), ("L", 1, "left")]:
        cam = (d * 56, 25)
        F = "F" + h
        B = "R" + h
        if full:
            add(
                "Overlap the " + side + " pivots",
                "Put the shorter 22 behind the long 21. The bogie carries the middle axle. Bring the round half-thickness pads together, square socket inboard.",
                "The rocker shaft points into the hull. The hex wheel axle points away from it.",
                "22" + h + " 21" + h,
                delta={"21" + h: (0, d * 44, 0)},
                points={"21" + h: (-44, d * 65, 63.5)},
                angle=cam,
                action="Dry fit",
            )
            sub = ["21" + h, "22" + h]
            add(
                "Pin the " + side + " bogie",
                "Push 23 through the round outer hole and into the square hole behind it. Bond only the last few millimeters of the square tip.",
                "Press to the shoulder. Keep the round shaft and underside of the cap dry. The bogie must swing independently.",
                "23" + h,
                sub,
                (0, d * 39, 0),
                {"23" + h: (-44, d * 70, 63.5)},
                (d * 48, 29),
                "Pivot",
            )
            sub += ["23" + h]
        if st:
            frame = ["03" + h] if not full else sub
            add(
                "Load the " + side + " swivels",
                "Insert both rectangular tongues from outside. Caps face up and diamond pegs point down. Seat each shoulder flush and hold its tongue against the socket roof.",
                "Leave these joints dry until the three-post check. Both cases must be level.",
                ("" if full else "03" + h + " ") + "11" + F + " 11" + B,
                frame if full else "",
                {"11" + F: (0, d * 43, 0), "11" + B: (0, d * 43, 0)},
                {"11" + F: (91.2, d * 71, 66.4), "11" + B: (-97, d * 71, 66.4)},
                cam,
                "Dry fit",
            )
            sub = frame + ["11" + F, "11" + B]
            add(
                "Raise the " + side + " carriers",
                "Push both 12 carriers up onto the diamond pegs from below. The long legs sit inboard. Aim the two hex posts outward, parallel to the center post.",
                "The broad shoulder must touch the round land. The diamond reaches through the carrier.",
                "12" + F + " 12" + B,
                sub,
                (0, 0, -37),
                {"12" + F: (91.2, d * 88.4, 49), "12" + B: (-97, d * 88.4, 49)},
                (d * 62, 12),
                "Dry fit",
            )
            sub += ["12" + F, "12" + B]
            add(
                "Check the " + side + " axle line",
                "Straighten all three axles. Slide the temporary gauge over the posts, arrow forward. All three shoulders must meet the same face. Remove the gauge.",
                "Bond the tongues and diamond flats only. Keep the circular bearings dry."
                + (" Hold both arms level during this check." if full else ""),
                "",
                sub,
                angle=(d * 73, 25),
                action="Gauge",
                sub=h,
            )
        if full:
            others = ["16", "18L", "18R", "19", "20"]
            add(
                "Engage the " + side + " rocker",
                "Turn the rocker square level. Feed its integral shaft through the side bearing into crank 18. Support the crank through the open deck.",
                "Apply a tiny dot only inside the crank square. Leave the round journal dry. Allow about 0.5 mm between the side pad and rocker.",
                "",
                others + sub,
                {k: (0, d * 61, 0) for k in sub},
                {k: ((18, d * 49, Z) if k == "21" + h else None) for k in sub},
                (d * 40, 46),
                "Pivot",
            )
        elif mode == "roll":
            k = "15" + h
            add(
                "Fit the " + side + " runner",
                "Point the high mounting hole toward the front. Match the two shaped openings to the molded lugs. Wheel posts face outward.",
                "Check all three axle heights with the arrow gauge, then bond the two mounting flats.",
                "15" + h,
                ["14"],
                (0, d * 53, 0),
                {k: [(x, 60 * d, z) for x, z in s.PADS]},
                cam,
                "Bond",
            )
        else:
            sub = sub if st else ["03" + h]
            add(
                "Position the " + side + " frame",
                "Match the higher through-hole to the front chassis pad. Keep the flat inside face against both pads and all three axles pointing out.",
                "Check the three bare posts with the arrow gauge before mounting wheels. Remove the gauge.",
                "" if st else "03" + h,
                ["01", "02"] + (sub if st else []),
                {k: (0, d * 46, 0) for k in sub},
                {
                    k: ([(x, 60 * d, z) for x, z in s.PADS] if k == "03" + h else None)
                    for k in sub
                },
                cam,
                "Fit",
            )
            ks = ["04F" + h, "04B" + h]
            add(
                "Key the " + side + " frame",
                "Pass both 04 keys through the frame from the outside and into the chassis. Keep the flat caps against the frame.",
                "Use a tiny dot of adhesive on each fixed key. The recess has 0.30 mm of end clearance.",
                " ".join(ks),
                ["01", "02"] + sub,
                (0, 44 * d, 0),
                {k: (x, d * 71, z) for k, (x, z) in zip(ks, s.PADS)},
                cam,
                "Bond",
            )
    if full:
        add(
            "Test the open suspension",
            "Hold the box still. Gently raise the right front socket. The left front socket should drop. Let the two bogies swing by hand.",
            "If the arms bind, check the beam, keeper and crank shoulders before covering them. Keep the linkage free of glue.",
            "",
            taken,
            angle=(-71, 54),
            action="Test",
            pose={"rock": -7, "left": 10, "right": -10},
        )
        add(
            "Close the chassis",
            "Match the deck to the light arrays. The round mast pocket sits at the front right. Rest the lid flat on the tub rim.",
            "Use small removable adhesive dots on the outer rim if you want service access. Keep the entire mechanism clear.",
            "17",
            taken,
            (0, 0, 58),
            {"17": [(58, 30, 90), (-60, -25, 90)]},
            (-57, 27),
            "Close",
        )
        power()
    for h, d, name in [("R", -1, "right"), ("L", 1, "left")]:
        wheels = ["05" + j + h for j in "FMR"]
        add(
            "Mount the " + name + " wheels",
            "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
            "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
            " ".join(wheels),
            taken,
            (0, d * 61, 0),
            {k: (x, d * 85, R) for k, (x, _) in zip(wheels, AXLES)},
            (d * 49, 20),
            "Roll",
        )
    if mode == "roll":
        add(
            "Check all six tires",
            "Let the joints cure. Roll the model on a level table. Check for six contact patches and clear rims.",
            "If one corner sits high, reseat the runner flat against both mounting pads. The mast and drill stay fixed.",
            "",
            taken,
            angle=(-79, 6),
            action="Test",
        )
        return records
    add(
        "Seat the mast",
        "Fit the wide circular foot in the round pocket. Apply a dot of gel adhesive to the stationary outer edge only.",
        "Rotate the stem through a full turn. No glue should reach the bottom of the spindle.",
        "06",
        taken,
        (0, 0, 46),
        {"06": MAST},
        (-35, 34),
        "Pivot",
    )
    add(
        "Aim the camera",
        "Seat 07 over the square peg. Turn the mast until the two lenses face the front lights.",
        "Bond the square peg. The camera and stem rotate together.",
        "07",
        ["06"],
        (0, 0, 26),
        {"07": (56.5, -14.5, 159)},
        (-47, 18),
        "Bond",
    )
    add(
        "Fit the drill seat",
        "Seat the rectangular foot of 08 into the narrow front slot beside the mast. The hex post points to the left, away from the mast.",
        "Bond the flat shoe to the deck. Keep the hex post clear until the hinge is fitted.",
        "08",
        taken,
        (0, 0, 55),
        {"08": (69.5, 5.5, 95)},
        (46, 34),
        "Bond",
    )
    rail = "24" if full else "09"
    add(
        "Mount the folding rail",
        "Push the central hex insert onto the orange post. The long arm rests toward the rear. Keep the small tool end forward.",
        "Turn the rail up and back. Bond only the hex insert to the post. Leave the round joint dry.",
        rail,
        ["08"],
        (0, 42, 0),
        {rail: (93, 17, 107.5)},
        (48, 31),
        "Pivot",
    )
    if full:
        add(
            "Thread the carriage",
            "With the rail flat, line up the open channel of 25 with the front end of the dovetail. Slide toward the rear. The round auger recess faces forward.",
            "Stop with the front faces nearly aligned and the forward round hole directly over the hole in 24. Keep both rails dry.",
            "25",
            ["08", "24"],
            (114, 0, 0),
            {"25": (84, 25, 107.5)},
            (128, 37),
            "Slide",
        )
        add(
            "Pin the stowed position",
            "Insert 26 through the forward round hole of 25 and into 24. Its broad cap stays on the outside.",
            "Leave this pin removable. The second hole selects full extension after the rail is upright.",
            "26",
            ["24", "25"],
            (0, 51, 0),
            {"26": (73, 40, 107.5)},
            (44, 39),
            "Lock",
        )
    y = 10.5 + feed.BIT_HEIGHT if full else 16.7
    add(
        "Attach the auger",
        "Center the base of 10 on the round relief in the front end. The cutting tip faces forward. Apply adhesive around the outer rim only.",
        "Let the adhesive cure. Turn the bit by hand to confirm the shaft remains free.",
        "10",
        ["24", "25", "26"] if full else ["09"],
        (46, 0, 0),
        {"10": (106.2, y, 107.5)},
        (58, 23),
        "Spin",
    )
    if full:
        add(
            "Stand the drill upright",
            "Set the rover on a flat table. Hold the carriage retracted and raise the rear of the rail through 90 degrees. Keep the pin in until the bit points down.",
            "Turn the camera away if needed. Support the carriage by hand before removing the orange lock pin.",
            "",
            taken,
            angle=(39, 16),
            action="Lift",
            pose={"pitch": 90},
        )
        add(
            "Feed to the surface",
            "Remove 26. Slide the carriage down 70.1 mm. Line up its upper hole with the fixed hole and reinsert 26. The tip should just touch level ground.",
            "Retract and pin before folding or rolling. Keep a hand on the carriage whenever the pin is out.",
            "",
            taken,
            angle=(40, 12),
            action="Lower",
            pose={"pitch": 90, "advance": feed.STROKE},
        )
    else:
        add(
            "Check the moving joints",
            "Roll all six wheels, turn the mast, raise the rail 90 degrees and spin the auger."
            + (" Turn all four corner carriers by hand." if st else ""),
            "Lower the rail back onto its stops before moving the rover. The side frames stay rigid.",
            "",
            taken,
            angle=(37, 20),
            action="Test",
            pose={"pitch": 90, "steer": 32 if st else 0},
        )
    assert set(taken) == set(inventory(mode)), (mode, taken)
    return records


Z = s.Z
if __name__ == "__main__":
    for mode in TITLES:
        print(mode, len(steps(mode)), len(manifest(mode)["rows"]))
