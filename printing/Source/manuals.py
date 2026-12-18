"""Generate one illustrated PDF for each build. Run from the repository root."""

import io
import os
import sys
from pathlib import Path

import assembly as b
import exercise
import levels
import plans
import samples
from illustrate import COLORS as PAINT
from illustrate import image
from levels import NAMES, TITLES, inventory
from PIL import Image
from reportlab.lib import colors
from reportlab.lib.utils import ImageReader, simpleSplit
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from structure import AXLES, R

DIR = Path(__file__).resolve().parents[1]
OUTPUT = DIR / "FDM" / "Manuals"
OUTPUT.mkdir(exist_ok=True)
NAVY = "#102D45"
BLUE = "#096785"
RED = "#CC4429"
LIGHT = "#E4F0F6"
MUTED = "#405A71"
FILL = "#F6F9FB"
fontdir = Path(os.environ.get("DM_SANS", "/usr/share/fonts/truetype/artifacts/dm-sans"))
for label, file in [("Body", "DMSans_400Regular.ttf"), ("Bold", "DMSans_700Bold.ttf")]:
    f = fontdir / file
    if not f.exists():
        f = Path("/usr/share/fonts/truetype/dejavu") / (
            "DejaVuSans" + ("-Bold" if label == "Bold" else "") + ".ttf"
        )
    pdfmetrics.registerFont(TTFont(label, str(f)))


def ink(c):
    return colors.HexColor(c)


def rect(x, y, w, h, c):
    pdf.setFillColor(ink(c))
    pdf.rect(x, 612 - y - h, w, h, fill=1, stroke=0)


def txt(x, y, s, size=12, color=NAVY, font="Body", right=False, width=None):
    s = str(s)
    if width:
        size = min(size, width * size / max(1, pdfmetrics.stringWidth(s, font, size)))
    pdf.setFillColor(ink(color))
    pdf.setFont(font, size)
    (pdf.drawRightString if right else pdf.drawString)(x, 612 - y, s)


def para(x, y, s, w, size=12.5, color=NAVY, lead=16.5, limit=5):
    lines = simpleSplit(s, "Body", size, w)
    assert len(lines) <= limit, (s, lines)
    for i, line in enumerate(lines):
        txt(x, y + i * lead, line, size, color)
    return y + len(lines) * lead


def pic(im, x, y, w, h, quality=88):
    f = io.BytesIO()
    im.save(f, "JPEG", quality=quality, optimize=True, subsampling=0)
    f.seek(0)
    pdf.drawImage(ImageReader(f), x, 612 - y - h, w, h)


def banner(label, page, total):
    rect(0, 0, 792, 5, BLUE)
    txt(32, 33, "PROMISE   /   " + TITLES[MODE].upper(), 12, BLUE, "Bold")
    txt(760, 33, label.upper(), 11, MUTED, "Bold", True)
    rect(32, 575, 728, 1, "#D3E1E8")
    txt(
        32,
        595,
        "PROMISE     /     1:12 FDM     /     " + TITLES[MODE],
        10,
        MUTED,
        "Bold",
    )
    txt(760, 595, f"{page:02d}     /     {total:02d}", 11, BLUE, "Bold", True)


def mark(c):
    return "#" + "".join("%02x" % i for i in PAINT[c])


def front(items, data, steps):
    banner("Assembly manual", 1, len(steps) + 2)
    txt(32, 85, data["name"], 38, NAVY, "Bold")
    txt(32, 112, data["blurb"], 15, MUTED, width=722)
    p, j, c = data["counts"]
    im = image(items, (1456, 734), az=-56, el=22, margin=0.045)
    pic(im, 32, 131, 728, 367, 91)
    for index, (num, what) in enumerate(
        [
            (p, "printed pieces"),
            (j, "moving joints"),
            (c, "filament colors"),
            (len(steps), "steps"),
        ]
    ):
        x = 32 + 185 * index
        txt(x, 541, str(num), 24, BLUE, "Bold")
        txt(x + 40, 540, what, 12, NAVY, "Bold")
    pdf.showPage()


def shopping(items, data, steps):
    banner("Before you start", 2, len(steps) + 2)
    txt(32, 78, "Your print list", 30, NAVY, "Bold")
    txt(
        32,
        101,
        "Use each row once. Quantities are already arranged on the plates. A nested bearing counts as one piece.",
        12,
        MUTED,
    )
    rect(32, 118, 728, 25, NAVY)
    for x, v in [
        (42, "FILAMENT"),
        (151, "FOLDER"),
        (222, "FILENAME"),
        (394, "PART NUMBERS"),
        (720, "QTY"),
    ]:
        txt(x, 135, v, 9.8, "#FFFFFF", "Bold")
    y = 143
    for i, row in enumerate(data["rows"]):
        rect(32, y, 728, 25, FILL if i % 2 else "#EAF1F5")
        rect(42, y + 7, 11, 11, mark(levels.COLORS[int(row["parts"][:2])]))
        for x, k, w in [
            (60, "color", 85),
            (151, "folder", 66),
            (222, "file", 166),
            (394, "parts", 316),
            (726, "qty", 22),
        ]:
            txt(
                x,
                y + 16.9,
                row[k],
                11.1,
                NAVY,
                "Bold" if k in ("qty", "file") else "Body",
                width=w,
            )
        y += 25
    if MODE != "display":
        if y < 250:
            p = Image.open(DIR / "assets" / "tests.jpg")
            thumb = p.copy()
            thumb.thumbnail((360, 300))
            iw = 140 * thumb.width / thumb.height
            y0 = y + 16
            pic(thumb, 40, y0, iw, 140)
            x = 65 + iw
            txt(x, y0 + 22, "Try the fit plate first", 15, BLUE, "Bold")
            para(
                x,
                y0 + 45,
                "Use the five columns from left to right. Choose the smallest gap that moves smoothly for one full turn. A single tight spot can indicate a raised seam. Keep the three-hole axle gauge.",
                748 - x,
                12,
                lead=16,
                limit=6,
            )
        txt(32, 422, "Choose a gap", 15, BLUE, "Bold")
        note = "Start at 0.30 mm per side. Test each motion on 00-Fit-tests.3mf. Select the matching numbered folder for each Gap row. Keep both shells of every captive part together."
        if MODE == "terrain":
            note = "Start at 0.30 mm per side. Test the back row of 00-Fit-tests.3mf for the slide. Match both orange linkage and gray feed plates to the same gap. Only use glue on the fixed faces indicated."
        para(32, 443, note, 724, 12.1, lead=16)
        txt(32, 500, "Centauri Carbon   /   256 mm bed", 15, BLUE, "Bold")
        para(
            32,
            521,
            "Keep 100% scale. Use a 0.4 mm nozzle, 0.20 mm first layer, 0.16 mm layers, four walls, five top and bottom layers and 15–18% infill. Disable supports, rafts, internal brims and automatic gap filling. Dry-fit every joint before using gel adhesive. Open the kit in your own printer profile.",
            724,
            12.1,
            lead=16,
        )
    else:
        txt(32, 212, "Choose a size", 19, BLUE, "Bold")
        for i, (scale, ratio, L, W, H) in enumerate(
            [
                (100, 12, 241.1, 208.8, 167.3),
                (50, 24, 120.5, 104.4, 83.6),
                (25, 48, 60.3, 52.2, 41.8),
            ]
        ):
            x = 32 + i * 246
            rect(x, 232, 234, 117, LIGHT)
            txt(x + 16, 263, str(scale) + "%", 21, NAVY, "Bold")
            txt(x + 16, 295, "1:" + str(ratio), 17, BLUE, "Bold")
            txt(x + 16, 328, f"{L} × {W} × {H} mm", 13, MUTED)
        txt(32, 387, "Uniform scaling", 16, BLUE, "Bold")
        para(
            32,
            409,
            "The three sizes above were digitally sliced. The 50% model is a convenient first print. At the smallest size, fine details may soften. Check minimum line widths and bed limits before trying another size.",
            717,
        )
        txt(32, 479, "Centauri Carbon   /   256 mm bed", 16, BLUE, "Bold")
        para(
            32,
            501,
            "Use a 0.4 mm nozzle, 0.20 mm first layer, 0.16 mm layers, four walls and 15–18% infill. Enable build-plate supports under the hull, with three interface layers and a 0.20 mm top gap as a starting point. Preview the tire footprints, belly and power pod before printing.",
            717,
        )
    pdf.showPage()


def page(items, r, i, n):
    banner(f"Step {i:02d} of {n:02d}    /    " + r["action"], i + 2, n + 2)
    rect(32, 53, 53, 47, BLUE)
    txt(40, 87, f"{i:02d}", 26, "#FFFFFF", "Bold")
    txt(101, 86, r["title"], 27, NAVY, "Bold", width=653)
    keys = r["old"] + r["new"]
    obs = {k: items[k] for k in keys}
    if r["pose"]:
        changed = exercise.pose(obs, **r["pose"])
        obs = {
            k: ([changed[f"{k}_{j}"] for j in range(len(v[0]))], *v[1:])
            for k, v in obs.items()
        }
    ofs = r["offsets"]
    targets = r["targets"]
    if r["detail"]:
        d = 1 if r["detail"] == "L" else -1
        a = samples.axle_guide()[0].rotate((-90 * d, 0, 0)).translate((0, 74.6 * d, R))
        obs["gauge"] = ([a], b.amber)
        ofs = {"gauge": (0, 43 * d, 0)}
        targets = {"gauge": [(x, 84 * d, R) for x, y in AXLES]}
    if r["pose"].get("advance"):
        ofs = {k: (0, 0, 0) for k in ["25", "10", "26"]}
    # Tray and direction of assembly, with a small seated view.
    txt(32, 133, "PARTS TO ADD" if r["new"] else "CHECKPOINT", 10.8, BLUE, "Bold")
    y = 144
    grouped = {}
    for k in r["new"]:
        grouped.setdefault(k[:2], []).append(k)
    for num, ids in grouped.items():
        rect(32, y, 206, 66, FILL)
        pic(
            image({ids[0]: items[ids[0]]}, (190, 126), -51, 30, margin=0.10),
            32,
            y + 1,
            95,
            63,
        )
        txt(134, y + 22, num + "    ×" + str(len(ids)), 13, BLUE, "Bold")
        txt(134, y + 43, NAMES[int(num)], 12, NAVY, "Bold", width=100)
        y += 72
    if not grouped:
        txt(32, 164, "No new parts", 13, NAVY, "Bold")
        y = 181
    para(32, y + 19, r["text"], 203, 12.4, NAVY, 16.5, limit=9)
    pic(
        image(obs, (1008, 630), *r["view"], offsets=ofs, targets=targets, margin=0.078),
        256,
        118,
        504,
        315,
        90,
    )
    if ofs and any(any(q) for q in ofs.values()):
        txt(267, 424, "RED ARROWS   /   INSERT", 9.5, RED, "Bold")
    else:
        txt(267, 424, "ASSEMBLED VIEW", 9.5, BLUE, "Bold")
    rect(32, 448, 728, 112, LIGHT)
    txt(46, 472, "BEFORE YOU CONTINUE", 10.5, BLUE, "Bold")
    para(46, 495, r["check"], 425, 12.2, NAVY, 16, limit=4)
    final = {k: v for k, v in obs.items() if k != "gauge"}
    az, el = r["view"]
    pic(
        image(final, (516, 224), az, el, margin=0.055, bg=(228, 240, 246)),
        498,
        448,
        258,
        112,
    )
    pdf.showPage()


def make(mode):
    global pdf, MODE
    MODE = mode
    items = inventory(mode)
    data = plans.manifest(mode)
    steps = plans.steps(mode)
    pdf = canvas.Canvas(
        str(OUTPUT / data["pdf"]),
        pagesize=(792, 612),
        pageCompression=1,
        invariant=True,
    )
    pdf.setTitle("PROMISE 1:12 | " + TITLES[mode] + " assembly manual")
    pdf.setAuthor("PROMISE rover models")
    front(items, data, steps)
    shopping(items, data, steps)
    for i, r in enumerate(steps, 1):
        print(mode, i, r["title"], flush=True)
        page(items, r, i, len(steps))
    pdf.save()


if __name__ == "__main__":
    for mode in sys.argv[1:] or TITLES:
        make(mode)
