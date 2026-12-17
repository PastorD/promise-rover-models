"""Build a single, navigable wheel–soil test field in metres, with +X uphill."""

import math

import numpy as np


def generate(out, radius, centers):
    # Four fine height-field cells per 25 cm SCM tile. This resolves even
    # the shortest ripple with eight samples while keeping the Moon grid intact.
    half, cells = 16, 4
    n = 2 * half * 4 * cells + 1
    grid = np.linspace(-half, half, n)
    x, y = grid[None, :], grid[:, None]
    z = np.zeros((n, n))
    start, approach, gap = -10.75, 2., 3.75
    spacing = 5.75
    lanes = [dict(id="bands", name="Smooth bands", y=spacing),
             dict(id="moguls", name="Staggered moguls", y=2*spacing)]

    def shoulder(center):
        # Both wheel paths sit on the full-width profile. Taper the edges
        # to the same level apron between lanes, without vertical walls.
        t = np.clip((np.abs(y-center)-1.6)/1.25, 0., 1.)
        return 1 - t*t*(3-2*t)

    front, track = centers["front_left"]
    diameter = 2*radius
    axle = front - centers["middle_left"][0]
    length = front - centers["rear_left"][0] + diameter
    sections = []
    toe = start
    for name, wavelength, cycles in [("Wheel", diameter, 8), ("Axle", axle, 4), ("Rover", length, 2)]:
        height = .09*wavelength
        end = toe + cycles*wavelength
        sections.append(dict(name=name, wavelength=wavelength, cycles=cycles, height=height,
                             toe=toe, end=end, spawn=toe-approach))
        distance = np.clip(x-toe, 0., end-toe)
        wave = np.sin(np.pi*distance/wavelength)**2
        z += height*shoulder(lanes[0]["y"])*wave

        # Offset adjoining rows by half a period. An odd number of half
        # waves between wheel paths puts one side on a crest as the other
        # crosses a trough. Both edges fade into flat ground.
        center = lanes[1]["y"]
        odd = 2*round((4*track/wavelength-1)/2)+1
        across = .5 + .5*np.sin(odd*np.pi*(y-center)/(2*track))
        mounds = (across*wave + (1-across)*(1-wave))**2
        fade = np.minimum(distance, end-toe-distance)/wavelength
        z += height*shoulder(center)*mounds*np.sin(np.pi*np.minimum(fade, .5))**2
        toe = end + gap

    run, deck = 5., 4.
    profile = np.clip(np.minimum(x-start, start+2*run+deck-x), 0., run)
    for i, angle in enumerate((5, 15, 25)):
        center = -i*spacing
        slope = math.tan(math.radians(angle))
        z += slope*profile*shoulder(center)
        lanes.append(dict(id=f"ramp-{angle}", name=f"Ramp · {angle}°", y=center, angle=angle, height=slope*run))

    span = float(z.max())
    (z/span).astype("<f4").tofile(out / "playground.bin")
    return dict(n=n, half=half, low=0, span=span, tileCells=cells, lanes=lanes,
                sections=sections, run=run, deck=deck)
