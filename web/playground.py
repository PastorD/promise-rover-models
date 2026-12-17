"""Build a single, navigable wheel–soil test field in metres, with +X uphill."""

import math

import numpy as np
import trimesh


def rock_pile():
    """A repeatable obstacle on the apron after the 5° ramp."""
    rng = np.random.default_rng(52)
    shape = trimesh.creation.icosphere(subdivisions=1)
    center, stones = 8.6, []

    def stone(x, y, radii, loose=False):
        # Fractionally squared-off, chipped stones. Share the same vertices
        # between the rendered mesh and MuJoCo's convex collision hull.
        v = shape.vertices.copy()
        v /= np.linalg.norm(v, ord=rng.uniform(2.2, 3.8), axis=1)[:, None]
        v *= rng.uniform(.87, 1.10, (len(v), 1)) * radii
        v[:, 0] += rng.uniform(-.25, .25)*v[:, 2]
        v = v @ trimesh.transformations.rotation_matrix(rng.uniform(0, math.tau), [0, 0, 1])[:3, :3]
        z = .002-v[:, 2].min() if loose else radii[2]*rng.uniform(.45, .80)
        stones.append(dict(position=np.round([x, y, z], 5).tolist(), vertices=v.round(5).ravel().tolist(),
                           radius=radii[0] if loose else None, tint=int(rng.integers(6))))

    # Partially embedded, overlapping core. Low shoulders let the wheels
    # climb onto the pile from either direction.
    for row in range(-3, 4):
        for col in range(-5, 6):
            x = .23*row + rng.uniform(-.04, .04)
            y = .27*col + .13*(row % 2) + rng.uniform(-.04, .04)
            d = math.hypot(x/.89, y/1.68)
            if d > 1.03:
                continue
            h = (.054 + .129*(1-d*d))*rng.uniform(.78, 1.15)
            h *= (1-.325*min(1, abs(y)/.85)) * min(1, 1.28-1.09*abs(x))
            stone(center+x, y, [rng.uniform(.12, .18), rng.uniform(.13, .20), h])

    # Individually movable approach stones, including both wheel paths.
    for y in [-1.58, -1.24, -.71, -.31, .2, .63, 1.24, 1.58]:
        r = rng.uniform(.055, .09)
        stone(center-rng.uniform(1.03, 1.33), y, [r, r, .79*r], True)
    return dict(x=center, spawn=center-3, stones=stones, faces=shape.faces.ravel().tolist())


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
                sections=sections, run=run, deck=deck, pile=rock_pile())
