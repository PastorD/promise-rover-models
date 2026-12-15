"""Generate the Mons Mouton driving patch and its distant horizon, in local ENU metres."""
import hashlib
import json
from pathlib import Path

import numpy as np

SOURCE = "https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/Site20/Site20_final_adj_5mpp_surf.tif"
DIGEST = "e51451f3629ba7cd5cfc1b32c8c0ee3c5c454607488b00ea00cd06a9e301a892"
SITE = Path(__file__).parent / "data/mons-mouton.json"
RADIUS = 1737400.


def sample(z, u, v):
    """Bilinear grid lookup in fractional pixel coordinates."""
    i = np.clip(np.floor(u).astype(int), 0, z.shape[1] - 2)
    j = np.clip(np.floor(v).astype(int), 0, z.shape[0] - 2)
    a, b = np.clip(u-i, 0, 1), np.clip(v-j, 0, 1)
    return ((1-a) * z[j, i] + a * z[j, i+1]) * (1-b) + ((1-a) * z[j+1, i] + a * z[j+1, i+1]) * b


def prepare(path):
    """One-time extraction from NASA's public GeoTIFF. The Pages build uses the checked-in crop."""
    from PIL import Image

    if hashlib.sha256(path.read_bytes()).hexdigest() != DIGEST:
        raise ValueError("Expected the adjusted LOLA Site20 surface grid")
    grid = np.asarray(Image.open(path))
    latitude, longitude = -85.42088, 31.6218
    lat, lon = np.radians([latitude, longitude])
    # South polar stereographic, true scale at the pole. Project local offsets
    # along the sphere, then use the GeoTIFF tie point and pixel-centre convention.
    def elevation(east, north):
        arc = np.hypot(east, north) / RADIUS
        bearing = np.arctan2(east, north)
        phi = np.arcsin(np.sin(lat)*np.cos(arc) + np.cos(lat)*np.sin(arc)*np.cos(bearing))
        lam = lon + np.arctan2(np.sin(bearing)*np.sin(arc)*np.cos(lat),
                               np.cos(arc)-np.sin(lat)*np.sin(phi))
        rho = 2*RADIUS*np.tan((np.pi/2 + phi)/2)
        u, v = (rho*np.sin(lam)-65000)/5-.5, (126000-rho*np.cos(lam))/5-.5
        if np.min([u, v]) < 0 or np.max([u, v]) >= 3199:
            raise ValueError("Sample outside Site20")
        return sample(grid, u, v) * np.cos(arc) - RADIUS * (1-np.cos(arc))

    datum = elevation(0, 0)
    layers = []
    for pitch in (5, 20, 80, 320):
        axis = np.arange(-16, 17) * pitch
        z = elevation(*np.meshgrid(axis, axis)) - datum
        layers.append(dict(pitch=pitch, cm=np.rint(z*100).astype(int).tolist()))
    record = dict(source=SOURCE, sha256=DIGEST, latitude=latitude, longitude=longitude,
                  datum=round(float(datum), 3), grids=layers)
    SITE.write_text(json.dumps(record, separators=(",", ":")) + "\n")


def fade(t):
    t = np.clip(t, 0, 1)
    return t*t*(3-2*t)


def relief(grids, x, y):
    radius = np.maximum(abs(x), abs(y))
    result = 0.
    for layer in reversed(grids):
        pitch = layer["pitch"]
        h = sample(np.array(layer["cm"]), x/pitch+16, y/pitch+16) / 100
        result += (h-result) * fade(16 - radius/pitch)
    return result


def surface(grids, x, y, rng):
    """Layer synthetic sub-grid relief over the regional topography."""
    base = relief(grids, x, y)
    z = base.copy()
    radius = np.hypot(x, y)
    # Correlated roughness at three spatial scales.
    for scale, amplitude in [(3., .058), (1., .026), (.4, .009)]:
        n = int(64/scale)+3
        rough = rng.normal(0, amplitude, (n, n))
        z += sample(rough, (x+32)/scale, (y+32)/scale)
    # Deliberate near-field examples followed by a seeded population. Depth
    # decreases and the rim spreads out as the degradation factor increases.
    craters = [(5., -2.25, 1.85, .42), (9., 3.2, 2.8, .28),
               (14., -.6, 1.7, .76), (18., -7., 4., .3), (-5., 5., 2.1, .58)]
    for _ in range(250):
        cx, cy = rng.uniform(-30, 30, 2)
        r = min(5., .42 * rng.power(1.7)**-1)
        if np.hypot(cx, cy) < 3 + r or (0 < cx < 22 and abs(cy) < r + 2):
            continue
        craters.append((cx, cy, r, rng.uniform(.12, 1)))
    for cx, cy, r, wear in craters:
        q = np.hypot(x-cx, y-cy)/r
        inside = q < 2
        d = q[inside]
        bowl = -.30 * np.maximum(0, 1 - d*d)**2
        rim = .06 * np.exp(-((d-1)/(.19+.23*wear))**2)
        z[inside] += r * (1-.78*wear) * (bowl + rim)
    # A level launch pad clears the six tyres. Fade into the measured grade.
    z *= fade((radius-2.)/2.5)
    edge = fade((np.maximum(abs(x), abs(y))-28)/4)
    return z*(1-edge) + base*edge


def fines(out):
    """Periodic micro-relief for optical shading only, 1 cm per texel."""
    rng = np.random.default_rng(3621)
    size = 512
    f = np.fft.fftfreq(size)
    spectrum = (.002 + f[None, :]**2 + f[:, None]**2)**-.72
    raw = np.fft.fft2(rng.normal(size=(size, size)))
    h = np.fft.ifft2(raw*spectrum).real
    h *= .067/h.std()
    for _ in range(750):
        i, j = rng.integers(0, size, 2)
        r = min(16., .7/rng.power(1.95))
        s = np.arange(-int(1.8*r), int(1.8*r)+1)
        d = np.hypot(s[None, :], s[:, None])/r
        if r > 4:
            bump = -.14*np.maximum(0, 1-d*d)**2 + .035*np.exp(-((d-1)/.24)**2)
        else:
            bump = .26*np.maximum(0, 1-d*d)
        h[np.ix_((i+s)%size, (j+s)%size)] += r*bump
    slopes = [(np.roll(h, 1, axis)-np.roll(h, -1, axis))*.5 for axis in (1, 0)]
    np.clip(np.stack(slopes, axis=-1)*510, -127, 127).astype("i1").tofile(out / "fines.bin")


def generate(out):
    fines(out)
    site = json.loads(SITE.read_text())
    rng = np.random.default_rng(2091)
    half, n = 32, 257
    axis = np.linspace(-half, half, n)
    z = surface(site["grids"], *np.meshgrid(axis, axis), rng)
    low, span = float(z.min()), float(np.ptp(z))
    # MuJoCo's in-memory rows run south to north. Share that exact array with Three.js.
    ((z-low)/span).astype("<f4").tofile(out / "moon.bin")
    # A visual apron outside the simulation patch recedes to the local skyline.
    rings = [34, 38, 44, 52, 64, 78, 95, 120, 155, 200, 245, 295, 370, 460, 580,
             720, 900, 1150, 1400, 1750, 2150, 2600, 3200, 3900, 4750]
    t = np.linspace(-1, 1, n-1, endpoint=False)
    one = np.ones_like(t)
    perimeter = np.stack([np.r_[t, one, -t, -one], np.r_[-one, t, one, -t]])
    x, y = perimeter[:, None, :] * np.array(rings)[None, :, None]
    relief(site["grids"], x, y).astype("<f4").tofile(out / "horizon.bin")

    # Each basalt block is a convex hull used both for contact and rendering.
    rocks = []
    for cx, cy, radius in [(4.5, 2.3, .31), (7., -2.9, .44), (11., 1.95, .25),
                           (-2.4, -3.4, .32)] + [
            (*rng.uniform(-22, 22, 2), rng.uniform(.12, .56)) for _ in range(64)]:
        if np.hypot(cx, cy) < 3 or (cx > 0 and abs(cy) < 1.65+radius):
            continue
        scale = (n-1)/(2*half)
        cz = float(sample(z, (cx+half)*scale, (cy+half)*scale))
        angle = rng.uniform(0, 2*np.pi)
        rocks.append([round(v, 4) for v in (cx, cy, cz, radius, angle)])
    return dict(n=n, half=half, low=low, span=span, rings=rings, rocks=rocks,
                latitude=site["latitude"], longitude=site["longitude"])


if __name__ == "__main__":
    import sys
    prepare(Path(sys.argv[1]))
