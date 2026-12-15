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


def crater(d, wear):
    bowl = -.30 * np.maximum(0, 1 - d*d)**2
    rim = .06 * np.exp(-((d-1)/(.19+.23*wear))**2)
    return bowl + rim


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
        z[inside] += r * (1-.78*wear) * crater(d, wear)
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


def skyline(grids, half, out):
    """Keep the width and length of the distant terrain triangles comparable."""
    rng = np.random.default_rng(5284)
    radii = np.geomspace(half, 4750, 241)[1:]
    side = 64
    t = np.linspace(-1, 1, side, endpoint=False)
    one = np.ones_like(t)
    perimeter = np.stack([np.r_[t, one, -t, -one], np.r_[-one, t, one, -t]])
    x, y = perimeter[:, None, :] * radii[None, :, None]
    base = relief(grids, x, y)

    # The sample pitch grows with distance. Add relief below the regional
    # grid spacing, fading in from the unmodified edge of the contact patch.
    detail = rng.normal(size=x.shape) * .00058
    for scale in [3, 9]:
        cols = int(np.ceil(x.shape[1]/scale))
        rough = rng.normal(size=(int(np.ceil(len(radii)/scale))+1, cols))
        rough = np.column_stack((rough, rough[:, 0]))
        detail += sample(rough, np.arange(x.shape[1])/x.shape[1]*cols,
                         np.arange(len(radii))[:, None]/scale) * .00047*scale
    z = base + detail*radii[:, None]
    # Degraded bowls on the visible slopes. Work in small radial bands so
    # that a distant crater costs the same as one on the closest ridge.
    for _ in range(650):
        az = rng.uniform(0, 2*np.pi)
        distance = np.exp(rng.uniform(np.log(half), np.log(4750)))
        cx, cy = distance*np.cos(az), distance*np.sin(az)
        r = distance*rng.uniform(.04, .14)
        indices = np.abs(radii-max(abs(cx), abs(cy))) < 1.8*r
        d = np.hypot(x[indices]-cx, y[indices]-cy)/r
        z[indices] += r*rng.uniform(.25, .75)*crater(d, .6)
    z = base + (z-base)*fade((radii[:, None]-half)/5)
    z.astype("<f4").tofile(out / "horizon.bin")
    return radii.tolist(), side


def rock_maps(out):
    """Pack grayscale albedo, tangent normal XY and relief into one 512×256 tile."""
    rng = np.random.default_rng(15556)
    w, h = 512, 256
    freq = np.hypot(np.fft.fftfreq(h), np.fft.fftfreq(h)[:, None])
    lat = np.pi*((np.arange(h)[:, None]+.5)/h-.5)
    lon = 2*np.pi*(np.arange(w)+.5)/w
    ring = np.cos(lat)
    x, y, z = ring*np.cos(lon), ring*np.sin(lon), np.sin(lat)

    def noise(period):
        # Bake three planar projections onto a sphere. Grains retain their
        # scale at high latitudes without extra texture samples at runtime.
        band = np.exp(-.5*(freq*period)**2)

        def plane(a, b):
            spectrum = np.fft.fft2(rng.normal(size=(h, h)))
            f = np.fft.ifft2(spectrum*band).real
            return sample(f, h*(.5+a/np.pi), h*(.5+b/np.pi))

        f = (x*x*plane(y, z) + y*y*plane(z, x) + z*z*plane(x, y))/np.sqrt(x**4+y**4+z**4)
        return (f-f.mean())/f.std()

    # Fractured basalt with fine grains and brighter mineral inclusions.
    vein = np.abs(noise(76) + .20*noise(22) + .06*noise(6))
    split = np.exp(-18*vein)
    grains = noise(2)
    clasts = fade((noise(12)+.4*grains-1.2)/.8)
    broad, chips = noise(45), noise(10)
    relief = .52*broad + .33*noise(23) + .17*chips - .35*split
    albedo = 136 + 12*broad + 10*chips + 16*grains + 42*clasts - 39*split
    # Cavities with narrow, chipped rims inspired by Apollo 15 basalt 15556.
    for _ in range(780):
        i, j = rng.integers(w), int(h*(.5+np.arcsin(rng.uniform(-1, 1))/np.pi))
        r = min(13., 1.1/rng.power(1.6))
        if min(j, h-1-j) < 1.6*r:
            continue
        cos_lat = ring[j, 0]
        u = np.arange(-int(1.6*r/cos_lat), int(1.6*r/cos_lat)+1)
        v = np.arange(-int(1.6*r), int(1.6*r)+1)
        patch = np.ix_(j+v, (i+u) % w)
        d = np.hypot(u[None, :]*cos_lat, v[:, None]*rng.uniform(.85, 1.35))/r
        d += .07*chips[patch]
        lip = np.exp(-((d-1)/.18)**2)
        pit = np.sqrt(np.maximum(0., 1-d*d))
        relief[patch] += r*(.022*lip-.14*pit)
        albedo[patch] += 9*lip-51*pit
    # Repeated U and clamped V. All longitudes converge at the two poles.
    for layer in (albedo, relief):
        layer[[0, -1]] = layer[[0, -1]].mean(axis=1, keepdims=True)
    micro = relief + .069*grains + .085*clasts
    dx = (np.roll(micro, 1, 1)-np.roll(micro, -1, 1))*1.55/ring
    dy = -np.gradient(micro, axis=0)*3.1
    dx[[0, -1]] = dy[[0, -1]] = 0
    length = np.sqrt(1+dx*dx+dy*dy)
    packed = np.stack([albedo, 128+127*dx/length, 128+127*dy/length, 128+53*relief], axis=-1)
    np.clip(np.rint(packed), 0, 255).astype('u1').tofile(out / 'basalt.bin')


def generate(out):
    rock_maps(out)
    fines(out)
    site = json.loads(SITE.read_text())
    rng = np.random.default_rng(2091)
    half, n = 32, 257
    axis = np.linspace(-half, half, n)
    z = surface(site["grids"], *np.meshgrid(axis, axis), rng)
    low, span = float(z.min()), float(np.ptp(z))
    # MuJoCo's in-memory rows run south to north. Share that exact array with Three.js.
    ((z-low)/span).astype("<f4").tofile(out / "moon.bin")
    rings, ring_side = skyline(site["grids"], half, out)

    # Each detailed visual and its convex contact and lidar proxy share a pose and size.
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
    return dict(n=n, half=half, low=low, span=span, rings=rings, ringSide=ring_side, rocks=rocks,
                latitude=site["latitude"], longitude=site["longitude"])


if __name__ == "__main__":
    import sys
    prepare(Path(sys.argv[1]))
