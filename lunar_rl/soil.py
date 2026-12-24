"""Lunar SCM for Newton. Units are SI. See web/site/soil.js for the reference laws."""

import math

import torch
import warp as wp

CELL = 0.04
NX, NY = 350, 170
X0, Y0 = -3.0, -3.4
PATCH = 18  # covers a wheel's bounding sphere in any orientation
SHEAR_LENGTH = 0.018
ELASTIC = 3.2e6
FRICTION = math.tan(math.radians(35.0))


def terrain(x, y, grade, roughness, phases):
    """Flat launch pad followed by a smooth toe and a rough +X climb."""
    d = (x - 1.5).clamp_min(0)
    blend = d.clamp_max(1)
    rise = (d - 0.5 * blend) * blend  # derivative rises from 0 to 1 over one metre
    a, b, c, e = phases.unbind(1)
    # Oblique ripples, staggered bumps and long undulations, all in metres.
    bumps = (
        0.014 * torch.sin(11.4 * x + 3.5 * y + a)
        + 0.045 * torch.sin(4.6 * x + b) * torch.cos(3.7 * y + c)
        + 0.075 * torch.sin(2.1 * x - 1.3 * y + e)
    )
    return torch.tan(torch.deg2rad(grade)) * rise + roughness * blend.square() * (3 - 2 * blend) * bumps


SPECTRAL_WAVES = 12  # sinusoids per lane in the frequency-controlled terrain
SPECTRAL_SPREAD = 0.15  # log-normal spread of each wave's wavenumber around the target


def spectral_terrain(x, y, grade, height, wavenumber, direction, phase):
    """Same ramp as terrain(), with random bumps of one dominant wavelength and a fixed RMS height.

    height is the RMS bump height in metres. wavenumber, direction and phase are (lanes, waves) tensors:
    each wave has its own wavenumber [rad/m], heading on the surface and phase. Equal amplitudes give an
    RMS of height for any wavelength, so the frequency changes while the height does not.
    """
    d = (x - 1.5).clamp_min(0)
    blend = d.clamp_max(1)
    rise = (d - 0.5 * blend) * blend
    k, theta, phi = (t[..., None, None] for t in (wavenumber, direction, phase))
    waves = torch.sin(k * (x[..., None, :, :] * torch.cos(theta) + y[..., None, :, :] * torch.sin(theta)) + phi)
    bumps = height[..., None, None] * math.sqrt(2.0 / wavenumber.shape[-1]) * waves.sum(-3)
    return torch.tan(torch.deg2rad(grade))[..., None, None] * rise + blend.square() * (3 - 2 * blend) * bumps


@wp.kernel(enable_backward=False)
def _tick(clock: wp.array(dtype=int)):
    clock[0] += 1


@wp.kernel(enable_backward=False)
def _contact(
    poses: wp.array(dtype=wp.transform),
    twists: wp.array(dtype=wp.spatial_vector),
    com: wp.array(dtype=wp.vec3),
    forces: wp.array(dtype=wp.spatial_vector),
    wheels: wp.array2d(dtype=int),
    dimensions: wp.array(dtype=wp.vec2),
    bed: wp.array2d(dtype=float),
    strength: wp.array(dtype=float),
    history: wp.array2d(dtype=wp.vec4),
    last: wp.array2d(dtype=int),
    clock: wp.array(dtype=int),
    loads: wp.array2d(dtype=wp.vec2),
    dt: float,
):
    world, wheel, sample = wp.tid()
    body = wheels[world, wheel]
    pose = poses[body]
    center = wp.transform_get_translation(pose)
    i = int(wp.floor((center[0] - X0) / CELL)) + sample // PATCH - PATCH // 2 + 1
    j = int(wp.floor((center[1] - Y0) / CELL)) + sample % PATCH - PATCH // 2 + 1
    if i < 0 or j < 0 or i >= NX or j >= NY:
        return
    x = X0 + float(i) * CELL
    y = Y0 + float(j) * CELL
    dx = x - center[0]
    dy = y - center[1]

    # Intersect a vertical column with the lower envelope of a cambered cylinder.
    axle = wp.transform_vector(pose, wp.vec3(0.0, 1.0, 0.0))
    s = axle[2]
    c = wp.sqrt(wp.max(0.0, 1.0 - s * s))
    if c < 0.01:
        return
    lx = axle[0] / c
    ly = axle[1] / c
    a = dx * ly - dy * lx
    b = dx * lx + dy * ly
    radius = dimensions[wheel][0]
    width = dimensions[wheel][1]
    if wp.abs(a) >= radius:
        return
    down = wp.sqrt(radius * radius - a * a)
    side = (b - s * down) / c
    if wp.abs(side) >= 0.5 * width:
        return
    dz = (b * s - down) / c
    cell = i * NY + j
    depth = bed[world, cell] - center[2] - dz
    if depth <= 0.0:
        return

    # Give a column a single writer even when the rover is tipping over.
    for k in range(6):
        if k != wheel:
            other = wp.transform_get_translation(poses[wheels[world, k]])
            ox, oy = x - other[0], y - other[1]
            d2 = ox * ox + oy * oy
            if d2 < dx * dx + dy * dy or (d2 == dx * dx + dy * dy and k < wheel):
                return

    old = history[world, cell]
    if depth <= old[0]:
        return
    # Bekker-Wong n=1. Damping does not contribute to permanent sinkage.
    limit = strength[world] * (1400.0 / width + 820000.0) * depth
    pressure = wp.min(limit, ELASTIC * (depth - old[0]))
    rut = wp.max(old[0], depth - limit / ELASTIC)
    normal = wp.vec3(-a * ly - s * down * lx, a * lx - s * down * ly, c * down) / radius
    arm = wp.vec3(dx, dy, dz) - wp.transform_vector(pose, com[body])
    v = wp.spatial_top(twists[body]) + wp.cross(wp.spatial_bottom(twists[body]), arm)
    vn = wp.dot(v, normal)
    stress = wp.max(0.0, pressure - 10000.0 * vn)
    if stress <= 0.0:
        history[world, cell] = wp.vec4(rut, 0.0, 0.0, 0.0)
        return

    # Janosi-Hanamoto shear memory lasts only through uninterrupted contact.
    slip = wp.vec3(0.0, 0.0, 0.0)
    if last[world, cell] == clock[0] - 1:
        slip = wp.vec3(old[1], old[2], old[3])
    slip += dt * v
    slip -= wp.dot(slip, normal) * normal
    length = wp.length(slip)
    slip *= wp.min(1.0, 4.0 * SHEAR_LENGTH / (length + 1.0e-12))
    history[world, cell] = wp.vec4(rut, slip[0], slip[1], slip[2])
    last[world, cell] = clock[0]
    shear = (170.0 + stress * FRICTION) * (1.0 - wp.exp(-length / SHEAR_LENGTH))
    force = (stress * normal - shear * wp.normalize(slip)) * (CELL * CELL)
    wp.atomic_add(forces, body, wp.spatial_vector(force, wp.cross(arm, force)))
    # Integrate load and load-weighted scrub over the control interval for the reward.
    speed = wp.length(v - vn * normal)
    wp.atomic_add(loads, world, wheel, wp.vec2(1.0, speed) * (stress * CELL * CELL * dt))


class LunarSoil:
    """Persistent, world-local surface. Only the six contact patches are visited per substep."""

    def __init__(self, model, wheels, dimensions, dt):
        self.device = model.device
        self.com = model.body_com
        if any(math.hypot(radius, width / 2) > CELL * (PATCH // 2) for radius, width in dimensions):
            raise ValueError("Increase PATCH for the new wheel size")
        self.wheels = wp.array(wheels, dtype=wp.int32, device=self.device)
        self.dimensions = wp.array(dimensions, dtype=wp.vec2, device=self.device)
        self.clock = wp.zeros(1, dtype=wp.int32, device=self.device)
        n = len(wheels)
        device = str(self.device)
        self.x = X0 + CELL * torch.arange(NX, device=device)[None, :, None]
        self.y = Y0 + CELL * torch.arange(NY, device=device)[None, None, :]
        self.bed = torch.zeros((n, NX * NY), device=device)
        self.history = torch.zeros((n, NX * NY, 4), device=device)
        self.last = torch.zeros((n, NX * NY), dtype=torch.int32, device=device)
        self.strength = torch.ones(n, device=device)
        self.loads = torch.zeros((n, 6, 2), device=device)
        self.inputs = [
            self.wheels,
            self.dimensions,
            wp.from_torch(self.bed),
            wp.from_torch(self.strength),
            wp.from_torch(self.history, dtype=wp.vec4),
            wp.from_torch(self.last),
            self.clock,
            wp.from_torch(self.loads, dtype=wp.vec2),
            dt,
        ]

    def reset(self, ids, grade, roughness, phases, strength):
        h = terrain(self.x, self.y, grade[:, None, None], roughness[:, None, None], phases[:, :, None, None])
        self.bed[ids] = h.flatten(1)
        self.strength[ids] = strength
        self.history[ids] = 0
        self.last[ids] = -1
        self.loads[ids] = 0

    def reset_spectral(self, ids, grade, height, wavenumber, direction, phase, strength):
        ids = torch.as_tensor(ids, device=self.bed.device).long()
        # The wave sum holds lanes x waves x grid values, so build the surface a few lanes at a time.
        for k in range(0, len(ids), 64):
            part = slice(k, k + 64)
            h = spectral_terrain(self.x, self.y, grade[part], height[part], wavenumber[part], direction[part],
                                 phase[part])
            self.bed[ids[part]] = h.flatten(1)
        self.strength[ids] = strength
        self.history[ids] = 0
        self.last[ids] = -1
        self.loads[ids] = 0

    def apply(self, state):
        wp.launch(_tick, 1, inputs=[self.clock], device=self.device)
        wp.launch(
            _contact,
            (self.wheels.shape[0], 6, PATCH * PATCH),
            inputs=[state.body_q, state.body_qd, self.com, state.body_f, *self.inputs],
            device=self.device,
        )
