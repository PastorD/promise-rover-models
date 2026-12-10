"""Lunar regolith parameters for Newton's implicit MPM granular solver.

Every number below comes from, or is derived from, the sources listed here.
Depth ``z`` is measured downward from the undisturbed surface, in meters.

[C91]  Carrier, Olhoeft & Mendell (1991), "Physical properties of the lunar
       surface", Lunar Sourcebook ch. 9, Cambridge Univ. Press.
       https://www.lpi.usra.edu/publications/books/lunar_sourcebook/pdf/Chapter09.pdf
[C72]  Costes, Farmer & George (1972), "Mobility performance of the lunar
       roving vehicle: terrestrial studies - Apollo 15 results", NASA TR R-401.
       https://ntrs.nasa.gov/citations/19730008090
[WK73] Watkins & Kovach (1973), seismic refraction, as summarized in [C91]
       pp. 516-517.
[H09]  Hasan (2009), LSU PhD dissertation (JSC-1A triaxial tests; journal
       version: Alshibli & Hasan, J. Geotech. Geoenviron. Eng. 135(5), 2009).
       https://repository.lsu.edu/gradschool_dissertations/1956
[DK15] Dunatunga & Kamrin (2015), J. Fluid Mech. 779:483-513,
       doi:10.1017/jfm.2015.383
[A19]  Agarwal et al. (2019), "Modeling of the interaction of rigid wheels
       with dry granular media", J. Terramechanics 85:1-14,
       doi:10.1016/j.jterra.2019.06.001
[DB16] Daviet & Bertails-Descoubes (2016), "A semi-implicit material point
       method for the continuum simulation of granular materials",
       ACM TOG 35(4), doi:10.1145/2897824.2925877

Mapping to Newton's MPM model
-----------------------------
Newton's rheology ([DB16]) bounds the deviatoric stress by a pressure-
dependent yield surface ``sqrt(J2) <= mu * (p + p_t)`` with a tension cutoff
``p >= -p_t`` and, optionally, a compressive cap ``p_max``. It has no plastic
volume change in shear when ``dilatancy = 0``, like the [DK15] model that [A19]
validated for rigid wheels in dry sand.

* Shear strength. [C91] Table 9.12 gives the Mohr-Coulomb peak friction angle
  and cohesion by depth. A wheel loads the soil in near plane strain. Plane
  strain with no plastic volume change gives ``sqrt(J2) = p sin(phi) +
  c cos(phi)``, so ``mu = sin(phi)`` and ``p_t = c cot(phi)``, the apex of the
  Mohr-Coulomb cone.
* Compaction. Apollo sinkage comes mostly from compaction, not shear
  failure. The Table 9.12 strength gives a bearing capacity of about 77 kPa
  under a bootprint, about ten times its 7 kPa load. Newton's cap hardens as
  ``p_max = yield_pressure * sinh(xi * ln(1/Jp))``. For a large argument this
  is an exponential normal-compression line. Matching it to the
  compression index ``Cc`` gives ``xi = ln(10) (1 + e0) / Cc``.
  The in-situ void ratio ``e0(z) = Gs / rho(z) - 1`` comes from the [C91]
  density profile. The preconsolidation pressure follows the same
  normal-compression line, ``p_c(z) = p_c_ref * 10**((e0(z_ref) - e0(z)) / Cc)``.
  ``p_c_ref`` is the one calibrated value. At the drive voxel size it makes
  a PROMISE wheel carrying one sixth of the rover's lunar weight sink by
  the amount Bekker's rigid-wheel equation predicts with the [C91]
  Table 9.14 parameters, 1.48 cm. The Apollo 15 LRV averaged 1.25 cm
  ([C72] p. 53). ``validate_regolith.py --calibrate`` repeats the fit.
  ``Cc`` is the Table 9.9 value for loose soil, which suits the surface
  layer the wheels compact (1.30 g/cm^3 at z = 0). The "dense" value,
  0.05, would make ``p_c`` rise by about 10^5 between 7.5 and 30 cm
  depth. Known limitation: a narrow bootprint-sized plate at 7 kPa sinks
  about 4 cm here, against 0.7 cm measured. The near-surface soil yields
  in shear more readily than real regolith, so treat results for small,
  flat footings as qualitative.
* Elasticity. ``E`` comes from the in-situ P-wave speed of the upper
  regolith, ``M = rho Vp^2`` ([WK73]), with the JSC-1A Poisson ratio from
  [H09]. The result is close to the [H09] JSC-1A modulus of about 10 MPa
  at 10 kPa confinement.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# [C91] Table 9.12: layer (top, bottom) in m -> (peak friction angle deg, cohesion kPa), mid-range values.
STRENGTH_LAYERS = {
    (0.00, 0.15): (42.0, 0.52),
    (0.00, 0.30): (46.0, 0.90),
    (0.30, 0.60): (54.0, 3.00),
}


def _layer_profile() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Friction angle and cohesion at layer mid-depths.

    The 15-30 cm layer is recovered from the 0-15 and 0-30 cm averages:
    ``x(15-30) = 2 x(0-30) - x(0-15)``.
    """
    phi_top, c_top = STRENGTH_LAYERS[(0.00, 0.15)]
    phi_30, c_30 = STRENGTH_LAYERS[(0.00, 0.30)]
    phi_deep, c_deep = STRENGTH_LAYERS[(0.30, 0.60)]
    depth = np.array([0.075, 0.225, 0.45])
    phi = np.array([phi_top, 2.0 * phi_30 - phi_top, phi_deep])
    cohesion = 1.0e3 * np.array([c_top, 2.0 * c_30 - c_top, c_deep])
    return depth, phi, cohesion


@dataclass(frozen=True)
class LunarRegolith:
    """Depth-dependent lunar regolith model; SI units, depth ``z`` in meters."""

    gravity: float = 1.62
    """Lunar surface gravity [m/s^2]."""
    specific_gravity: float = 3.1
    """Grain specific gravity Gs, [C91] Table 9.3 recommended value."""
    p_wave_speed: float = 105.0
    """Upper-regolith P-wave speed [m/s]: 92-114 m/s, mean 105 m/s ([WK73] in [C91] pp. 516-517)."""
    poisson_ratio: float = 0.40
    """Poisson ratio; JSC-1A unload-reload tests give 0.40-0.47 ([H09] Table 6.1)."""
    compression_index: float = 0.30
    """Compression index Cc of loose lunar soil ([C91] Table 9.9)."""
    preconsolidation_ref: float = 5.7e3
    """Preconsolidation pressure p_c [Pa] at ``reference_depth``; calibrated, see module docs."""
    reference_depth: float = 0.075
    """Mid-depth of the 0-15 cm layer [m]."""
    wheel_soil_friction: float = 0.6
    """Wheel-soil interface friction coefficient used for LRV analysis ([C72] p. 15)."""
    cap_argument: float = 3.0
    """Initial ``xi * ln(1/Jp)``. Above about 2, ``sinh`` behaves like the exponential compression line."""

    # ---- profiles -------------------------------------------------------------------------------
    @staticmethod
    def density(z):
        """Bulk density [kg/m^3]: rho = 1.92 (z+12.2)/(z+18) g/cm^3, z in cm ([C91] p. 493).

        The 0-15 cm and 0-30 cm averages are 1.50 and 1.58 g/cm^3, matching [C91] p. 492.
        """
        zc = 100.0 * np.maximum(np.asarray(z, dtype=float), 0.0)
        return 1.0e3 * 1.92 * (zc + 12.2) / (zc + 18.0)

    def void_ratio(self, z):
        """In-situ void ratio e = Gs rho_w / rho - 1 ([C91] Table 9.5: n = 1 - rho/3.1)."""
        return self.specific_gravity * 1.0e3 / self.density(z) - 1.0

    @staticmethod
    def friction_angle(z):
        """Peak friction angle [deg], interpolated between [C91] Table 9.12 layer mid-depths."""
        depth, phi, _ = _layer_profile()
        return np.interp(np.asarray(z, dtype=float), depth, phi)

    @staticmethod
    def cohesion(z):
        """Cohesion [Pa], interpolated between [C91] Table 9.12 layer mid-depths."""
        depth, _, cohesion = _layer_profile()
        return np.interp(np.asarray(z, dtype=float), depth, cohesion)

    def preconsolidation(self, z):
        """Isotropic preconsolidation pressure [Pa] along the normal-compression line."""
        e_ref = self.void_ratio(self.reference_depth)
        return self.preconsolidation_ref * 10.0 ** ((e_ref - self.void_ratio(z)) / self.compression_index)

    def hardening(self, z):
        """Cap hardening exponent xi = ln(10) (1 + e0) / Cc."""
        return math.log(10.0) * (1.0 + self.void_ratio(z)) / self.compression_index

    @property
    def young_modulus(self) -> float:
        """Young's modulus [Pa] from the P-wave modulus M = rho Vp^2 at the 0-15 cm mean density."""
        nu = self.poisson_ratio
        p_wave_modulus = 1.50e3 * self.p_wave_speed**2
        return p_wave_modulus * (1.0 + nu) * (1.0 - 2.0 * nu) / (1.0 - nu)

    # ---- Newton MPM attributes ------------------------------------------------------------------
    def mpm_attributes(self, z) -> dict[str, np.ndarray]:
        """Per-particle ``mpm:*`` custom attribute values at depths ``z``."""
        z = np.asarray(z, dtype=float)
        phi = np.radians(self.friction_angle(z))
        p_c = self.preconsolidation(z)
        xi = self.hardening(z)
        # Newton scales both the cap and the tension cutoff by sinh(xi * ln(1/Jp)).
        yield_pressure = p_c / math.sinh(self.cap_argument)
        tensile = self.cohesion(z) / np.tan(phi)
        ones = np.ones_like(z)
        return {
            "mpm:young_modulus": self.young_modulus * ones,
            "mpm:poisson_ratio": self.poisson_ratio * ones,
            "mpm:friction": np.sin(phi),
            "mpm:yield_pressure": yield_pressure,
            "mpm:tensile_yield_ratio": tensile / p_c,
            "mpm:yield_stress": 0.0 * ones,
            "mpm:hardening": xi,
            "mpm:dilatancy": 0.0 * ones,
            "mpm:particle_Jp": np.exp(-self.cap_argument / xi),
        }

    def initialize_state(self, model, state) -> None:
        """Set each particle's initial plastic compaction ``Jp`` from its depth.

        ``add_regolith_particles`` stores the depth in ``model.regolith_depth``.
        """
        jp = self.mpm_attributes(model.regolith_depth)["mpm:particle_Jp"]
        state.mpm.particle_Jp.assign(jp.astype(np.float32))

    def summary(self, bed_depth: float) -> dict:
        """Human-readable parameter table at representative depths."""
        z = np.array([0.0, 0.075, 0.15, 0.225, bed_depth])
        return {
            "depth_m": z.round(3).tolist(),
            "density_kg_m3": self.density(z).round(1).tolist(),
            "void_ratio": self.void_ratio(z).round(3).tolist(),
            "friction_angle_deg": self.friction_angle(z).round(2).tolist(),
            "cohesion_kPa": (self.cohesion(z) / 1e3).round(3).tolist(),
            "mpm_friction_sin_phi": np.sin(np.radians(self.friction_angle(z))).round(4).tolist(),
            "preconsolidation_kPa": (self.preconsolidation(z) / 1e3).round(3).tolist(),
            "cap_hardening_xi": self.hardening(z).round(3).tolist(),
            "young_modulus_MPa": round(self.young_modulus / 1e6, 3),
            "poisson_ratio": self.poisson_ratio,
            "wheel_soil_friction": self.wheel_soil_friction,
            "gravity_m_s2": self.gravity,
        }


DEFAULT_VOXEL = 0.04
"""MPM voxel size [m] used by drive.py and the validation tests."""


def add_regolith_particles(builder, soil: LunarRegolith, lo, hi, voxel: float, ppc: int = 2, seed: int = 0) -> int:
    """Fill the box ``[lo, hi]`` with regolith particles; the top face is the soil surface.

    Particles sit on a jittered lattice with ``ppc`` particles per voxel edge.
    Their mass follows the depth-dependent bulk density. The depth of each
    particle is kept in ``builder.regolith_depth`` so it can be copied onto
    the finalized model for :meth:`LunarRegolith.initialize_state`.
    """
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    spacing = voxel / ppc
    counts = np.maximum(np.round((hi - lo) / spacing).astype(int), 1)
    axes = [lo[i] + (np.arange(counts[i]) + 0.5) * (hi[i] - lo[i]) / counts[i] for i in range(3)]
    pos = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    rng = np.random.default_rng(seed)
    pos += rng.uniform(-0.25, 0.25, pos.shape) * spacing
    depth = np.clip(hi[2] - pos[:, 2], 0.0, None)
    cell = np.prod((hi - lo) / counts)
    attrs = soil.mpm_attributes(depth)
    attrs.pop("mpm:particle_Jp")
    builder.add_particles(
        pos=pos.tolist(),
        vel=np.zeros_like(pos).tolist(),
        mass=(soil.density(depth) * cell).tolist(),
        radius=[0.5 * cell ** (1.0 / 3.0)] * len(pos),
        custom_attributes={k: v.astype(np.float32).tolist() for k, v in attrs.items()},
    )
    previous = getattr(builder, "regolith_depth", np.zeros(0))
    builder.regolith_depth = np.concatenate([previous, depth])
    return len(pos)


def finalize_with_regolith(builder):
    """``builder.finalize()`` that carries the particle depths onto the model."""
    model = builder.finalize()
    model.regolith_depth = getattr(builder, "regolith_depth", np.zeros(model.particle_count))
    return model


def make_mpm_config(voxel: float, **overrides):
    """Implicit MPM settings used for regolith throughout this project."""
    from newton.solvers import SolverImplicitMPM  # noqa: PLC0415

    config = SolverImplicitMPM.Config()
    config.voxel_size = voxel
    config.max_iterations = 60
    config.tolerance = 1.0e-5
    config.strain_basis = "P0"
    config.transfer_scheme = "pic"
    config.collider_velocity_mode = "forward"
    config.critical_fraction = 0.0
    config.air_drag = 1.0
    for key, value in overrides.items():
        setattr(config, key, value)
    return config


def make_coupled_solver(model, rigid_bodies: list[int], mpm_config, rigid_substeps: int = 4, **mujoco_kwargs):
    """MuJoCo rigid bodies two-way coupled to implicit MPM through lagged proxy impulses."""
    from newton.solvers import SolverImplicitMPM, SolverMuJoCo  # noqa: PLC0415
    from newton.solvers.experimental.coupled import SolverCoupledProxy  # noqa: PLC0415

    mujoco_kwargs = {"use_mujoco_contacts": False, **mujoco_kwargs}
    solver = SolverCoupledProxy(
        model=model,
        entries=[
            SolverCoupledProxy.Entry(
                name="rigid",
                solver=lambda view: SolverMuJoCo(model=view, **mujoco_kwargs),
                bodies=rigid_bodies,
                joints=list(range(model.joint_count)),
                substeps=rigid_substeps,
            ),
            SolverCoupledProxy.Entry(
                name="mpm",
                solver=lambda view: SolverImplicitMPM(model=view, config=mpm_config),
                particles=list(range(model.particle_count)),
                in_place=True,
            ),
        ],
        coupling=SolverCoupledProxy.Config(
            proxies=[
                SolverCoupledProxy.Proxy(
                    source="rigid",
                    destination="mpm",
                    bodies=rigid_bodies,
                    mode="lagged",
                    # MPM resolves soil contact itself; no proxy collision pipeline.
                    collision_pipeline=lambda _view: None,
                )
            ],
        ),
    )
    # MPM history (plastic compaction, stress) lives only in the MPM entry state.
    return solver, solver.entry_state("mpm", "input")
