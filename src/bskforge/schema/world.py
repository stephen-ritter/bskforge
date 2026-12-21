#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""World models: ``[world]`` gravity configuration."""

from __future__ import annotations

from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3

#: Bodies that ``simIncludeGravBody.gravBodyFactory`` can create directly.
PLANET_NAMES = (
    "sun",
    "mercury",
    "venus",
    "earth",
    "moon",
    "mars",
    "mars_barycenter",
    "jupiter",
    "saturn",
    "uranus",
    "neptune",
)


class BodyOrbit(ScenarioModel):
    """Heliocentric classical elements of a body: ``[world.gravities.orbit]``.

    Attributes:
        a: Semi-major axis [m].
        e: Eccentricity.
        i_deg: Inclination [deg].
        raan_deg: Right ascension of the ascending node [deg].
        argp_deg: Argument of periapsis [deg].
        f_deg: True anomaly at the start of the run [deg].
    """

    a: float = Field(gt=0, description="Semi-major axis [m]")
    e: float = Field(0.0, ge=0, lt=1, description="Eccentricity [-]")
    i_deg: float = 0.0
    raan_deg: float = 0.0
    argp_deg: float = 0.0
    f_deg: float = 0.0


class BodyRotation(ScenarioModel):
    """Spin of a body: ``[world.gravities.rotation]``.

    Attributes:
        ra_deg: Right ascension of the north pole [deg].
        dec_deg: Declination of the north pole [deg].
        lst0_deg: Rotation angle about the pole at the start of the run [deg].
        period_s: Rotation period [s]; negative spins retrograde.
    """

    ra_deg: float = 0.0
    dec_deg: float = 90.0
    lst0_deg: float = 0.0
    period_s: float = Field(description="Rotation period [s]")

    @model_validator(mode="after")
    def _spins(self) -> BodyRotation:
        if self.period_s == 0:
            raise ValueError("rotation period_s must not be zero")
        return self


class GravityBody(PassthroughModel):
    """A gravitating body: ``[[world.gravities]]``.

    Attributes:
        name: Planet name (for ``type = "planet"``) or custom label.
        type: ``"planet"`` uses the Basilisk factory presets; ``"custom"``
            creates a body from an explicit gravitational parameter.
        central: Mark as the central body of the scenario.
        mu: Gravitational parameter for custom bodies.
        radius: Equatorial radius for custom bodies (model scaling).
        model_dictionary_key: Model-dictionary key for this body.
        grav_order: Spherical-harmonics truncation order; unset keeps the
            point-mass model.
        grav_file: Basilisk support-data grav-file key (e.g. ``"GGM03S"``,
            ``"GGM03S_J2_only"``); defaults to the planet's canonical file.
        polyhedral: Shape model of a custom body, as a support-data key
            (``"eros007790"``) or a path to a ``.tab`` or ``.obj`` file; the
            body's mass is spread evenly through it.
        orbit: Heliocentric orbit of a custom body, flown by
            ``planetEphemeris`` instead of SPICE.
        rotation: Spin of a custom body, from ``planetEphemeris``.
    """

    name: str
    type: Literal["planet", "custom"] = "planet"
    central: bool = False
    mu: float | None = Field(
        None, gt=0, description="Gravitational parameter [m^3/s^2] (custom)"
    )
    radius: float | None = Field(
        None, gt=0, description="Equatorial radius [m] (custom)"
    )
    model_dictionary_key: str | None = None
    grav_order: int | None = Field(
        None, ge=1, description="Spherical-harmonics order [-]"
    )
    grav_file: str | None = Field(None, description="LocalGravData support-file key")
    polyhedral: str | None = Field(None, description="Shape file key or path")
    orbit: BodyOrbit | None = None
    rotation: BodyRotation | None = None

    @model_validator(mode="after")
    def _check(self) -> GravityBody:
        if self.type == "planet" and self.name not in PLANET_NAMES:
            raise ValueError(
                f"unknown planet {self.name!r}; supported: "
                f'{", ".join(PLANET_NAMES)} (or set type = "custom")'
            )
        if self.type == "custom" and self.mu is None:
            raise ValueError("custom gravity bodies require an explicit mu")
        if self.grav_file is not None and self.grav_order is None:
            raise ValueError("grav_file requires grav_order")
        if self.type == "planet":
            given = [k for k in ("polyhedral", "orbit", "rotation") if getattr(self, k)]
            if given:
                raise ValueError(
                    f"{', '.join(given)} apply to a custom body; planet "
                    f"{self.name!r} takes its shape and motion from its preset "
                    "and SPICE"
                )
        if self.polyhedral is not None and self.grav_order is not None:
            raise ValueError("a body uses polyhedral or grav_order, not both")
        return self


class SunConfig(ScenarioModel):
    """A fixed inertial Sun position [m], for a scenario without SPICE ephemerides."""

    position: Vec3


class SpiceConfig(ScenarioModel):
    """SPICE ephemerides: ``[world.spice]``.

    Attributes:
        enabled: Drive non-central body and sun ephemerides from SPICE;
            requires ``[world].epoch``.
        kernels: Basilisk ``DataFile.EphemerisData`` keys (e.g. ``"de430"``);
            empty uses the default kernel set.
        zero_base: Body at the inertial origin; defaults to the central body.
            Landmark cameras need ``"sun"``.
    """

    enabled: bool = False
    kernels: list[str] = Field(default_factory=list)
    zero_base: str | None = Field(None, description="Origin body name")


class EphemerisErrors(ScenarioModel):
    """Errors on the flight software's ephemeris of one body (``planetNav``).

    Each error is a random walk with one-sigma step ``*_sigma`` held within
    ``*_bound``. The flight software's ephemeris streams as
    ``<body>.ephemeris_estimate``.

    Attributes:
        body: The body, as the scenario names it.
        position_sigma_m: Position step [m].
        velocity_sigma_mps: Velocity step [m/s].
        position_bound_m: Largest position error [m].
        velocity_bound_mps: Largest velocity error [m/s].
    """

    body: str
    position_sigma_m: float = Field(ge=0)
    velocity_sigma_mps: float = Field(0.0, ge=0)
    position_bound_m: float = Field(gt=0)
    velocity_bound_mps: float = Field(1e-3, gt=0)


class WorldSection(ScenarioModel):
    """``[world]``: gravitational environment shared by all vehicles.

    Attributes:
        central_body: Central body; created from presets if not in ``gravities``.
        epoch: SPICE time string, e.g. ``"2026-01-01 00:00:00.0 TDB"``;
            required with SPICE and also sets the WMM epoch.
        sun: A fixed Sun, set on purpose; ignored when SPICE provides the sun. Without
            either, a scenario that needs the Sun does not build.
        ephemeris_errors: Errors on the ephemerides the flight software reads.
    """

    central_body: str = "earth"
    gravities: list[GravityBody] = Field(default_factory=list)
    epoch: str | None = None
    spice: SpiceConfig = Field(default_factory=SpiceConfig)
    sun: SunConfig | None = None
    ephemeris_errors: list[EphemerisErrors] = Field(default_factory=list)
