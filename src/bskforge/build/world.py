#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""World build phase: gravity bodies via ``simIncludeGravBody``."""

from __future__ import annotations

from math import cos, sin
from typing import Any

from Basilisk.architecture import messaging, sysModel
from Basilisk.utilities import simIncludeGravBody
from Basilisk.utilities.supportDataTools.dataFetcher import (
    DataFile,
    get_path,
)

from bskforge.build.context import SimContext
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.world import GravityBody

#: Tag under which ``[[modules]]`` endpoints reach the planet ephemerides.
EPHEMERIS_TAG = "ephemeris"
#: Planet names mapped to ``gravBodyFactory`` factory methods.
FACTORY_METHODS = {
    "sun": "createSun",
    "mercury": "createMercury",
    "venus": "createVenus",
    "earth": "createEarth",
    "moon": "createMoon",
    "mars": "createMars",
    "mars_barycenter": "createMarsBarycenter",
    "jupiter": "createJupiter",
    "saturn": "createSaturn",
    "uranus": "createUranus",
    "neptune": "createNeptune",
}

#: Canonical spherical-harmonics file per planet (Basilisk support data).
DEFAULT_GRAV_FILES = {
    "earth": "GGM03S",
    "moon": "GGM2BData",
}


def build_world(ctx: SimContext) -> None:
    """Create the gravity factory, all gravitating bodies and SPICE.

    Raises:
        BuildError: Central-body configuration is inconsistent, or SPICE
            is requested without an epoch / with unknown kernel names.
    """
    world = ctx.config.world
    factory = simIncludeGravBody.gravBodyFactory()
    ctx.grav_factory = factory

    bodies: dict[str, Any] = {}
    explicit_central: str | None = None
    for body_cfg in world.gravities:
        body = _create_body(factory, body_cfg)
        apply_params(body, body_cfg.params, f"gravity body {body_cfg.name!r}")
        _apply_grav_model(body, body_cfg)
        bodies[body_cfg.name.lower()] = body
        if body_cfg.central:
            if explicit_central is not None:
                raise BuildError(
                    f"world.gravities: both {explicit_central!r} and "
                    f"{body_cfg.name!r} are marked central"
                )
            explicit_central = body_cfg.name.lower()

    central_key = world.central_body.lower()
    if explicit_central is not None and explicit_central != central_key:
        raise BuildError(
            "central-body conflict: [world] central_body = "
            f"{world.central_body!r} but gravity body {explicit_central!r} "
            "carries central = true"
        )
    if central_key not in bodies:
        bodies[central_key] = _create_body(
            factory, GravityBody(name=central_key, central=True)
        )
    central = bodies[central_key]
    central.isCentralBody = True

    ctx.central_body = central
    ctx.central_mu = float(central.mu)

    if world.spice.enabled:
        _build_spice(ctx, central_key)
    _register_ephemerides(ctx)


def _build_spice(ctx: SimContext, central_key: str) -> None:
    """Create SPICE for all bodies, centred on the central body.

    Fills ``ctx.planet_state_msgs`` by lower-case body name.
    """
    world = ctx.config.world
    if not world.epoch:
        raise BuildError(
            "[world.spice].enabled requires [world].epoch, e.g. "
            'epoch = "2026-01-01 00:00:00.0 TDB"'
        )
    kernels = world.spice.kernels
    try:
        kernel_enums = (
            [DataFile.EphemerisData[name] for name in kernels] if kernels else None
        )
    except KeyError as exc:
        known = ", ".join(m.name for m in DataFile.EphemerisData)
        raise BuildError(
            f"unknown SPICE kernel {exc.args[0]!r}; Basilisk support-data "
            f"kernels: {known}"
        ) from exc

    for name, body in ctx.grav_factory.gravBodies.items():
        if name != central_key:
            body.loadEphemeris = True

    kwargs: dict[str, Any] = {"time": world.epoch}
    if kernel_enums is not None:
        kwargs["spiceKernelFileNames"] = kernel_enums
    spice = ctx.grav_factory.createSpiceInterface(**kwargs)
    spice.zeroBase = (
        world.spice.zero_base.capitalize()
        if world.spice.zero_base
        else central_key.capitalize()
    )
    ctx.spice = spice
    ctx.add_dyn(spice)

    for index, name in enumerate(ctx.grav_factory.spicePlanetNames):
        ctx.planet_state_msgs[str(name).lower()] = spice.planetStateOutMsgs[index]


class Ephemerides:
    """The ``ephemeris`` tag: one planet-state message per body, named in lower case.

    ``sun`` is always present (SPICE when it publishes the sun, else ``[world.sun]``),
    so a ``[[modules]]`` input reads ``"ephemeris.sun"`` or ``"ephemeris.<body>"``.
    """

    ModelTag = EPHEMERIS_TAG

    def __init__(self, messages: dict[str, Any]) -> None:
        """Expose each message as an attribute."""
        for name, msg in messages.items():
            setattr(self, name, msg)


def _register_ephemerides(ctx: SimContext) -> None:
    """Register the planet-state messages under the ``ephemeris`` tag."""
    messages = dict(ctx.planet_state_msgs)
    messages["sun"] = ctx.ensure_sun_msg()
    ctx.register_tag(EPHEMERIS_TAG, Ephemerides(messages))


def _apply_grav_model(body: Any, body_cfg: GravityBody) -> None:
    """Attach the configured gravity model to a body."""
    if body_cfg.grav_order is None:
        return
    file_key = body_cfg.grav_file or DEFAULT_GRAV_FILES.get(body_cfg.name)
    if file_key is None:
        raise BuildError(
            f"gravity body {body_cfg.name!r}: no default grav file; set "
            "grav_file to one of: " + ", ".join(m.name for m in DataFile.LocalGravData)
        )
    try:
        data_file = DataFile.LocalGravData[file_key]
    except KeyError as exc:
        raise BuildError(
            f"unknown grav_file {file_key!r}; Basilisk support-data files: "
            + ", ".join(m.name for m in DataFile.LocalGravData)
        ) from exc
    body.useSphericalHarmonicsGravityModel(
        str(get_path(data_file)), body_cfg.grav_order
    )


def _create_body(factory: Any, body_cfg: GravityBody) -> Any:
    """Instantiate one gravity body from its configuration."""
    if body_cfg.type == "custom":
        if body_cfg.mu is None:  # guarded by schema validator
            raise BuildError(f"custom gravity body {body_cfg.name!r} needs mu")
        body = factory.createCustomGravObject(
            body_cfg.name,
            float(body_cfg.mu),
            radEquator=body_cfg.radius or 0.0,
            modelDictionaryKey=body_cfg.model_dictionary_key or "",
        )
        return body
    factory_method = getattr(factory, FACTORY_METHODS[body_cfg.name])
    return factory_method()


#: Sidereal spin given to an analytic central body [rad/s].
SIDEREAL_RATE_RAD_S = 7.2921159e-5


class AnalyticPlanetFeed(sysModel.SysModel):
    """Publish a rotating central-body state (origin, sidereal 3-rotation).

    Attributes:
        out_msg: The ``SpicePlanetStateMsg`` destination readers subscribe to.
        omega: Spin rate about the body's third axis [rad/s].
    """

    def __init__(self, out_msg: Any, omega: float) -> None:
        """Store the destination message and the spin rate."""
        super().__init__()
        self.out_msg = out_msg
        self.omega = omega

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write the epoch-aligned state so readers start clean."""
        payload = self._payload(CurrentSimNanos)
        self.out_msg.write(payload, CurrentSimNanos, self.moduleID)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Write the sidereal state for the current sim time."""
        payload = self._payload(CurrentSimNanos)
        self.out_msg.write(payload, CurrentSimNanos, self.moduleID)

    def _payload(self, CurrentSimNanos: int) -> Any:
        """Build the planet payload at ``CurrentSimNanos``."""
        theta = self.omega * CurrentSimNanos * 1e-9
        cos_t, sin_t = cos(theta), sin(theta)
        payload = messaging.SpicePlanetStateMsgPayload()  # ty: ignore
        # J20002Pfix maps inertial to planet-fixed: a 3-rotation by theta.
        payload.J20002Pfix = [
            [cos_t, sin_t, 0.0],
            [-sin_t, cos_t, 0.0],
            [0.0, 0.0, 1.0],
        ]
        payload.J20002Pfix_dot = [
            [-self.omega * sin_t, self.omega * cos_t, 0.0],
            [-self.omega * cos_t, -self.omega * sin_t, 0.0],
            [0.0, 0.0, 0.0],
        ]
        payload.PositionVector = [0.0, 0.0, 0.0]
        payload.VelocityVector = [0.0, 0.0, 0.0]
        return payload


def publish_planet_feed(ctx: SimContext) -> Any:
    """Create the sidereal ``SpicePlanetStateMsg`` for a central body without SPICE."""
    out = messaging.SpicePlanetStateMsg()
    feed = AnalyticPlanetFeed(out, SIDEREAL_RATE_RAD_S)
    feed.ModelTag = "analyticPlanetFeed"
    ctx.add_dyn(feed)
    ctx.register_tag(feed.ModelTag, feed)
    return out
