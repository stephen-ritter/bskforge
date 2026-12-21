#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""World build phase: gravity bodies, with SPICE or planetEphemeris placing them.

Custom bodies with an orbit or rotation get their states from one ``planetEphemeris``.
When the central body has an orbit, the module reports every body relative to it, and
the Sun's state is the central body's heliocentric state reversed.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from math import cos, sin
from typing import Any

from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import planetEphemeris
from Basilisk.utilities import orbitalMotion, simIncludeGravBody
from Basilisk.utilities.supportDataTools.dataFetcher import (
    DataFile,
    get_path,
)

from bskforge.build.context import SimContext
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.world import BodyOrbit, GravityBody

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
        _apply_grav_model(ctx, body, body_cfg)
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
    else:
        _build_planet_ephemeris(ctx, bodies, central_key)
    _register_ephemerides(ctx)


#: Orbit standing in for a central body that only spins: planetEphemeris needs one,
#: and reporting relative to the central body puts it at the origin.
_PLACEHOLDER_ORBIT = BodyOrbit(a=orbitalMotion.AU * 1000.0)


def _build_planet_ephemeris(
    ctx: SimContext, bodies: dict[str, Any], central_key: str
) -> None:
    """Fly the custom bodies with an orbit or rotation through ``planetEphemeris``."""
    flown = [b for b in ctx.config.world.gravities if b.orbit or b.rotation]
    if not flown:
        return
    names = [b.name.lower() for b in flown]
    module = planetEphemeris.PlanetEphemeris()
    module.ModelTag = "planetEphemeris"
    module.setPlanetNames(planetEphemeris.StringVector(names))
    module.planetElements = planetEphemeris.classicElementVector(
        [_elements(b.orbit or _PLACEHOLDER_ORBIT) for b in flown]
    )
    if any(b.rotation for b in flown):
        spins = [b.rotation for b in flown]
        module.rightAscension = planetEphemeris.DoubleVector(
            [math.radians(r.ra_deg) if r else 0.0 for r in spins]
        )
        module.declination = planetEphemeris.DoubleVector(
            [math.radians(r.dec_deg) if r else math.pi / 2 for r in spins]
        )
        module.lst0 = planetEphemeris.DoubleVector(
            [math.radians(r.lst0_deg) if r else 0.0 for r in spins]
        )
        module.rotRate = planetEphemeris.DoubleVector(
            [2.0 * math.pi / r.period_s if r else 0.0 for r in spins]
        )
    central = next((b for b in flown if b.name.lower() == central_key), None)
    if central is not None:
        module.zeroBase = central_key
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    for index, name in enumerate(names):
        msg = module.planetOutMsgs[index]
        bodies[name].planetBodyInMsg.subscribeTo(msg)
        ctx.planet_state_msgs[name] = msg
    if central is not None and central.orbit is not None:
        ctx.planet_state_msgs["sun"] = _sun_from_central(ctx, central.orbit)
    elif central_key == "sun":
        ctx.planet_state_msgs["sun"] = ctx.central_state_msg()


def _elements(orbit: BodyOrbit) -> Any:
    """``ClassicElements`` from a body's heliocentric orbit."""
    elements = planetEphemeris.ClassicElements()
    elements.a = orbit.a
    elements.e = orbit.e
    elements.i = math.radians(orbit.i_deg)
    elements.Omega = math.radians(orbit.raan_deg)
    elements.omega = math.radians(orbit.argp_deg)
    elements.f = math.radians(orbit.f_deg)
    return elements


def _sun_from_central(ctx: SimContext, orbit: BodyOrbit) -> Any:
    """The Sun's state relative to a central body flying ``orbit``."""
    heliocentric = planetEphemeris.PlanetEphemeris()
    heliocentric.ModelTag = "centralHeliocentric"
    heliocentric.setPlanetNames(planetEphemeris.StringVector(["central"]))
    heliocentric.planetElements = planetEphemeris.classicElementVector(
        [_elements(orbit)]
    )
    ctx.add_dyn(heliocentric)
    out = messaging.SpicePlanetStateMsg()
    feed = SunFromCentral(heliocentric.planetOutMsgs[0], out)
    feed.ModelTag = "sunFromCentral"
    ctx.add_dyn(feed)
    ctx.hold(heliocentric, feed)
    return out


class SunFromCentral(sysModel.SysModel):
    """Publish the Sun's state as the central body's heliocentric state reversed."""

    def __init__(self, central_msg: Any, out_msg: Any) -> None:
        """Read ``central_msg``; write ``out_msg``."""
        super().__init__()
        self.central_msg = central_msg
        self.out_msg = out_msg
        self.reader = central_msg.addSubscriber()
        self.name = "sun"

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write the starting state."""
        self.UpdateState(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Write the Sun's state for this step."""
        central = self.reader()
        payload = messaging.SpicePlanetStateMsgPayload()  # ty: ignore
        payload.PositionVector = [-float(x) for x in central.PositionVector]
        payload.VelocityVector = [-float(x) for x in central.VelocityVector]
        payload.J20002Pfix = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        payload.PlanetName = self.name
        self.out_msg.write(payload, CurrentSimNanos, self.moduleID)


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

    A ``[[modules]]`` input reads ``"ephemeris.sun"`` or ``"ephemeris.<body>"``. ``sun``
    resolves when read: SPICE when it publishes the sun, else ``[world.sun]``, else a
    BuildError.
    """

    ModelTag = EPHEMERIS_TAG

    def __init__(self, messages: dict[str, Any], sun: Callable[[], Any]) -> None:
        """Expose each message as an attribute; ``sun`` gives the Sun's when read."""
        self._sun = sun
        for name, msg in messages.items():
            setattr(self, name, msg)

    def __getattr__(self, name: str) -> Any:
        """Resolve ``sun`` on first read."""
        if name == "sun":
            return self._sun()
        raise AttributeError(name)


def _register_ephemerides(ctx: SimContext) -> None:
    """Register the planet-state messages under the ``ephemeris`` tag."""
    messages = {n: msg for n, msg in ctx.planet_state_msgs.items() if n != "sun"}
    ctx.register_tag(EPHEMERIS_TAG, Ephemerides(messages, ctx.ensure_sun_msg))


def _apply_grav_model(ctx: SimContext, body: Any, body_cfg: GravityBody) -> None:
    """Attach the configured gravity model to a body."""
    if body_cfg.polyhedral is not None:
        key = body_cfg.polyhedral
        names = [m.name for m in DataFile.LocalGravData]
        path = (
            get_path(DataFile.LocalGravData[key])
            if key in names
            else ctx.scenario_path(key)
        )
        body.usePolyhedralGravityModel(str(path))
        return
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
