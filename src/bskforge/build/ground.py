#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Ground-segment build phase: stations, access verdicts, the planet feed.

``[[ground_station]]`` entries become one Basilisk ``GroundLocation`` per
site; every vehicle referencing a site is added to that module's
multi-spacecraft access list, so one station computes one verdict per
craft. ``ctx.ground_access_msgs[(station, vehicle)]`` exposes each
``AccessMsg`` for samplers.

A non-rotating planet makes every ground track repeat a single inertial
line, so an analytic world gives its stations a real spin: when no
``[world.spice]`` drives the central body, a small feed publishes the
sidereal planet state each dynamics tick. Absent the registry this phase
adds NOTHING - no modules, no messages, no graph change.
"""

from __future__ import annotations

from math import cos, radians, sin
from typing import Any

from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import groundLocation

from bskforge.build.context import SimContext

#: Sidereal spin given to an analytic central body [rad/s].
SIDEREAL_RATE_RAD_S = 7.2921159e-5


class _AnalyticPlanetFeed(sysModel.SysModel):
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
        # J20002Pfix maps inertial components into planet-fixed components:
        # a 3-rotation by the sidereal angle, rows nested as the payload
        # matrix expects.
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


def build_ground_stations(ctx: SimContext) -> None:
    """Build every ``[[ground_station]]`` entry and its per-vehicle access.

    Every referencing vehicle must already be built (the phase runs after
    the spacecraft phase), adding it to the site's access list.
    """
    if not ctx.config.ground_station:
        return
    planet_msg = _central_planet_msg(ctx)
    access = ctx.ground_access_msgs
    for station in ctx.config.ground_station:
        module = groundLocation.GroundLocation()
        module.ModelTag = f"gs_{station.name}"
        module.planetRadius = float(ctx.central_body.radEquator)
        module.specifyLocation(
            radians(station.lat), radians(station.long), station.elevation
        )
        module.minimumElevation = radians(station.min_elevation)
        module.planetInMsg.subscribeTo(planet_msg)
        for vehicle, bundle in ctx.bundles.items():
            if station.name not in bundle.config.ground_stations:
                continue
            module.addSpacecraftToModel(bundle.sc.scStateOutMsg)
            msg = module.accessOutMsgs[len(module.accessOutMsgs) - 1]
            access[(station.name, vehicle)] = msg
            ctx.add_scenario_recorder(f"gs_{station.name}.{vehicle}.access", msg)
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)


def _central_planet_msg(ctx: SimContext) -> Any:
    """Return the central body's planet-state message, feeding one when static.

    With ``[world.spice]`` the planet already rides ephemerides; otherwise
    the analytic feed is created - only ever reached from the registry, so
    an unfitted scenario's graph is untouched and the static
    ``central_state_msg()`` placeholder keeps its meaning for every other
    consumer.
    """
    key = ctx.config.world.central_body.lower()
    msg = ctx.planet_state_msgs.get(key)
    if msg is not None:
        return msg
    if ctx._ground_planet_msg is not None:
        return ctx._ground_planet_msg
    out = messaging.SpicePlanetStateMsg()
    feed = _AnalyticPlanetFeed(out, SIDEREAL_RATE_RAD_S)
    feed.ModelTag = "analyticPlanetFeed"
    ctx.add_dyn(feed)
    ctx.register_tag(feed.ModelTag, feed)
    ctx._ground_planet_msg = out
    return out
