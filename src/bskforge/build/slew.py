#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``type = "constrainedSlew"`` guidance: a planned slew that starts at a set time.

``constrainedAttitudeManeuver`` plans in its ``Reset`` and times its spline from
zero, so it runs outside any task: the planner below resets it at the slew's
start and reads the spline relative to that time.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import constrainedAttitudeManeuver
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.errors import BuildError
from bskforge.schema.fsw import ConstrainedSlewGuidance, SlewZone


class SlewPlanner(sysModel.SysModel):
    """Hold the start attitude, plan at ``at``, then follow the planned path."""

    def __init__(self, planner: Any, at_ns: int, state_msg: Any) -> None:
        """Keep the planner, the start time and the spacecraft state."""
        super().__init__()
        self.planner = planner
        self.at_ns = at_ns
        self.state = messaging.SCStatesMsgReader()
        self.state.subscribeTo(state_msg)
        self.start_ns: int | None = None
        self.hold: np.ndarray | None = None
        self.attRefOutMsg = messaging.AttRefMsg()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Forget the plan and the held attitude."""
        self.start_ns = None
        self.hold = None

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Write the held attitude before the slew and the path from its start."""
        payload = messaging.AttRefMsgPayload()
        if self.start_ns is None and CurrentSimNanos >= self.at_ns:
            self.planner.Reset(CurrentSimNanos)
            if self.planner.path.N < 3:
                raise RuntimeError(
                    f"{self.ModelTag}: no path to the goal clears the zones; "
                    "change grid, the goal or the zones"
                )
            self.start_ns = CurrentSimNanos
        if self.start_ns is None:
            if self.hold is None:
                self.hold = np.array(self.state().sigma_BN, dtype=float)
            payload.sigma_RN = [float(v) for v in self.hold]
        else:
            t = (CurrentSimNanos - self.start_ns) * macros.NANO2SEC
            sigma, rate, accel = (
                np.array([self.planner.Output.getStates(t, order, i) for i in range(3)])
                for order in range(3)
            )
            omega_R = rbk.dMRP2Omega(sigma, rate)
            domega_R = rbk.ddMRP2dOmega(sigma, rate, accel)
            dcm_RN = rbk.MRP2C(sigma)
            payload.sigma_RN = [float(v) for v in sigma]
            payload.omega_RN_N = [float(v) for v in dcm_RN.T @ omega_R]
            payload.domega_RN_N = [float(v) for v in dcm_RN.T @ domega_R]
        self.attRefOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def build_constrained_slew(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: ConstrainedSlewGuidance,
    prefix: str,
) -> SlewPlanner:
    """The configured planner and the model that runs it."""
    planner = constrainedAttitudeManeuver.ConstrainedAttitudeManeuver(guid.grid)
    planner.ModelTag = f"{prefix}_constrainedAttitudeManeuver"
    # Basilisk 2.12.2 leaves these unset; zone inputs set them when written.
    planner.constraints.keepOut = False
    planner.constraints.keepIn = False
    planner.sigma_BN_goal = [float(v) for v in guid.sigma_BN_goal]
    planner.omega_BN_B_goal = [float(v) for v in guid.omega_BN_B_goal]
    planner.avgOmega = float(np.radians(guid.avg_rate_deg_s))
    planner.BSplineType = 0 if guid.spline == "interpolate" else 1
    planner.costFcnType = 0 if guid.cost == "distance" else 1
    planner.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    planner.vehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    # The planner checks both zone inputs; an unwritten message means no zone.
    unwritten = messaging.SpicePlanetStateMsg()
    bundle.held.append(unwritten)
    planner.keepOutCelBodyInMsg.subscribeTo(unwritten)
    planner.keepInCelBodyInMsg.subscribeTo(unwritten)
    if guid.keep_out is not None:
        planner.keepOutCelBodyInMsg.subscribeTo(_body_msg(ctx, guid.keep_out, prefix))
        for b in guid.keep_out.boresights:
            planner.appendKeepOutDirection(
                _unit(b.boresight_B), float(np.radians(b.fov_deg))
            )
    if guid.keep_in is not None:
        planner.keepInCelBodyInMsg.subscribeTo(_body_msg(ctx, guid.keep_in, prefix))
        for b in guid.keep_in.boresights:
            planner.appendKeepInDirection(
                _unit(b.boresight_B), float(np.radians(b.fov_deg))
            )
    ctx.register_tag(planner.ModelTag, planner)
    model = SlewPlanner(planner, macros.sec2nano(guid.at), bundle.sc.scStateOutMsg)
    model.ModelTag = f"{prefix}_constrainedSlew"
    bundle.held.append(planner)
    return model


def _body_msg(ctx: SimContext, zone: SlewZone, prefix: str) -> Any:
    """The zone body's ephemeris message."""
    if zone.body == "sun":
        return ctx.ensure_sun_msg()
    msg = ctx.planet_state_msgs.get(zone.body)
    if msg is None:
        raise BuildError(
            f"guidance {prefix!r}: zone body {zone.body!r} has no ephemeris; use "
            f"'sun' or a body with an ephemeris: {sorted(ctx.planet_state_msgs)}"
        )
    return msg


def _unit(vector: list[float]) -> list[float]:
    v = np.asarray(vector, dtype=float)
    return [float(x) for x in v / np.linalg.norm(v)]
