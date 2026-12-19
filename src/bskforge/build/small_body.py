#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Small-body proximity: ``small_body_nav`` and ``smallBodyWaypoint`` translation.

Basilisk's small-body modules take the inertial origin to be the Sun: they build
the body's Hill frame from its position alone. ``SunCentred`` hands them the
vehicle's and the body's states less the Sun's, and the Sun at rest at the
origin. Its inputs and the filters' measurement models run in the dynamics task,
so they are written in the step a filter reads them. A filter starts from its
first measurement.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    smallBodyNavEKF,
    smallBodyNavUKF,
    smallBodyWaypointFeedback,
)
from Basilisk.simulation import planetNav, simpleNav
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.forces import apply_body_force
from bskforge.build.fsw import ephem_for
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.fsw import SmallBodyNavConfig, SmallBodyWaypointTranslation

#: Default process noise by state group, from Basilisk's small-body scenarios.
EKF_PROCESS_NOISE = [1.0e-7, 1.0e-6, 1.0e-6, 1.0e-7]
UKF_PROCESS_NOISE = [1.0e3, 1.0, 1.0e-6]
#: Dynamics-task order after the spacecraft (-1): navigation, the view, planetNav.
_NAV_PRIORITY = -10
_VIEW_PRIORITY = -11
_BODY_NAV_PRIORITY = -12


class SunCentred(sysModel.SysModel):
    """A vehicle's navigation and a body's ephemeris less the Sun's state."""

    def __init__(self, trans_msg: Any, body_msg: Any, sun_msg: Any) -> None:
        """Read the vehicle's ``NavTransMsg`` and the two ``EphemerisMsg``."""
        super().__init__()
        self.trans = messaging.NavTransMsgReader()
        self.trans.subscribeTo(trans_msg)
        self.body = messaging.EphemerisMsgReader()
        self.body.subscribeTo(body_msg)
        self.sun = messaging.EphemerisMsgReader()
        self.sun.subscribeTo(sun_msg)
        self.transOutMsg = messaging.NavTransMsg()
        self.bodyOutMsg = messaging.EphemerisMsg()
        self.sunOutMsg = messaging.EphemerisMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Write the shifted states and the Sun at rest at the origin."""
        sun = self.sun()
        r_sun = np.array(sun.r_BdyZero_N)
        v_sun = np.array(sun.v_BdyZero_N)
        # A reader returns the source's payload itself; write fresh copies.
        source = self.trans()
        trans = messaging.NavTransMsgPayload()
        trans.timeTag = source.timeTag
        trans.r_BN_N = [float(x) for x in np.array(source.r_BN_N) - r_sun]
        trans.v_BN_N = [float(x) for x in np.array(source.v_BN_N) - v_sun]
        trans.vehAccumDV = list(source.vehAccumDV)
        source = self.body()
        body = messaging.EphemerisMsgPayload()
        body.timeTag = source.timeTag
        body.r_BdyZero_N = [float(x) for x in np.array(source.r_BdyZero_N) - r_sun]
        body.v_BdyZero_N = [float(x) for x in np.array(source.v_BdyZero_N) - v_sun]
        body.sigma_BN = list(source.sigma_BN)
        body.omega_BN_B = list(source.omega_BN_B)
        rest = messaging.EphemerisMsgPayload()
        rest.timeTag = CurrentSimNanos
        self.transOutMsg.write(trans, CurrentSimNanos, self.moduleID)
        self.bodyOutMsg.write(body, CurrentSimNanos, self.moduleID)
        self.sunOutMsg.write(rest, CurrentSimNanos, self.moduleID)


def _view(
    ctx: SimContext, bundle: SpacecraftBundle, body: str, nav: Any, purpose: str
) -> SunCentred:
    """The Sun-centred view of ``nav``'s vehicle and ``body``."""
    view = SunCentred(
        nav.transOutMsg,
        ephem_for(ctx, body, purpose),
        ephem_for(ctx, "sun", purpose),
    )
    view.ModelTag = f"{nav.ModelTag}_sunCentred"
    ctx.add_dyn(view, priority=_VIEW_PRIORITY)
    bundle.held.append(view)
    return view


def _simple_nav(
    ctx: SimContext, bundle: SpacecraftBundle, tag: str, sigmas: list[float]
) -> Any:
    """A ``simpleNav`` on the vehicle with position and velocity noise ``sigmas``."""
    nav = simpleNav.SimpleNav()
    nav.ModelTag = f"{bundle.config.name}_{tag}"
    nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    nav.PMatrix = np.diag([*sigmas, *([0.0] * 12)]).tolist()
    # A zero bound leaves the noise's random walk unbounded.
    nav.walkBounds = [[s] for s in [*sigmas, *([0.0] * 12)]]
    ctx.add_dyn(nav, priority=_NAV_PRIORITY)
    ctx.register_tag(nav.ModelTag, nav)
    return nav


def build_small_body_nav(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: SmallBodyNavConfig
) -> None:
    """The filter, its measurement models and its first-measurement start."""
    name = bundle.config.name
    purpose = f"spacecraft {name!r} small_body_nav"
    sigmas = [cfg.position_sigma_m] * 3 + [cfg.velocity_sigma] * 3
    measured = _simple_nav(ctx, bundle, "smallBodyMeas", sigmas)
    view = _view(ctx, bundle, cfg.body, measured, purpose)
    if cfg.type == "smallBodyNavEKF":
        body_meas = planetNav.PlanetNav()
        body_meas.ModelTag = f"{name}_smallBodyEphemMeas"
        body_meas.ephemerisInMsg.subscribeTo(view.bodyOutMsg)
        att = np.radians(cfg.attitude_sigma_deg)
        rate = np.radians(cfg.rate_sigma_dps)
        noise = [0.0] * 6 + [att] * 3 + [rate] * 3
        body_meas.PMatrix = np.diag(noise).tolist()
        body_meas.walkBounds = [[s] for s in noise]
        ctx.add_dyn(body_meas, priority=_BODY_NAV_PRIORITY)
        ctx.register_tag(body_meas.ModelTag, body_meas)
        body_msg = body_meas.ephemerisOutMsg
        nav = _ekf(ctx, bundle, cfg, view.transOutMsg, measured.attOutMsg, body_msg)
        nav.sunEphemerisInMsg.subscribeTo(view.sunOutMsg)
        out = nav.smallBodyNavOutMsg
    else:
        body_msg = view.bodyOutMsg
        nav = _ukf(cfg, view.transOutMsg, body_msg)
        out = nav.smallBodyNavUKFOutMsg
    nav.ModelTag = f"{name}_{cfg.type}"
    apply_params(nav, cfg.params, f"small_body_nav {nav.ModelTag!r}")
    start = _FirstMeasurement(nav, cfg, view.transOutMsg, body_msg)
    start.ModelTag = f"{name}_smallBodyNavStart"
    ctx.add_fsw(start, priority=60)
    ctx.add_fsw(nav, priority=59)
    ctx.register_tag(nav.ModelTag, nav)
    bundle.held.append(start)
    bundle.fsw["small_body_nav"] = nav
    bundle.fsw["small_body_meas"] = measured
    bundle.fsw["small_body_view"] = view
    ctx.add_scenario_recorder(f"{name}.small_body_nav", out, task=FSW_TASK)


def _ekf(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: SmallBodyNavConfig,
    trans_msg: Any,
    att_msg: Any,
    body_msg: Any,
) -> Any:
    nav = smallBodyNavEKF.SmallBodyNavEKF()
    nav.mu_ast = _body_mu(ctx, cfg.body, bundle.config.name)
    nav.M_sc = float(bundle.config.hub.mass)
    noise = cfg.process_noise or EKF_PROCESS_NOISE
    nav.Q = np.diag(np.repeat(noise, 3)).tolist()
    att = np.radians(cfg.attitude_sigma_deg)
    rate = np.radians(cfg.rate_sigma_dps)
    sigmas = [cfg.position_sigma_m] * 3 + [cfg.velocity_sigma] * 3
    nav.R = np.diag(np.square(sigmas + [att] * 3 + [rate] * 3)).tolist()
    nav.P_k = (cfg.initial_variance * np.identity(12)).tolist()
    nav.x_hat_k = [0.0] * 12
    nav.navTransInMsg.subscribeTo(trans_msg)
    nav.navAttInMsg.subscribeTo(att_msg)
    nav.asteroidEphemerisInMsg.subscribeTo(body_msg)
    thrusters = bundle.thruster.effector.thrusterOutMsgs if bundle.thruster else []
    if not thrusters:
        # It warns every step without a thruster to read; this one never fires.
        idle = messaging.THROutputMsg().write(
            messaging.THROutputMsgPayload()  # ty: ignore
        )
        bundle.held.append(idle)
        thrusters = [idle]
    for msg in thrusters:
        nav.addThrusterToFilter(msg)
    return nav


def _ukf(cfg: SmallBodyNavConfig, trans_msg: Any, body_msg: Any) -> Any:
    nav = smallBodyNavUKF.SmallBodyNavUKF()
    noise = cfg.process_noise or UKF_PROCESS_NOISE
    nav.P_proc = np.diag(np.repeat(noise, 3)).tolist()
    nav.R_meas = (cfg.position_sigma_m**2 * np.identity(3)).tolist()
    nav.P_k = (cfg.initial_variance * np.identity(9)).tolist()
    nav.x_hat_k = [0.0] * 9
    nav.navTransInMsg.subscribeTo(trans_msg)
    nav.asteroidEphemerisInMsg.subscribeTo(body_msg)
    return nav


class _FirstMeasurement(sysModel.SysModel):
    """Set a filter's state from its first Sun-centred measurement."""

    def __init__(
        self, nav: Any, cfg: SmallBodyNavConfig, trans_msg: Any, body_msg: Any
    ) -> None:
        super().__init__()
        self.nav = nav
        self.cfg = cfg
        self.trans = messaging.NavTransMsgReader()
        self.trans.subscribeTo(trans_msg)
        self.body = messaging.EphemerisMsgReader()
        self.body.subscribeTo(body_msg)
        self.done = False

    def Reset(self, CurrentSimNanos: int) -> None:
        self.done = False

    def UpdateState(self, CurrentSimNanos: int) -> None:
        if self.done or not self.trans.isWritten():
            return
        trans, body = self.trans(), self.body()
        r = np.array(trans.r_BN_N) - np.array(body.r_BdyZero_N)
        v = np.array(trans.v_BN_N) - np.array(body.v_BdyZero_N)
        if self.cfg.type == "smallBodyNavEKF":
            dcm_on = hill_dcm(body)
            state = [*dcm_on @ r, *dcm_on @ v, *body.sigma_BN, *body.omega_BN_B]
        else:
            dcm_an = rbk.MRP2C(np.array(body.sigma_BN, dtype=float))
            omega = np.array(body.omega_BN_B)
            r_a = dcm_an @ r
            state = [*r_a, *(dcm_an @ v - np.cross(omega, r_a)), 0.0, 0.0, 0.0]
        self.nav.x_hat_k = [float(x) for x in state]
        self.done = True


def hill_dcm(body: Any) -> np.ndarray:
    """[ON] of a Sun-centred body: first axis from the Sun, third orbit normal."""
    r = np.array(body.r_BdyZero_N)
    v = np.array(body.v_BdyZero_N)
    o1 = r / np.linalg.norm(r)
    o3 = np.cross(r, v)
    o3 /= np.linalg.norm(o3)
    return np.vstack((o1, np.cross(o3, o1), o3))


def build_small_body_waypoints(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: SmallBodyWaypointTranslation
) -> None:
    """``smallBodyWaypointFeedback`` and the schedule that moves its waypoint."""
    name = bundle.config.name
    nav = bundle.fsw.get("small_body_nav")
    fsw = bundle.config.fsw
    nav_cfg = fsw.small_body_nav if fsw is not None else None
    if nav_cfg is not None and nav_cfg.body != cfg.body:
        raise BuildError(
            f"spacecraft {name!r}: small_body_nav and smallBodyWaypoint name "
            "different bodies"
        )
    law = smallBodyWaypointFeedback.SmallBodyWaypointFeedback()
    law.ModelTag = f"{name}_smallBodyWaypointFeedback"
    if nav is not None and hasattr(nav, "navTransOutMsg"):
        law.navTransInMsg.subscribeTo(nav.navTransOutMsg)
        law.navAttInMsg.subscribeTo(bundle.fsw["small_body_meas"].attOutMsg)
        # Basilisk 2.12.2's EKF leaves its body ephemeris output at the origin;
        # the law reads only the body's position and velocity.
        view = bundle.fsw["small_body_view"]
        law.asteroidEphemerisInMsg.subscribeTo(view.bodyOutMsg)
        nav.cmdForceBodyInMsg.subscribeTo(law.forceOutMsg)
    else:
        truth = _simple_nav(ctx, bundle, "waypointNav", [0.0] * 6)
        view = _view(ctx, bundle, cfg.body, truth, f"spacecraft {name!r} waypoints")
        law.navTransInMsg.subscribeTo(view.transOutMsg)
        law.navAttInMsg.subscribeTo(truth.attOutMsg)
        law.asteroidEphemerisInMsg.subscribeTo(view.bodyOutMsg)
    law.sunEphemerisInMsg.subscribeTo(view.sunOutMsg)
    hub = bundle.config.hub
    law.A_sc = cfg.area_m2
    law.M_sc = float(hub.mass)
    law.IHubPntC_B = np.array(hub.inertia, dtype=float).reshape(3, 3).tolist()
    law.mu_ast = _body_mu(ctx, cfg.body, name)
    law.K1 = (cfg.position_gain * np.identity(3)).tolist()
    law.K2 = (cfg.velocity_gain * np.identity(3)).tolist()
    first = cfg.waypoints[0]
    law.x1_ref = [float(x) for x in first.position_O]
    law.x2_ref = [float(x) for x in first.velocity_O]
    apply_params(law, cfg.params, f"translation {law.ModelTag!r}")
    schedule = _WaypointSchedule(law, cfg)
    schedule.ModelTag = f"{name}_waypoints"
    ctx.add_fsw(schedule, priority=58)
    ctx.add_fsw(law, priority=57)
    ctx.register_tag(law.ModelTag, law)
    bundle.held.append(schedule)
    bundle.fsw["translation"] = law
    apply_body_force(ctx, bundle, law.forceOutMsg)
    ctx.add_scenario_recorder(f"{name}.waypoint_force", law.forceOutMsg, task=FSW_TASK)


class _WaypointSchedule(sysModel.SysModel):
    """Hand the waypoint law the latest waypoint whose time has come."""

    def __init__(self, law: Any, cfg: SmallBodyWaypointTranslation) -> None:
        super().__init__()
        self.law = law
        self.waypoints = [(macros.sec2nano(w.at), w) for w in cfg.waypoints]
        self.active = -1

    def Reset(self, CurrentSimNanos: int) -> None:
        self.active = -1

    def UpdateState(self, CurrentSimNanos: int) -> None:
        due = [i for i, (at, _) in enumerate(self.waypoints) if at <= CurrentSimNanos]
        index = due[-1] if due else 0
        if index != self.active:
            waypoint = self.waypoints[index][1]
            self.law.x1_ref = [float(x) for x in waypoint.position_O]
            self.law.x2_ref = [float(x) for x in waypoint.velocity_O]
            self.active = index


def _body_mu(ctx: SimContext, body: str, vehicle: str) -> float:
    bodies = ctx.grav_factory.gravBodies if ctx.grav_factory else {}
    for key, grav in bodies.items():
        if key.lower() == body.lower():
            return float(grav.mu)
    raise BuildError(
        f"spacecraft {vehicle!r}: small body {body!r} is not a gravity body; "
        f"bodies: {sorted(bodies)}"
    )
