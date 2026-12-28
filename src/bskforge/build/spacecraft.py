#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Vehicle build phase: hub, orbit/attitude initial state, force/torque port."""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import extForceTorque, spacecraft, svIntegrators
from Basilisk.utilities import macros, orbitalMotion, simHelpers

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.omm import omm_state
from bskforge.build.registry import apply_params
from bskforge.schema.orbit import OrbitConfig
from bskforge.schema.spacecraft import SpacecraftSection


def build_vehicle(ctx: SimContext, sc_cfg: SpacecraftSection) -> SpacecraftBundle:
    """Create one spacecraft hub with gravity, initial state and ``extForceTorque``."""
    sc = spacecraft.Spacecraft()
    sc.ModelTag = sc_cfg.name

    hub = sc_cfg.hub
    sc.hub.mHub = hub.mass
    flat_inertia = list(hub.inertia)
    sc.hub.IHubPntBc_B = simHelpers.np2EigenMatrix3d(
        np.array(flat_inertia, dtype=float)
    )
    sc.hub.r_BcB_B = [[v] for v in hub.r_BcB_B]
    apply_params(sc, hub.params, f"spacecraft {sc_cfg.name!r} hub")

    _set_orbit_state(ctx, sc, sc_cfg)
    _set_attitude_state(sc, sc_cfg)

    ctx.grav_factory.addBodiesTo(sc)
    integrator = _integrator(sc, ctx.config.simulation.integrator)
    ctx.add_dyn(sc)
    ctx.register_tag(sc_cfg.name, sc)

    ext_ft = extForceTorque.ExtForceTorque()
    ext_ft.ModelTag = f"{sc_cfg.name}_extFT"
    sc.addDynamicEffector(ext_ft)
    ctx.add_dyn(ext_ft)
    ctx.register_tag(ext_ft.ModelTag, ext_ft)

    veh_config_msg = messaging.VehicleConfigMsg()
    veh_config_msg.write(
        messaging.VehicleConfigMsgPayload(
            ISCPntB_B=flat_inertia, massSC=sc_cfg.hub.mass
        )
    )

    bundle = SpacecraftBundle(
        config=sc_cfg, sc=sc, ext_ft=ext_ft, veh_config_msg=veh_config_msg
    )
    if integrator is not None:
        bundle.held.append(integrator)
    ctx.bundles[sc_cfg.name] = bundle
    return bundle


_INTEGRATORS = {
    "euler": "svIntegratorEuler",
    "rk2": "svIntegratorRK2",
    "rk4": "svIntegratorRK4",
    "rkf45": "svIntegratorRKF45",
    "rkf78": "svIntegratorRKF78",
}


def _integrator(sc: Any, name: str | None) -> Any:
    """Set the ``[simulation].integrator`` on ``sc``; return it to keep alive."""
    if name is None:
        return None
    integrator = getattr(svIntegrators, _INTEGRATORS[name])(sc)
    sc.setIntegrator(integrator)
    return integrator


def _set_orbit_state(ctx: SimContext, sc: Any, sc_cfg: SpacecraftSection) -> None:
    """Apply translational initial state from ``[spacecraft.orbit]``."""
    if sc_cfg.orbit is None:
        return
    r_N, v_N = orbit_state(ctx, sc_cfg.orbit)
    sc.hub.r_CN_NInit = [[c] for c in r_N]
    sc.hub.v_CN_NInit = [[c] for c in v_N]


def orbit_state(ctx: SimContext, orbit: OrbitConfig) -> tuple[list[float], list[float]]:
    """Inertial position and velocity of an ``orbit`` table about the central body."""
    if orbit.type == "rv":
        return list(orbit.rv.position), list(orbit.rv.velocity)
    if orbit.type == "omm":
        return omm_state(ctx, orbit)
    elems = orbit.elements
    oe = orbitalMotion.ClassicElements()
    oe.a = elems.a
    oe.e = elems.e
    oe.i = elems.i * macros.D2R
    oe.Omega = elems.raan * macros.D2R
    oe.omega = elems.omega * macros.D2R
    oe.f = elems.trueAnomaly * macros.D2R
    r_N, v_N = orbitalMotion.elem2rv(ctx.central_mu, oe)
    return [float(c) for c in r_N], [float(c) for c in v_N]


def _set_attitude_state(sc: Any, sc_cfg: SpacecraftSection) -> None:
    """Apply rotational initial state from ``[spacecraft.attitude]``."""
    if sc_cfg.attitude is None or sc_cfg.attitude.initial is None:
        return
    initial = sc_cfg.attitude.initial
    sc.hub.sigma_BNInit = [[v] for v in initial.sigma_BN]
    sc.hub.omega_BN_BInit = [[v] for v in initial.omega_BN_B]
