#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Formation laws: inertialCartFeedback, etSphericalControl, spacecraftReconfig.

The first two apply an ideal inertial force to the vehicle. ``spacecraftReconfig``
fires the vehicle's thrusters and passes its own guidance's reference through
between burns, so it sits between the guidance and the tracking error.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    arcLineHoldRef,
    etSphericalControl,
    inertialCartFeedback,
    spacecraftReconfig,
)

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.forces import apply_inertial_force, attitude_msg
from bskforge.build.fsw import ensure_trans_msg
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.fsw import (
    ArcApproach,
    ElectrostaticTractorTranslation,
    InertialCartFeedbackTranslation,
    SpacecraftReconfigTranslation,
)


def build_inertial_cart_feedback(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: InertialCartFeedbackTranslation
) -> None:
    """The law and the reference that moves with its target."""
    name = bundle.config.name
    target = ensure_trans_msg(ctx, ctx.bundles[cfg.target])
    path = _approach(ctx, bundle, cfg.approach) if cfg.approach else None
    reference = _TargetReference(target, cfg.offset_N, ctx.central_mu, path)
    reference.ModelTag = f"{name}_cartReference"
    ctx.add_fsw(reference)
    bundle.held.append(reference)
    law = inertialCartFeedback.InertialCartFeedback()
    law.ModelTag = f"{name}_inertialCartFeedback"
    law.deputyNavInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    law.deputyRefInMsg.subscribeTo(reference.transRefOutMsg)
    law.deputyVehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    law.setMu(ctx.central_mu)
    law.setK((cfg.k * np.identity(3)).reshape(-1).tolist())
    law.setP((cfg.p * np.identity(3)).reshape(-1).tolist())
    _apply_force(ctx, bundle, law, law.forceOutMsg, cfg.params)


def _approach(ctx: SimContext, bundle: SpacecraftBundle, cfg: ArcApproach) -> Any:
    """The arc, line and hold about the target, as a ``TransRefMsg``."""
    path = arcLineHoldRef.ArcLineHoldRef()
    path.ModelTag = f"{bundle.config.name}_arcLineHoldRef"
    path.setRadius(cfg.radius_m)
    path.setBlendEndPosition([0.0, cfg.blend_y_m, 0.0])
    path.setFinalPosition([0.0, cfg.hold_y_m, 0.0])
    path.setTCircle(cfg.circle_s)
    path.setTTransition(cfg.blend_s)
    path.setTLinear(cfg.line_s)
    ctx.add_fsw(path)
    ctx.register_tag(path.ModelTag, path)
    bundle.held.append(path)
    ctx.add_scenario_recorder(
        f"{bundle.config.name}.approach", path.transRefOutMsg, task=FSW_TASK
    )
    return path.transRefOutMsg


class _TargetReference(sysModel.SysModel):
    """A ``TransRefMsg`` at an inertial offset, or on a path, from a vehicle."""

    def __init__(
        self,
        target_msg: Any,
        offset_N: list[float],
        mu: float,
        path_msg: Any = None,
    ) -> None:
        super().__init__()
        self.path = None
        if path_msg is not None:
            self.path = messaging.TransRefMsgReader()
            self.path.subscribeTo(path_msg)
        self.target = messaging.NavTransMsgReader()
        self.target.subscribeTo(target_msg)
        self.offset = np.asarray(offset_N, dtype=float)
        self.mu = mu
        self.transRefOutMsg = messaging.TransRefMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        target = self.target()
        r_target = np.array(target.r_BN_N, dtype=float)
        offset, velocity, accel = self.offset, np.zeros(3), np.zeros(3)
        if self.path is not None:
            path = self.path()
            offset = np.array(path.r_RN_N, dtype=float)
            velocity = np.array(path.v_RN_N, dtype=float)
            accel = np.array(path.a_RN_N, dtype=float)
        # The reference moves with the target, so it shares its acceleration.
        radius = np.linalg.norm(r_target)
        if radius > 0.0:
            accel = accel - self.mu * r_target / radius**3
        payload = messaging.TransRefMsgPayload()
        payload.r_RN_N = [float(x) for x in r_target + offset]
        payload.v_RN_N = [float(x) for x in np.array(target.v_BN_N) + velocity]
        payload.a_RN_N = [float(x) for x in accel]
        self.transRefOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def build_electrostatic_tractor(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: ElectrostaticTractorTranslation
) -> None:
    """``etSphericalControl`` on the servicer, reading its electrostatic force."""
    name = bundle.config.name
    debris = ctx.bundles[cfg.debris]
    if bundle.electrostatic_force is None:
        raise BuildError(
            f"spacecraft {name!r}: etSphericalControl reads its electrostatic "
            "force; declare [spacecraft.charging]"
        )
    law = etSphericalControl.etSphericalControl()
    law.ModelTag = f"{name}_etSphericalControl"
    law.servicerTransInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    law.debrisTransInMsg.subscribeTo(ensure_trans_msg(ctx, debris))
    law.servicerAttInMsg.subscribeTo(attitude_msg(ctx, bundle))
    law.servicerVehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    law.debrisVehicleConfigInMsg.subscribeTo(debris.veh_config_msg)
    law.eForceInMsg.subscribeTo(bundle.electrostatic_force)
    law.mu = ctx.central_mu
    law.L_r = cfg.distance_m
    law.theta_r = float(np.radians(cfg.theta_deg))
    law.phi_r = float(np.radians(cfg.phi_deg))
    law.K = (cfg.k * np.identity(3)).reshape(-1).tolist()
    law.P = (cfg.p * np.identity(3)).reshape(-1).tolist()
    _apply_force(ctx, bundle, law, law.forceInertialOutMsg, cfg.params)


def build_reconfiguration(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: SpacecraftReconfigTranslation
) -> None:
    """``spacecraftReconfig`` between the guidance and the tracking error."""
    name = bundle.config.name
    thruster = bundle.thruster
    tracking = bundle.fsw.get("tracking_error")
    reference = bundle.fsw.get("reference")
    if thruster is None or thruster.cmd_src_msg is not None:
        raise BuildError(
            f"spacecraft {name!r}: spacecraftReconfig needs a thruster set that "
            "nothing else commands"
        )
    if tracking is None or reference is None:
        raise BuildError(
            f"spacecraft {name!r}: spacecraftReconfig turns the vehicle through "
            "its guidance and control; declare a single guidance and a controller"
        )
    law = spacecraftReconfig.spacecraftReconfig()
    law.ModelTag = f"{name}_spacecraftReconfig"
    law.chiefTransInMsg.subscribeTo(ensure_trans_msg(ctx, ctx.bundles[cfg.chief]))
    law.deputyTransInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    law.thrustConfigInMsg.subscribeTo(thruster.cfg_msg)
    law.vehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    law.attRefInMsg.subscribeTo(reference)
    law.mu = ctx.central_mu
    law.attControlTime = cfg.slew_s
    law.targetClassicOED = [float(x) for x in cfg.target_difference]
    apply_params(law, cfg.params, f"translation {law.ModelTag!r}")
    ctx.add_fsw(law)
    ctx.register_tag(law.ModelTag, law)
    tracking.attRefInMsg.subscribeTo(law.attRefOutMsg)
    thruster.effector.cmdsInMsg.subscribeTo(law.onTimeOutMsg)
    thruster.cmd_src_msg = law.onTimeOutMsg
    bundle.fsw["translation"] = law


def _apply_force(
    ctx: SimContext, bundle: SpacecraftBundle, law: Any, force_msg: Any, params: dict
) -> None:
    """Add ``law`` to FSW; its inertial force acts on the hub and is recorded."""
    apply_params(law, params, f"translation {law.ModelTag!r}")
    ctx.add_fsw(law)
    ctx.register_tag(law.ModelTag, law)
    bundle.fsw["translation"] = law
    apply_inertial_force(ctx, bundle, force_msg)
    ctx.add_scenario_recorder(
        f"{bundle.config.name}.formation_force", force_msg, task=FSW_TASK
    )
