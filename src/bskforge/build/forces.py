#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Where a translation law's force goes: the ideal external force, or the thrusters.

A ``thrusterTorque`` allocation with ``carry_force`` leaves
``forceTorqueThrForceMapping`` in ``bundle.fsw["force_mapping"]``; a law's force
then reaches the thrusters in the body frame instead of the ideal effector.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import simpleNav
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.context import SimContext, SpacecraftBundle


def apply_inertial_force(ctx: SimContext, bundle: SpacecraftBundle, msg: Any) -> None:
    """Apply an inertial ``CmdForceInertialMsg`` to the vehicle."""
    mapping = bundle.fsw.get("force_mapping")
    if mapping is None:
        bundle.ext_ft.cmdForceInertialInMsg.subscribeTo(msg)
        return
    body = _InertialToBody(msg, attitude_msg(ctx, bundle))
    body.ModelTag = f"{bundle.config.name}_forceToBody"
    # Ahead of the default-priority mapping, so the force reaches it that step.
    ctx.add_fsw(body, priority=BODY_FORCE_PRIORITY)
    bundle.held.append(body)
    mapping.cmdForceInMsg.subscribeTo(body.forceOutMsg)


def apply_body_force(ctx: SimContext, bundle: SpacecraftBundle, msg: Any) -> None:
    """Apply a body-frame ``CmdForceBodyMsg`` to the vehicle."""
    mapping = bundle.fsw.get("force_mapping")
    if mapping is None:
        bundle.ext_ft.cmdForceBodyInMsg.subscribeTo(msg)
        return
    mapping.cmdForceInMsg.subscribeTo(msg)


#: Runs ahead of the default-priority FSW stack.
BODY_FORCE_PRIORITY = 30


def attitude_msg(ctx: SimContext, bundle: SpacecraftBundle) -> Any:
    """The vehicle's attitude estimate, or a truth ``simpleNav``'s."""
    if bundle.estimator_msg is not None:
        return bundle.estimator_msg
    estimator = bundle.fsw.get("estimator")
    if estimator is not None and hasattr(estimator, "attOutMsg"):
        return estimator.attOutMsg
    cached = bundle.fsw.get("truth_attitude")
    if cached is not None:
        return cached
    nav = simpleNav.SimpleNav()
    nav.ModelTag = f"{bundle.config.name}_navAtt"
    nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    ctx.add_fsw(nav)
    ctx.register_tag(nav.ModelTag, nav)
    bundle.fsw["truth_attitude"] = nav.attOutMsg
    return nav.attOutMsg


class _InertialToBody(sysModel.SysModel):
    """Re-publish an inertial force in the body frame of the attitude estimate."""

    def __init__(self, force_msg: Any, att_msg: Any) -> None:
        super().__init__()
        self.force = messaging.CmdForceInertialMsgReader()
        self.force.subscribeTo(force_msg)
        self.attitude = messaging.NavAttMsgReader()
        self.attitude.subscribeTo(att_msg)
        self.forceOutMsg = messaging.CmdForceBodyMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        payload = messaging.CmdForceBodyMsgPayload()
        if self.force.isWritten() and self.attitude.isWritten():
            dcm_BN = rbk.MRP2C(np.array(self.attitude().sigma_BN, dtype=float))
            force_N = np.array(self.force().forceRequestInertial, dtype=float)
            payload.forceRequestBody = [float(x) for x in dcm_BN @ force_N]
        self.forceOutMsg.write(payload, CurrentSimNanos, self.moduleID)
