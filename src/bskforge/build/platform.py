#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""A gimballed thruster aimed through the centre of mass.

``thrusterPlatformReference`` writes each platform axis's reference angle into
the body's own spring and damper; ``thrusterPlatformState`` turns the axis
angles into the thruster's body-frame configuration, which
``thrustCMEstimation`` reads when it estimates the centre of mass.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    hingedRigidBodyPIDMotor,
    thrustCMEstimation,
    thrusterPlatformReference,
    thrusterPlatformState,
    torqueScheduler,
)

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.errors import BuildError
from bskforge.schema.fsw import ThrusterPlatformConfig

MAX_THRUSTERS = 36


def build_thruster_platform(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """The platform reference, its state and, if declared, the CM estimate."""
    fsw = bundle.config.fsw
    cfg = fsw.thruster_platform if fsw is not None else None
    if cfg is None:
        return
    name = bundle.config.name
    body = bundle.bodies.get(cfg.body)
    thruster = bundle.thruster
    if body is None or thruster is None:
        raise BuildError(
            f"spacecraft {name!r}: thruster_platform needs body {cfg.body!r} and "
            "a thrusters effector"
        )
    index, device = _mounted(bundle, cfg)
    config_F = messaging.THRConfigMsg().write(
        messaging.THRConfigMsgPayload(  # ty: ignore
            rThrust_B=[float(x) for x in np.ravel(device.thrLoc_B)],
            tHatThrust_B=[float(x) for x in np.ravel(device.thrDir_B)],
            maxThrust=float(device.MaxThrust),
        )
    )
    bundle.held.append(config_F)

    state = thrusterPlatformState.thrusterPlatformState()
    state.ModelTag = f"{name}_platformState"
    _geometry(state, cfg)
    state.thrusterConfigFInMsg.subscribeTo(config_F)
    state.hingedRigidBody1InMsg.subscribeTo(body.spinningBodyOutMsgs[0])
    state.hingedRigidBody2InMsg.subscribeTo(body.spinningBodyOutMsgs[1])
    _add(ctx, state)

    reference = thrusterPlatformReference.thrusterPlatformReference()
    reference.ModelTag = f"{name}_platformReference"
    _geometry(reference, cfg)
    reference.theta1Max = math.radians(cfg.max_angles_deg[0])
    reference.theta2Max = math.radians(cfg.max_angles_deg[1])
    reference.K = cfg.k
    reference.Ki = cfg.ki
    reference.thrusterConfigFInMsg.subscribeTo(config_F)
    if cfg.k > 0.0 or cfg.ki > 0.0:
        if bundle.rw is None:
            raise BuildError(
                f"spacecraft {name!r}: thruster_platform momentum dumping (k, ki) "
                "reads the reaction wheels; declare a reactionWheels effector"
            )
        reference.rwConfigDataInMsg.subscribeTo(bundle.rw.cfg_msg)
        reference.rwSpeedsInMsg.subscribeTo(bundle.rw.speed_msg)
    if cfg.cm_estimation is not None:
        estimator = _cm_estimator(ctx, bundle, cfg, state)
        reference.vehConfigInMsg.subscribeTo(estimator.vehConfigOutMsgC)
    else:
        reference.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
    _add(ctx, reference)
    references = (
        reference.hingedRigidBodyRef1OutMsg,
        reference.hingedRigidBodyRef2OutMsg,
    )
    if cfg.motors is not None:
        _drive_axes(ctx, bundle, cfg, body, references)
    else:
        body.spinningBodyRefInMsgs[0].subscribeTo(references[0])
        body.spinningBodyRefInMsgs[1].subscribeTo(references[1])

    if cfg.fire:
        if thruster.cmd_src_msg is not None:
            raise BuildError(
                f"spacecraft {name!r}: thruster_platform fire = true needs a "
                "thruster set nothing else commands"
            )
        firing = _Continuous(index, ctx.config.simulation.dt.fsw)
        firing.ModelTag = f"{name}_platformFiring"
        _add(ctx, firing)
        bundle.held.append(firing)
        thruster.effector.cmdsInMsg.subscribeTo(firing.cmdOutMsg)
        thruster.cmd_src_msg = firing.cmdOutMsg

    for stream, msg in (
        ("platform_reference_1", reference.hingedRigidBodyRef1OutMsg),
        ("platform_reference_2", reference.hingedRigidBodyRef2OutMsg),
        ("platform_heading", reference.bodyHeadingOutMsg),
        ("platform_torque", reference.thrusterTorqueOutMsg),
        ("platform_thruster", state.thrusterConfigBOutMsg),
    ):
        ctx.add_scenario_recorder(f"{name}.{stream}", msg, task=FSW_TASK)


def _mounted(bundle: SpacecraftBundle, cfg: ThrusterPlatformConfig) -> tuple[int, Any]:
    """The index and simulation config of the thruster ``cfg`` names."""
    thruster = bundle.thruster
    assert thruster is not None
    devices = [
        device
        for effector in bundle.config.effectors
        if effector.type == "thrusters"
        for device in effector.thrusters
    ]
    names = [device.name for device in devices]
    index = names.index(cfg.thruster)
    return index, list(thruster.factory.thrusterList.values())[index]


#: ``torqueScheduler.lockFlag`` for each schedule.
LOCK_FLAGS = {"both": 0, "first": 1, "second": 2}


def _drive_axes(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: ThrusterPlatformConfig,
    body: Any,
    references: tuple[Any, Any],
) -> None:
    """A PID motor per axis, combined and locked by ``torqueScheduler``."""
    motors_cfg = cfg.motors
    assert motors_cfg is not None
    name = bundle.config.name
    motors = []
    for index, reference in enumerate(references):
        motor = hingedRigidBodyPIDMotor.hingedRigidBodyPIDMotor()
        motor.ModelTag = f"{name}_platformMotor{index + 1}"
        motor.K = motors_cfg.kp
        motor.P = motors_cfg.kd
        motor.I = motors_cfg.ki
        motor.hingedRigidBodyInMsg.subscribeTo(body.spinningBodyOutMsgs[index])
        motor.hingedRigidBodyRefInMsg.subscribeTo(reference)
        _add(ctx, motor)
        motors.append(motor)
    scheduler = torqueScheduler.torqueScheduler()
    scheduler.ModelTag = f"{name}_platformScheduler"
    scheduler.lockFlag = LOCK_FLAGS[motors_cfg.schedule]
    scheduler.tSwitch = motors_cfg.switch_s
    scheduler.motorTorque1InMsg.subscribeTo(motors[0].motorTorqueOutMsg)
    scheduler.motorTorque2InMsg.subscribeTo(motors[1].motorTorqueOutMsg)
    _add(ctx, scheduler)
    body.motorTorqueInMsg.subscribeTo(scheduler.motorTorqueOutMsg)
    body.motorLockInMsg.subscribeTo(scheduler.effectorLockOutMsg)
    ctx.add_scenario_recorder(
        f"{name}.platform_motor_torque", scheduler.motorTorqueOutMsg, task=FSW_TASK
    )


def _geometry(module: Any, cfg: ThrusterPlatformConfig) -> None:
    module.sigma_MB = list(cfg.sigma_MB)
    module.r_BM_M = list(cfg.r_BM_M)
    module.r_FM_F = list(cfg.r_FM_F)


def _cm_estimator(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: ThrusterPlatformConfig,
    state: Any,
) -> Any:
    """``thrustCMEstimation`` on the controller's integral feedback torque."""
    est_cfg = cfg.cm_estimation
    assert est_cfg is not None
    control = bundle.fsw.get("control")
    error = bundle.fsw.get("error_msg")
    if control is None or not hasattr(control, "intFeedbackTorqueOutMsg"):
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: cm_estimation reads mrpFeedback's "
            "integral feedback torque; declare control type mrpFeedback with ki > 0"
        )
    if error is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: cm_estimation needs a single guidance"
        )
    estimator = thrustCMEstimation.ThrustCMEstimation()
    estimator.ModelTag = f"{bundle.config.name}_cmEstimation"
    estimator.attitudeTol = est_cfg.attitude_tolerance
    estimator.r_CB_B = list(est_cfg.initial_cm_B)
    estimator.P0 = [est_cfg.initial_sigma_m**2] * 3
    estimator.R0 = [est_cfg.noise_sigma**2] * 3
    estimator.thrusterConfigBInMsg.subscribeTo(state.thrusterConfigBOutMsg)
    estimator.intFeedbackTorqueInMsg.subscribeTo(control.intFeedbackTorqueOutMsg)
    estimator.attGuidInMsg.subscribeTo(error)
    estimator.vehConfigInMsg.subscribeTo(bundle.veh_config_msg)
    _add(ctx, estimator)
    ctx.add_scenario_recorder(
        f"{bundle.config.name}.cm_estimate", estimator.cmEstDataOutMsg, task=FSW_TASK
    )
    return estimator


class _Continuous(sysModel.SysModel):
    """Fire one thruster of a set through every FSW step."""

    def __init__(self, index: int, dt_s: float) -> None:
        super().__init__()
        self.index = index
        self.on_time = 2.0 * dt_s
        self.cmdOutMsg = messaging.THRArrayOnTimeCmdMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        payload = messaging.THRArrayOnTimeCmdMsgPayload()  # ty: ignore
        on_times = [0.0] * MAX_THRUSTERS
        on_times[self.index] = self.on_time
        payload.OnTimeRequest = on_times
        self.cmdOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def _add(ctx: SimContext, module: Any) -> None:
    ctx.add_fsw(module)
    ctx.register_tag(module.ModelTag, module)
