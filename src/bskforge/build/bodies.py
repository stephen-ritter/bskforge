#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Articulated-body build phase: ``[[spacecraft.bodies]]`` and hinge motors.

Every body is a state effector on its spacecraft, tagged ``<vehicle>_<name>``;
its profilers and motor are tagged with a suffix. Constant reference and lock
messages are held on the bundle so they outlive the build.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    hingedRigidBodyPIDMotor,
    prescribedRot2DOF,
    solarArrayReference,
)
from Basilisk.simulation import (
    dualHingedRigidBodyStateEffector,
    hingedBodyLinearProfiler,
    hingedRigidBodyMotor,
    hingedRigidBodyMotorSensor,
    hingedRigidBodyStateEffector,
    linearTranslationNDOFStateEffector,
    linearTranslationOneDOFStateEffector,
    nHingedRigidBodyStateEffector,
    prescribedLinearTranslation,
    prescribedMotionStateEffector,
    prescribedRotation1DOF,
    simpleNav,
    spinningBodyNDOFStateEffector,
    spinningBodyOneDOFStateEffector,
    spinningBodyTwoDOFStateEffector,
    stepperMotor,
)
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.bodies import (
    BodyConfig,
    DualHingedRigidBodyConfig,
    LinearTranslationNDOFConfig,
    LinearTranslationOneDOFConfig,
    MotorConfig,
    NHingedRigidBodyConfig,
    Panel,
    PrescribedMotionConfig,
    Rotation2DOFProfile,
    SpinningAxis,
    SpinningBodyNDOFConfig,
    SpinningBodyOneDOFConfig,
    SpinningBodyTwoDOFConfig,
    StepperProfile,
)
from bskforge.schema.recorder import RecorderConfig
from bskforge.schema.spacecraft import SpacecraftSection
from bskforge.schema.visualization import PartViz


def build_bodies(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """Attach every articulated body this vehicle declares."""
    for cfg in bundle.config.bodies:
        BODY_BUILDERS[cfg.type](ctx, bundle, cfg)


def build_motor(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    tag: str,
    stream: str,
    cfg: MotorConfig,
    sensed_msg: Any,
    torque_in: Any,
    drive_axis_B: np.ndarray,
) -> None:
    """Drive a hinge or spinning stage to ``cfg``'s target through ``torque_in``."""
    if cfg.sensor is not None:
        sensed_msg = _motor_sensor(ctx, bundle, tag, stream, cfg, sensed_msg)
    if cfg.track_sun is not None:
        reference = _sun_tracking(
            ctx, bundle, tag, cfg.track_sun.normal_B, drive_axis_B, sensed_msg
        )
    elif cfg.profile is not None:
        profiler = hingedBodyLinearProfiler.HingedBodyLinearProfiler()
        profiler.ModelTag = f"{tag}_profile"
        profiler.startTime = macros.sec2nano(cfg.profile.start_s)
        profiler.endTime = macros.sec2nano(cfg.profile.end_s)
        profiler.startTheta = math.radians(cfg.profile.start_deg)
        profiler.endTheta = math.radians(cfg.profile.end_deg)
        ctx.add_dyn(profiler)
        ctx.register_tag(profiler.ModelTag, profiler)
        reference = profiler.hingedRigidBodyReferenceOutMsg
    else:
        reference = _hinge_state(bundle, math.radians(cfg.angle_deg or 0.0))

    if cfg.ki_Nm_per_rad_s is not None:
        motor = hingedRigidBodyPIDMotor.hingedRigidBodyPIDMotor()
        motor.K = cfg.kp_Nm_per_rad
        motor.P = cfg.kd_Nm_s_per_rad
        motor.I = cfg.ki_Nm_per_rad_s
        motor.hingedRigidBodyInMsg.subscribeTo(sensed_msg)
        motor.hingedRigidBodyRefInMsg.subscribeTo(reference)
        add: Callable[[Any], None] = ctx.add_fsw
    else:
        motor = hingedRigidBodyMotor.HingedRigidBodyMotor()
        motor.K = cfg.kp_Nm_per_rad
        motor.P = cfg.kd_Nm_s_per_rad
        motor.uMax = cfg.max_torque_Nm if cfg.max_torque_Nm is not None else -1.0
        motor.hingedBodyStateSensedInMsg.subscribeTo(sensed_msg)
        motor.hingedBodyStateReferenceInMsg.subscribeTo(reference)
        add = ctx.add_dyn
    motor.ModelTag = f"{tag}_motor"
    add(motor)
    ctx.register_tag(motor.ModelTag, motor)
    torque_in.subscribeTo(motor.motorTorqueOutMsg)
    bundle.body_msgs[f"{stream}_motor"] = (motor.motorTorqueOutMsg, cfg.recorder)


def _build_spinning_one(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: SpinningBodyOneDOFConfig
) -> None:
    body = spinningBodyOneDOFStateEffector.SpinningBodyOneDOFStateEffector()
    axis = cfg.axis
    body.mass = axis.mass_kg
    body.IPntSc_S = _matrix(axis.inertia_kg_m2)
    body.r_SB_B = list(axis.location)
    body.r_ScS_S = list(axis.com_S)
    body.sHat_S = list(axis.axis_S)
    body.dcm_S0B = _dcm(axis.sigma_S0P)
    body.k = axis.stiffness_Nm_per_rad
    body.c = axis.damping_Nm_s_per_rad
    body.thetaInit = math.radians(axis.angle_init_deg)
    body.thetaDotInit = math.radians(axis.angle_rate_init_dps)
    tag = _attach(ctx, bundle, cfg, body)
    if axis.angle_ref_deg is not None:
        body.spinningBodyRefInMsg.subscribeTo(
            _hinge_state(bundle, math.radians(axis.angle_ref_deg))
        )
    if axis.locked:
        body.motorLockInMsg.subscribeTo(_locks(bundle, [axis.locked]))
    stream = f"body_{cfg.name}"
    bundle.body_msgs[stream] = (body.spinningBodyOutMsg, cfg.recorder)
    draw_part(bundle, tag, body.spinningBodyConfigLogOutMsg, axis.viz)
    if cfg.motor is not None:
        build_motor(
            ctx,
            bundle,
            tag,
            stream,
            cfg.motor,
            body.spinningBodyOutMsg,
            body.motorTorqueInMsg,
            rbk.MRP2C(np.asarray(axis.sigma_S0P, dtype=float)).T
            @ np.asarray(axis.axis_S, dtype=float),
        )


def _build_spinning_two(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: SpinningBodyTwoDOFConfig
) -> None:
    body = spinningBodyTwoDOFStateEffector.SpinningBodyTwoDOFStateEffector()
    first, second = cfg.axes
    body.mass1, body.mass2 = first.mass_kg, second.mass_kg
    body.IS1PntSc1_S1 = _matrix(first.inertia_kg_m2)
    body.IS2PntSc2_S2 = _matrix(second.inertia_kg_m2)
    body.r_S1B_B = list(first.location)
    body.r_S2S1_S1 = list(second.location)
    body.r_Sc1S1_S1 = list(first.com_S)
    body.r_Sc2S2_S2 = list(second.com_S)
    body.s1Hat_S1 = list(first.axis_S)
    body.s2Hat_S2 = list(second.axis_S)
    body.dcm_S10B = _dcm(first.sigma_S0P)
    body.dcm_S20S1 = _dcm(second.sigma_S0P)
    body.k1, body.k2 = first.stiffness_Nm_per_rad, second.stiffness_Nm_per_rad
    body.c1, body.c2 = first.damping_Nm_s_per_rad, second.damping_Nm_s_per_rad
    body.theta1Init = math.radians(first.angle_init_deg)
    body.theta2Init = math.radians(second.angle_init_deg)
    body.theta1DotInit = math.radians(first.angle_rate_init_dps)
    body.theta2DotInit = math.radians(second.angle_rate_init_dps)
    tag = _attach(ctx, bundle, cfg, body)
    _spinning_refs_and_locks(bundle, cfg.axes, body)
    _draw_each(
        bundle, tag, body.spinningBodyConfigLogOutMsgs, [a.viz for a in cfg.axes]
    )
    _record_each(
        bundle, cfg.name, body.spinningBodyOutMsgs, len(cfg.axes), cfg.recorder
    )


def _build_spinning_n(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: SpinningBodyNDOFConfig
) -> None:
    body = spinningBodyNDOFStateEffector.SpinningBodyNDOFStateEffector()
    for axis in cfg.axes:
        stage = spinningBodyNDOFStateEffector.SpinningBody()
        stage.setMass(axis.mass_kg)
        stage.setISPntSc_S(_matrix(axis.inertia_kg_m2))
        stage.setDCM_S0P(_dcm(axis.sigma_S0P))
        stage.setR_ScS_S(list(axis.com_S))
        stage.setR_SP_P(list(axis.location))
        stage.setSHat_S(list(axis.axis_S))
        stage.setK(axis.stiffness_Nm_per_rad)
        stage.setC(axis.damping_Nm_s_per_rad)
        stage.setThetaInit(math.radians(axis.angle_init_deg))
        stage.setThetaDotInit(math.radians(axis.angle_rate_init_dps))
        body.addSpinningBody(stage)
    tag = _attach(ctx, bundle, cfg, body)
    _spinning_refs_and_locks(bundle, cfg.axes, body)
    _draw_each(
        bundle, tag, body.spinningBodyConfigLogOutMsgs, [a.viz for a in cfg.axes]
    )
    _record_each(
        bundle, cfg.name, body.spinningBodyOutMsgs, len(cfg.axes), cfg.recorder
    )


def _build_translating_one(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: LinearTranslationOneDOFConfig
) -> None:
    body = linearTranslationOneDOFStateEffector.LinearTranslationOneDOFStateEffector()
    axis = cfg.axis
    body.setMass(axis.mass_kg)
    body.setIPntFc_F(_matrix(axis.inertia_kg_m2))
    body.setR_F0B_B(list(axis.location))
    body.setR_FcF_F(list(axis.com_F))
    body.setFHat_B(list(axis.axis_P))
    body.setDCM_FB(_dcm(axis.sigma_FP))
    body.setK(axis.stiffness_N_per_m)
    body.setC(axis.damping_N_s_per_m)
    body.setRhoInit(axis.offset_init_m)
    body.setRhoDotInit(axis.rate_init_m_s)
    tag = _attach(ctx, bundle, cfg, body)
    draw_part(bundle, tag, body.translatingBodyConfigLogOutMsg, axis.viz)
    if axis.offset_ref_m is not None:
        body.translatingBodyRefInMsg.subscribeTo(
            _slide_state(bundle, axis.offset_ref_m)
        )
    if axis.locked:
        body.motorLockInMsg.subscribeTo(_locks(bundle, [True]))
    bundle.body_msgs[f"body_{cfg.name}"] = (body.translatingBodyOutMsg, cfg.recorder)


def _build_translating_n(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: LinearTranslationNDOFConfig
) -> None:
    body = linearTranslationNDOFStateEffector.LinearTranslationNDOFStateEffector()
    for axis in cfg.axes:
        stage = linearTranslationNDOFStateEffector.TranslatingBody()
        stage.setMass(axis.mass_kg)
        stage.setIPntFc_F(_matrix(axis.inertia_kg_m2))
        stage.setDCM_FP(_dcm(axis.sigma_FP))
        stage.setR_FcF_F(list(axis.com_F))
        stage.setR_F0P_P(list(axis.location))
        stage.setFHat_P(list(axis.axis_P))
        stage.setK(axis.stiffness_N_per_m)
        stage.setC(axis.damping_N_s_per_m)
        stage.setRhoInit(axis.offset_init_m)
        stage.setRhoDotInit(axis.rate_init_m_s)
        body.addTranslatingBody(stage)
    tag = _attach(ctx, bundle, cfg, body)
    _draw_each(
        bundle, tag, body.translatingBodyConfigLogOutMsgs, [a.viz for a in cfg.axes]
    )
    for index, axis in enumerate(cfg.axes):
        if axis.offset_ref_m is not None:
            body.translatingBodyRefInMsgs[index].subscribeTo(
                _slide_state(bundle, axis.offset_ref_m)
            )
    if any(axis.locked for axis in cfg.axes):
        body.motorLockInMsg.subscribeTo(_locks(bundle, [a.locked for a in cfg.axes]))
    _record_each(
        bundle, cfg.name, body.translatingBodyOutMsgs, len(cfg.axes), cfg.recorder
    )


def _build_dual_hinged(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: DualHingedRigidBodyConfig
) -> None:
    body = dualHingedRigidBodyStateEffector.DualHingedRigidBodyStateEffector()
    first, second = cfg.panels
    body.mass1, body.mass2 = first.mass_kg, second.mass_kg
    body.d1, body.d2 = first.com_distance_m, second.com_distance_m
    body.l1 = cfg.hinge_spacing_m
    body.k1, body.k2 = first.stiffness_Nm_per_rad, second.stiffness_Nm_per_rad
    body.c1, body.c2 = first.damping_Nm_s_per_rad, second.damping_Nm_s_per_rad
    body.theta1Init = math.radians(first.angle_init_deg)
    body.theta2Init = math.radians(second.angle_init_deg)
    body.theta1DotInit = math.radians(first.angle_rate_init_dps)
    body.theta2DotInit = math.radians(second.angle_rate_init_dps)
    body.IPntS1_S1 = _matrix(first.inertia_kg_m2)
    body.IPntS2_S2 = _matrix(second.inertia_kg_m2)
    body.r_H1B_B = [[v] for v in cfg.hinge_location_B]
    body.dcm_H1B = _dcm(cfg.sigma_HB)
    body.thetaH2S1 = math.radians(cfg.second_hinge_offset_deg)
    tag = _attach(ctx, bundle, cfg, body)
    _record_each(bundle, cfg.name, body.dualHingedRigidBodyOutMsgs, 2, cfg.recorder)
    _draw_each(
        bundle,
        tag,
        body.dualHingedRigidBodyConfigLogOutMsgs,
        [p.viz for p in cfg.panels],
    )


def _build_n_hinged(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: NHingedRigidBodyConfig
) -> None:
    body = nHingedRigidBodyStateEffector.NHingedRigidBodyStateEffector()
    body.r_HB_B = [[v] for v in cfg.hinge_location_B]
    body.dcm_HB = _dcm(cfg.sigma_HB)
    for panel_cfg in cfg.panels:
        body.addHingedPanel(_panel(panel_cfg))
    tag = _attach(ctx, bundle, cfg, body)
    _draw_each(
        bundle, tag, body.nHingedRigidBodyConfigLogOutMsgs, [p.viz for p in cfg.panels]
    )
    _record_each(
        bundle, cfg.name, body.nHingedRigidBodyOutMsgs, len(cfg.panels), cfg.recorder
    )


def _build_prescribed(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: PrescribedMotionConfig
) -> None:
    body = prescribedMotionStateEffector.PrescribedMotionStateEffector()
    body.setMass(cfg.mass_kg)
    body.setIPntPc_P(_matrix(cfg.inertia_kg_m2))
    body.setR_MB_B(list(cfg.mount_location_B))
    body.setR_PcP_P(list(cfg.com_P))
    body.setSigma_MB(list(cfg.sigma_MB))
    body.setR_PM_M([0.0, 0.0, 0.0])
    body.setRPrime_PM_M([0.0, 0.0, 0.0])
    body.setRPrimePrime_PM_M([0.0, 0.0, 0.0])
    body.setOmega_PM_P([0.0, 0.0, 0.0])
    body.setOmegaPrime_PM_P([0.0, 0.0, 0.0])
    body.setSigma_PM([0.0, 0.0, 0.0])
    tag = _attach(ctx, bundle, cfg, body)
    draw_part(bundle, tag, body.prescribedMotionConfigLogOutMsg, cfg.viz)
    stream = f"body_{cfg.name}"

    rotation = cfg.rotation
    if isinstance(rotation, Rotation2DOFProfile):
        profiler = prescribedRot2DOF.prescribedRot2DOF()
        profiler.rotAxis1_M = _unit(rotation.axis1_M)
        profiler.rotAxis2_P1 = _unit(rotation.axis2_P1)
        profiler.phiDDotMax = math.radians(rotation.max_accel_dps2)
        profiler.spinningBodyRef1InMsg.subscribeTo(
            _hinge_state(bundle, math.radians(rotation.angle1_ref_deg))
        )
        profiler.spinningBodyRef2InMsg.subscribeTo(
            _hinge_state(bundle, math.radians(rotation.angle2_ref_deg))
        )
        _profiler(ctx, f"{tag}_rotation", profiler)
        body.prescribedRotationInMsg.subscribeTo(profiler.prescribedRotationOutMsg)
    elif isinstance(rotation, StepperProfile):
        _build_stepper(ctx, bundle, body, tag, stream, cfg, rotation)
    elif rotation is not None:
        axis = _unit(rotation.axis_M)
        profiler = prescribedRotation1DOF.PrescribedRotation1DOF()
        profiler.setRotHat_M(axis)
        profiler.setThetaDDotMax(math.radians(rotation.max_accel_dps2))
        profiler.setThetaInit(math.radians(rotation.angle_init_deg))
        profiler.setCoastOptionBangDuration(rotation.coast_bang_s)
        profiler.setSmoothingDuration(rotation.smoothing_s)
        profiler.spinningBodyInMsg.subscribeTo(
            _hinge_state(bundle, math.radians(rotation.angle_ref_deg))
        )
        _profiler(ctx, f"{tag}_rotation", profiler)
        body.setSigma_PM(
            list(rbk.PRV2MRP(math.radians(rotation.angle_init_deg) * np.asarray(axis)))
        )
        body.prescribedRotationInMsg.subscribeTo(profiler.prescribedRotationOutMsg)
        bundle.body_msgs[f"{stream}_angle"] = (
            profiler.spinningBodyOutMsg,
            cfg.recorder,
        )

    if cfg.translation is not None:
        move = cfg.translation
        axis = _unit(move.axis_M)
        profiler = prescribedLinearTranslation.PrescribedLinearTranslation()
        profiler.setTransHat_M(axis)
        profiler.setTransAccelMax(move.max_accel_m_s2)
        profiler.setTransPosInit(move.offset_init_m)
        profiler.setCoastOptionBangDuration(move.coast_bang_s)
        profiler.setSmoothingDuration(move.smoothing_s)
        profiler.linearTranslationRigidBodyInMsg.subscribeTo(
            _slide_state(bundle, move.offset_ref_m)
        )
        _profiler(ctx, f"{tag}_translation", profiler)
        body.setR_PM_M([move.offset_init_m * v for v in axis])
        body.prescribedTranslationInMsg.subscribeTo(
            profiler.prescribedTranslationOutMsg
        )
        bundle.body_msgs[f"{stream}_offset"] = (
            profiler.linearTranslationRigidBodyOutMsg,
            cfg.recorder,
        )

    if cfg.rotation is not None:
        bundle.body_msgs[f"{stream}_rotation"] = (
            body.prescribedRotationOutMsg,
            cfg.recorder,
        )
    if cfg.translation is not None:
        bundle.body_msgs[f"{stream}_translation"] = (
            body.prescribedTranslationOutMsg,
            cfg.recorder,
        )


def _build_stepper(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    body: Any,
    tag: str,
    stream: str,
    cfg: PrescribedMotionConfig,
    rotation: StepperProfile,
) -> None:
    """Turn the body in whole ``stepperMotor`` steps toward each command."""
    axis = _unit(rotation.axis_M)
    init = math.radians(rotation.angle_init_deg)
    step = math.radians(rotation.step_angle_deg)
    motor = stepperMotor.StepperMotor()
    motor.setThetaInit(init)
    motor.setStepAngle(step)
    motor.setStepTime(rotation.step_time_s)
    commands = _StepCommands(motor.stepperMotorOutMsg, rotation, init, step)
    commands.ModelTag = f"{tag}_stepCommands"
    motor.motorStepCommandInMsg.subscribeTo(commands.cmdOutMsg)
    turn = _StepperRotation(motor.stepperMotorOutMsg, np.asarray(axis))
    turn.ModelTag = f"{tag}_stepRotation"
    for module in (commands, motor, turn):
        ctx.add_dyn(module, priority=STEPPER_PRIORITY)
    ctx.register_tag(f"{tag}_rotation", motor)
    bundle.held.extend([commands, turn])
    body.setSigma_PM(list(rbk.PRV2MRP(init * np.asarray(axis))))
    body.prescribedRotationInMsg.subscribeTo(turn.rotationOutMsg)
    bundle.body_msgs[f"{stream}_stepper"] = (motor.stepperMotorOutMsg, cfg.recorder)


#: Ahead of the spacecraft, so each step's angle reaches the body that step.
STEPPER_PRIORITY = 20


class _StepCommands(sysModel.SysModel):
    """Command the steps from where the motor will stop to each target angle."""

    def __init__(
        self, motor_msg: Any, rotation: StepperProfile, init: float, step: float
    ) -> None:
        super().__init__()
        self.motor = messaging.StepperMotorMsgReader()
        self.motor.subscribeTo(motor_msg)
        self.commands = [
            (macros.sec2nano(c.at), math.radians(c.angle_deg))
            for c in rotation.commands
        ]
        self.init = init
        self.step = step
        self.cmdOutMsg = messaging.MotorStepCommandMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        due = [c for c in self.commands if c[0] <= CurrentSimNanos]
        if not due:
            return
        self.commands = self.commands[len(due) :]
        target = due[-1][1]
        start = self.init
        if self.motor.isWritten():
            state = self.motor()
            steps_done = (state.theta - self.init) / self.step
            if state.thetaDot > 0.0:
                steps_done = math.ceil(steps_done - 1e-9)
            elif state.thetaDot < 0.0:
                steps_done = math.floor(steps_done + 1e-9)
            start = self.init + round(steps_done) * self.step
        payload = messaging.MotorStepCommandMsgPayload()
        payload.stepsCommanded = round((target - start) / self.step)
        self.cmdOutMsg.write(payload, CurrentSimNanos, self.moduleID)


class _StepperRotation(sysModel.SysModel):
    """Re-publish a stepper motor's angle as a ``PrescribedRotationMsg``."""

    def __init__(self, motor_msg: Any, axis: np.ndarray) -> None:
        super().__init__()
        self.motor = messaging.StepperMotorMsgReader()
        self.motor.subscribeTo(motor_msg)
        self.axis = axis
        self.rotationOutMsg = messaging.PrescribedRotationMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        state = self.motor()
        payload = messaging.PrescribedRotationMsgPayload()  # ty: ignore
        payload.sigma_PM = list(rbk.PRV2MRP(state.theta * self.axis))
        payload.omega_PM_P = list(state.thetaDot * self.axis)
        payload.omegaPrime_PM_P = list(state.thetaDDot * self.axis)
        self.rotationOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def _motor_sensor(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    tag: str,
    stream: str,
    cfg: MotorConfig,
    true_msg: Any,
) -> Any:
    """The joint state as ``hingedRigidBodyMotorSensor`` measures it."""
    sensor_cfg = cfg.sensor
    assert sensor_cfg is not None
    sensor = hingedRigidBodyMotorSensor.HingedRigidBodyMotorSensor()
    sensor.ModelTag = f"{tag}_sensor"
    sensor.thetaNoiseStd = math.radians(sensor_cfg.angle_noise_deg)
    sensor.thetaDotNoiseStd = math.radians(sensor_cfg.rate_noise_dps)
    sensor.thetaBias = math.radians(sensor_cfg.angle_bias_deg)
    sensor.thetaDotBias = math.radians(sensor_cfg.rate_bias_dps)
    sensor.thetaLSB = math.radians(sensor_cfg.angle_lsb_deg)
    sensor.thetaDotLSB = math.radians(sensor_cfg.rate_lsb_dps)
    sensor.hingedRigidBodyMotorSensorInMsg.subscribeTo(true_msg)
    ctx.add_dyn(sensor)
    ctx.register_tag(sensor.ModelTag, sensor)
    bundle.body_msgs[f"{stream}_sensed"] = (
        sensor.hingedRigidBodyMotorSensorOutMsg,
        cfg.recorder,
    )
    return sensor.hingedRigidBodyMotorSensorOutMsg


BODY_CLASSES: dict[str, Any] = {
    "spinningBodyOneDOF": (
        spinningBodyOneDOFStateEffector.SpinningBodyOneDOFStateEffector
    ),
    "spinningBodyTwoDOF": (
        spinningBodyTwoDOFStateEffector.SpinningBodyTwoDOFStateEffector
    ),
    "spinningBodyNDOF": spinningBodyNDOFStateEffector.SpinningBodyNDOFStateEffector,
    "linearTranslationOneDOF": (
        linearTranslationOneDOFStateEffector.LinearTranslationOneDOFStateEffector
    ),
    "linearTranslationNDOF": (
        linearTranslationNDOFStateEffector.LinearTranslationNDOFStateEffector
    ),
    "dualHingedRigidBody": (
        dualHingedRigidBodyStateEffector.DualHingedRigidBodyStateEffector
    ),
    "nHingedRigidBody": nHingedRigidBodyStateEffector.NHingedRigidBodyStateEffector,
    "prescribedMotion": prescribedMotionStateEffector.PrescribedMotionStateEffector,
}


def part_classes(sc_cfg: SpacecraftSection) -> dict[str, str]:
    """Map each hinge and body part of a vehicle to its Basilisk class path.

    Keys are tags without the ``<vehicle>_`` prefix: ``<name>`` for the effector,
    ``<name>_motor``, ``<name>_profile``, ``<name>_rotation`` and
    ``<name>_translation`` for the parts that drive it.
    """
    parts: dict[str, Any] = {}
    for hinge in sc_cfg.hinge:
        parts[hinge.name] = hingedRigidBodyStateEffector.HingedRigidBodyStateEffector
        if hinge.motor is not None:
            parts.update(_motor_classes(hinge.name, hinge.motor))
    for body in sc_cfg.bodies:
        parts[body.name] = BODY_CLASSES[body.type]
        if isinstance(body, SpinningBodyOneDOFConfig) and body.motor is not None:
            parts.update(_motor_classes(body.name, body.motor))
        if isinstance(body, PrescribedMotionConfig):
            if isinstance(body.rotation, Rotation2DOFProfile):
                parts[f"{body.name}_rotation"] = prescribedRot2DOF.prescribedRot2DOF
            elif body.rotation is not None:
                parts[f"{body.name}_rotation"] = (
                    prescribedRotation1DOF.PrescribedRotation1DOF
                )
            if body.translation is not None:
                parts[f"{body.name}_translation"] = (
                    prescribedLinearTranslation.PrescribedLinearTranslation
                )
    return {name: f"{cls.__module__}.{cls.__name__}" for name, cls in parts.items()}


def _motor_classes(name: str, cfg: MotorConfig) -> dict[str, Any]:
    parts: dict[str, Any] = {
        f"{name}_motor": (
            hingedRigidBodyPIDMotor.hingedRigidBodyPIDMotor
            if cfg.ki_Nm_per_rad_s is not None
            else hingedRigidBodyMotor.HingedRigidBodyMotor
        )
    }
    if cfg.profile is not None:
        parts[f"{name}_profile"] = hingedBodyLinearProfiler.HingedBodyLinearProfiler
    return parts


BODY_BUILDERS: dict[str, Callable[[SimContext, SpacecraftBundle, Any], None]] = {
    "spinningBodyOneDOF": _build_spinning_one,
    "spinningBodyTwoDOF": _build_spinning_two,
    "spinningBodyNDOF": _build_spinning_n,
    "linearTranslationOneDOF": _build_translating_one,
    "linearTranslationNDOF": _build_translating_n,
    "dualHingedRigidBody": _build_dual_hinged,
    "nHingedRigidBody": _build_n_hinged,
    "prescribedMotion": _build_prescribed,
}


def _attach(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: BodyConfig, body: Any
) -> str:
    """Tag ``body``, apply its raw params and add it to the spacecraft and the task."""
    body.ModelTag = f"{bundle.config.name}_{cfg.name}"
    apply_params(body, cfg.params, f"body {body.ModelTag!r}")
    bundle.sc.addStateEffector(body)
    ctx.add_dyn(body)
    ctx.register_tag(body.ModelTag, body)
    bundle.bodies[cfg.name] = body
    return body.ModelTag


def draw_part(
    bundle: SpacecraftBundle, name: str, state_msg: Any, viz: PartViz | None
) -> None:
    """Send a stage's pose to the renderer as a child of its spacecraft, if modelled."""
    if viz is not None:
        bundle.viz_parts.append((name, state_msg, viz))


def _draw_each(
    bundle: SpacecraftBundle, tag: str, msgs: Any, vizzes: list[PartViz | None]
) -> None:
    """Draw stage ``i`` of a chain as ``<tag>_<i>``, counting from 1."""
    for index, viz in enumerate(vizzes):
        draw_part(bundle, f"{tag}_{index + 1}", msgs[index], viz)


def _profiler(ctx: SimContext, tag: str, profiler: Any) -> None:
    profiler.ModelTag = tag
    ctx.add_dyn(profiler)
    ctx.register_tag(tag, profiler)


def _spinning_refs_and_locks(
    bundle: SpacecraftBundle, axes: list[SpinningAxis], body: Any
) -> None:
    for index, axis in enumerate(axes):
        if axis.angle_ref_deg is not None:
            body.spinningBodyRefInMsgs[index].subscribeTo(
                _hinge_state(bundle, math.radians(axis.angle_ref_deg))
            )
    if any(axis.locked for axis in axes):
        body.motorLockInMsg.subscribeTo(_locks(bundle, [a.locked for a in axes]))


def _record_each(
    bundle: SpacecraftBundle, name: str, msgs: Any, count: int, cfg: RecorderConfig
) -> None:
    """Record stage ``i`` of a chain as ``body_<name>_<i>``, counting from 1."""
    for index in range(count):
        bundle.body_msgs[f"body_{name}_{index + 1}"] = (msgs[index], cfg)


def _panel(cfg: Panel) -> Any:
    panel = nHingedRigidBodyStateEffector.HingedPanel()
    panel.mass = cfg.mass_kg
    panel.d = cfg.com_distance_m
    panel.k = cfg.stiffness_Nm_per_rad
    panel.c = cfg.damping_Nm_s_per_rad
    panel.IPntS_S = _matrix(cfg.inertia_kg_m2)
    panel.thetaInit = math.radians(cfg.angle_init_deg)
    panel.thetaDotInit = math.radians(cfg.angle_rate_init_dps)
    return panel


def _sun_tracking(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    tag: str,
    normal_B: list[float],
    drive_axis_B: np.ndarray,
    sensed_msg: Any,
) -> Any:
    """``solarArrayReference`` from a truth ``simpleNav`` that carries the Sun."""
    nav = simpleNav.SimpleNav()
    nav.ModelTag = f"{tag}_sunNav"
    nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    nav.sunStateInMsg.subscribeTo(ctx.ensure_sun_msg())
    ctx.add_fsw(nav)
    ctx.register_tag(nav.ModelTag, nav)
    reference = solarArrayReference.solarArrayReference()
    reference.ModelTag = f"{tag}_sunTracking"
    reference.a1Hat_B = [float(v) for v in drive_axis_B / np.linalg.norm(drive_axis_B)]
    normal = np.asarray(normal_B, dtype=float)
    reference.a2Hat_B = [float(v) for v in normal / np.linalg.norm(normal)]
    reference.attitudeFrame = 1  # the current attitude; no reference is read
    reference.pointingMode = 0  # most power
    unused_reference = messaging.AttRefMsg().write(messaging.AttRefMsgPayload())
    bundle.held.append(unused_reference)
    reference.attNavInMsg.subscribeTo(nav.attOutMsg)
    reference.attRefInMsg.subscribeTo(unused_reference)
    reference.hingedRigidBodyInMsg.subscribeTo(sensed_msg)
    ctx.add_fsw(reference)
    ctx.register_tag(reference.ModelTag, reference)
    return reference.hingedRigidBodyRefOutMsg


def _hinge_state(bundle: SpacecraftBundle, theta: float) -> Any:
    """A constant hinge-angle message, held on the bundle."""
    msg = messaging.HingedRigidBodyMsg().write(
        messaging.HingedRigidBodyMsgPayload(theta=theta, thetaDot=0.0)
    )
    bundle.held.append(msg)
    return msg


def _slide_state(bundle: SpacecraftBundle, rho: float) -> Any:
    """A constant translation-offset message, held on the bundle."""
    msg = messaging.LinearTranslationRigidBodyMsg().write(
        messaging.LinearTranslationRigidBodyMsgPayload(rho=rho, rhoDot=0.0)
    )
    bundle.held.append(msg)
    return msg


def _locks(bundle: SpacecraftBundle, flags: list[bool]) -> Any:
    """A constant lock message with one flag per stage, held on the bundle."""
    msg = messaging.ArrayEffectorLockMsg().write(
        messaging.ArrayEffectorLockMsgPayload(
            effectorLockFlag=[int(flag) for flag in flags]
        )
    )
    bundle.held.append(msg)
    return msg


def _matrix(flat: list[float]) -> list[list[float]]:
    return [[float(flat[3 * row + col]) for col in range(3)] for row in range(3)]


def _dcm(sigma: list[float]) -> list[list[float]]:
    return [
        [float(v) for v in row] for row in rbk.MRP2C(np.asarray(sigma, dtype=float))
    ]


def _unit(vector: list[float]) -> list[float]:
    norm = math.sqrt(sum(v * v for v in vector))
    if norm == 0.0:
        raise BuildError("an axis must not be the zero vector")
    return [v / norm for v in vector]


__all__ = [
    "BODY_BUILDERS",
    "BODY_CLASSES",
    "build_bodies",
    "build_motor",
    "draw_part",
    "part_classes",
]
