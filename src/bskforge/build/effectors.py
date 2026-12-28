#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Effector build phase: wheels, thrusters, torque bars and control moment gyros."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import rwMotorVoltage
from Basilisk.simulation import (
    MtbEffector,
    encoder,
    fuelTank,
    linearSpringMassDamper,
    motorVoltageInterface,
    reactionWheelStateEffector,
    sphericalPendulum,
    thrusterDynamicEffector,
    thrusterStateEffector,
    vscmgStateEffector,
)
from Basilisk.utilities import fswSetupVSCMGs, macros, simIncludeRW, simIncludeThruster

from bskforge.build.context import (
    FSW_TASK,
    CmgBundle,
    MtbBundle,
    RwBundle,
    SimContext,
    SpacecraftBundle,
    ThrusterBundle,
)
from bskforge.build.environment import MAGNETIC_FIELD
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.effectors import (
    CmgDevice,
    CmgsConfig,
    FuelTankConfig,
    MtbConfig,
    ReactionWheelsConfig,
    SpringSlosh,
    ThrustersConfig,
    WheelConfig,
)

#: Thrust rise and decay rate of an ``instant`` set [rad/s]: on or off in 1 us.
INSTANT_CUTOFF_RAD_S = 1.0e6

#: Jitter model label -> Basilisk RWModel enum.
#: Runs after the default-priority FSW stack.
VOLTAGE_PRIORITY = -20

JITTER_MODELS = {
    "none": reactionWheelStateEffector.BalancedWheels,
    "constant": reactionWheelStateEffector.JitterSimple,
    "speedDependent": reactionWheelStateEffector.JitterFullyCoupled,
}

EFFECTOR_BUILDERS: dict[str, Callable[..., Any]] = {}


def effector_builder(type_name: str) -> Callable[[Callable], Callable]:
    """Register a builder function for an effector ``type``."""

    def _decorator(fn: Callable) -> Callable:
        EFFECTOR_BUILDERS[type_name] = fn
        return fn

    return _decorator


@effector_builder("reactionWheels")
def build_reaction_wheels(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: ReactionWheelsConfig
) -> None:
    """Attach a reaction-wheel state effector built from ``simIncludeRW``."""
    if not cfg.wheels:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: reactionWheels effector has no wheels"
        )

    factory = simIncludeRW.rwFactory()
    for index, wheel in enumerate(cfg.wheels):
        label = _wheel_label(wheel, index)
        device = factory.create(
            "custom",
            list(wheel.direction_B),
            Js=cfg.inertia,
            maxMomentum=cfg.inertia * wheel.max_speed,
            Omega=wheel.initial_speed,  # [rpm]
            # without a declared limit, pass torques through unclamped
            useMaxTorque=wheel.max_torque is not None,
            u_max=wheel.max_torque if wheel.max_torque is not None else 1e10,
            RWModel=JITTER_MODELS[wheel.jitter_model],
            label=label,
            **wheel.params,
        )
        if wheel.mass is not None:
            device.mass = wheel.mass
        if wheel.position_B is not None:
            device.rWB_B = list(wheel.position_B)

    rw_effector = reactionWheelStateEffector.ReactionWheelStateEffector()
    rw_effector.ModelTag = f"{bundle.config.name}_rwEff"
    rw_effector.includeWheelMassProperties = cfg.own_mass
    factory.addToSpacecraft(rw_effector.ModelTag, rw_effector, bundle.sc)
    ctx.add_dyn(rw_effector)
    ctx.register_tag(rw_effector.ModelTag, rw_effector)

    bundle.rw = RwBundle(
        effector=rw_effector,
        factory=factory,
        cfg_msg=factory.getConfigMessage(),
        recorder_cfg=cfg.recorder,
        speed_msg=rw_effector.rwSpeedOutMsg,
        torque_in=rw_effector.rwMotorCmdInMsg,
    )
    name = bundle.config.name
    if cfg.encoder is not None:
        counter = encoder.Encoder()
        counter.ModelTag = f"{name}_rwEncoder"
        counter.numRW = len(cfg.wheels)
        counter.clicksPerRotation = cfg.encoder.clicks_per_rotation
        counter.rwSpeedInMsg.subscribeTo(rw_effector.rwSpeedOutMsg)
        ctx.add_dyn(counter)
        ctx.register_tag(counter.ModelTag, counter)
        bundle.rw.speed_msg = counter.rwSpeedOutMsg
        ctx.add_scenario_recorder(f"{name}.rw_speeds_sensed", counter.rwSpeedOutMsg)
    if cfg.voltage is not None:
        _drive_by_voltage(ctx, bundle, cfg, factory)


def _drive_by_voltage(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: ReactionWheelsConfig, factory: Any
) -> None:
    """Route the wheel torques through ``rwMotorVoltage`` and the motors."""
    rw = bundle.rw
    volts = cfg.voltage
    assert rw is not None and volts is not None
    name = bundle.config.name
    count = len(cfg.wheels)
    u_max = np.array([wheel.u_max for wheel in factory.rwList.values()], dtype=float)
    motors = motorVoltageInterface.MotorVoltageInterface()
    motors.ModelTag = f"{name}_rwMotors"
    motors.setGains(u_max / volts.max_v)
    motors.setScaleFactors(np.array(volts.scale_factors or [1.0] * count))
    motors.setBiases(np.array(volts.biases_Nm or [0.0] * count))
    rw.effector.rwMotorCmdInMsg.subscribeTo(motors.motorTorqueOutMsg)
    ctx.add_dyn(motors)
    ctx.register_tag(motors.ModelTag, motors)

    command = rwMotorVoltage.rwMotorVoltage()
    command.ModelTag = f"{name}_rwMotorVoltage"
    command.VMax = volts.max_v
    command.VMin = volts.min_v
    command.K = volts.speed_gain
    command.rwParamsInMsg.subscribeTo(rw.cfg_msg)
    if volts.speed_gain > 0.0:
        command.rwSpeedInMsg.subscribeTo(rw.speed_msg)
    motors.motorVoltageInMsg.subscribeTo(command.voltageOutMsg)
    # After the control stack, so each step's torques reach the motors that step.
    ctx.add_fsw(command, priority=VOLTAGE_PRIORITY)
    ctx.register_tag(command.ModelTag, command)
    rw.torque_in = command.torqueInMsg
    ctx.add_scenario_recorder(
        f"{name}.rw_voltages", command.voltageOutMsg, task=FSW_TASK
    )


def _add_mounted(
    bundle: SpacecraftBundle, factory: Any, effector: Any, mounts: list[str | None]
) -> None:
    """Add each thruster to the hub, or to the second stage of its mount."""
    effector.ModelTag = f"{bundle.config.name}_thrEff"
    for device, mount in zip(factory.thrusterList.values(), mounts, strict=True):
        if mount is None:
            effector.addThruster(device)
            continue
        body = bundle.bodies.get(mount)
        if body is None or not hasattr(body, "spinningBodyConfigLogOutMsgs"):
            raise BuildError(
                f"spacecraft {bundle.config.name!r}: thruster mount {mount!r} is "
                "not a spinningBodyTwoDOF body"
            )
        effector.addThruster(device, body.spinningBodyConfigLogOutMsgs[1])
    if isinstance(effector, thrusterStateEffector.ThrusterStateEffector):
        bundle.sc.addStateEffector(effector)
    else:
        bundle.sc.addDynamicEffector(effector)


def _wheel_label(wheel: WheelConfig, index: int) -> str:
    """Return a Basilisk-valid (<=5 char) RW device label."""
    return (wheel.name or f"RW{index}")[:5]


@effector_builder("thrusters")
def build_thrusters(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: ThrustersConfig
) -> None:
    """Attach a thruster effector built from ``simIncludeThruster``.

    ``thrusterStateEffector`` averages thrust over each step, so a pulse delivers
    its impulse wherever in a step it ends. Only ``thrusterDynamicEffector`` models
    blowdown, and it samples thrust at the integrator's stages.
    """
    blowdown = cfg.blowdown()
    factory = simIncludeThruster.thrusterFactory()
    for index, device in enumerate(cfg.thrusters):
        kwargs: dict[str, Any] = dict(device.params)
        if device.max_thrust is not None:
            kwargs["MaxThrust"] = device.max_thrust
        if device.min_on_time is not None:
            kwargs["MinOnTime"] = device.min_on_time
        if device.cutoff_frequency is not None:
            kwargs["cutoffFrequency"] = device.cutoff_frequency
        elif cfg.dynamics == "instant":
            kwargs["cutoffFrequency"] = INSTANT_CUTOFF_RAD_S
        factory.create(
            device.model,
            list(device.position_B),
            list(device.direction_B),
            label=(device.name or f"TH{index}")[:5],
            **kwargs,
        )
    if blowdown:
        effector = thrusterDynamicEffector.ThrusterDynamicEffector()
    else:
        effector = thrusterStateEffector.ThrusterStateEffector()
    mounts = [device.mount for device in cfg.thrusters]
    if any(mounts):
        _add_mounted(bundle, factory, effector, mounts)
    else:
        factory.addToSpacecraft(f"{bundle.config.name}_thrEff", effector, bundle.sc)
    # Runs before the spacecraft: a pulse counts from its command's write time,
    # so a command read after the step's integration loses that step of thrust.
    ctx.add_dyn(effector, priority=0)
    ctx.register_tag(f"{bundle.config.name}_thrEff", effector)

    tank = None
    tank_model = None
    if cfg.fuel_tank is not None:
        # The tank drains with thrust but does not cut thrust when empty;
        # callers that need that must read fuelMass and withhold commands.
        tank = fuelTank.FuelTank()
        tank_model = fuelTank.FuelTankModelConstantVolume()
        tank_model.propMassInit = cfg.fuel_tank.fuel_mass
        tank_model.maxFuelMass = cfg.fuel_tank.fuel_mass
        tank_model.radiusTankInit = cfg.fuel_tank.radius_m
        tank_model.r_TcT_TInit = [[float(c)] for c in cfg.fuel_tank.position_B]
        tank.setTankModel(tank_model)
        tank.addThrusterSet(effector)
        bundle.sc.addStateEffector(tank)
        ctx.add_dyn(tank)
        ctx.register_tag(f"{bundle.config.name}_tank", tank)
        _add_slosh(ctx, bundle, tank, cfg.fuel_tank)

    bundle.thruster = ThrusterBundle(
        effector=effector,
        factory=factory,
        cfg_msg=factory.getConfigMessage(),
        tank=tank,
        tank_model=tank_model,
    )


def _add_slosh(
    ctx: SimContext, bundle: SpacecraftBundle, tank: Any, cfg: FuelTankConfig
) -> None:
    """Attach the tank's slosh masses, tagged ``<vehicle>_slosh<i>``."""
    center = [[float(c)] for c in cfg.position_B]
    for index, slosh in enumerate(cfg.slosh):
        if isinstance(slosh, SpringSlosh):
            particle = linearSpringMassDamper.LinearSpringMassDamper()
            particle.k = slosh.k
            particle.c = slosh.c
            position = slosh.position_B or cfg.position_B
            particle.r_PB_B = [[float(c)] for c in position]
            axis = np.asarray(slosh.direction_B, dtype=float)
            particle.pHat_B = [[float(c)] for c in axis / np.linalg.norm(axis)]
            particle.rhoInit = slosh.rho_init
            particle.rhoDotInit = slosh.rho_dot_init
        else:
            particle = sphericalPendulum.SphericalPendulum()
            particle.pendulumRadius = slosh.length
            particle.D = (np.eye(3) * slosh.damping).tolist()
            particle.d = center
            particle.pHat_01 = [[1.0], [0.0], [0.0]]
            particle.pHat_02 = [[0.0], [1.0], [0.0]]
            particle.pHat_03 = [[0.0], [0.0], [1.0]]
            particle.phiDotInit = slosh.phi_dot_init
            particle.thetaDotInit = slosh.theta_dot_init
        particle.massInit = slosh.mass
        particle.ModelTag = f"{bundle.config.name}_slosh{index}"
        tank.pushFuelSloshParticle(particle)
        bundle.sc.addStateEffector(particle)
        ctx.register_tag(particle.ModelTag, particle)
        bundle.held.append(particle)


@effector_builder("cmgs")
def build_cmgs(ctx: SimContext, bundle: SpacecraftBundle, cfg: CmgsConfig) -> None:
    """Attach a variable-speed control moment gyro set and its FSW array message."""
    effector = vscmgStateEffector.VSCMGStateEffector()
    effector.ModelTag = f"{bundle.config.name}_cmgEff"
    fswSetupVSCMGs.clearSetup()
    for device in cfg.devices:
        gg, gs, gt = _cmg_axes(device)
        effector.AddVSCMG(_cmg_payload(device, gg, gs, gt))
        fswSetupVSCMGs.create(
            gs,
            gt,
            gg,
            *device.gimbal_inertia,
            *device.wheel_inertia,
            device.wheel_speed_rpm * macros.RPM,
            np.radians(device.gimbal_angle_deg),
            0.0,
        )
    cfg_msg = fswSetupVSCMGs.writeConfigMessage()
    fswSetupVSCMGs.clearSetup()
    # zero motor torques until an allocation or the scenario drives the set
    idle = messaging.VSCMGArrayTorqueMsg().write(messaging.VSCMGArrayTorqueMsgPayload())
    effector.cmdsInMsg.subscribeTo(idle)
    bundle.sc.addStateEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)
    bundle.held.append(idle)
    bundle.cmg = CmgBundle(
        effector=effector, cfg_msg=cfg_msg, recorder_cfg=cfg.recorder
    )


def _cmg_axes(device: CmgDevice) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return the unit gimbal, spin and transverse axes at zero gimbal angle."""
    gg = np.asarray(device.gimbal_axis_B, dtype=float)
    gs = np.asarray(device.spin_axis_B, dtype=float)
    gg /= np.linalg.norm(gg)
    gs /= np.linalg.norm(gs)
    return gg, gs, np.cross(gg, gs)


def _cmg_payload(device: CmgDevice, gg: Any, gs: Any, gt: Any) -> Any:
    """Return the effector's ``VSCMGConfigMsgPayload`` for one gyro."""
    gyro = messaging.VSCMGConfigMsgPayload()
    gyro.rGB_B = [[float(c)] for c in device.position_B]
    gyro.gsHat0_B = [[float(c)] for c in gs]
    gyro.gtHat0_B = [[float(c)] for c in gt]
    gyro.ggHat_B = [[float(c)] for c in gg]
    gyro.u_s_max = _limit(device.max_wheel_torque)
    gyro.u_s_min = -1.0
    gyro.u_s_f = 0.0
    gyro.wheelLinearFrictionRatio = -1.0
    gyro.u_g_max = _limit(device.max_gimbal_torque)
    gyro.u_g_min = -1.0
    gyro.u_g_f = 0.0
    gyro.gimbalLinearFrictionRatio = -1.0
    gyro.Omega = device.wheel_speed_rpm * macros.RPM
    gyro.Omega_max = device.max_wheel_speed_rpm * macros.RPM
    gyro.gamma = float(np.radians(device.gimbal_angle_deg))
    gyro.gammaDot = 0.0
    gyro.gammaDot_max = -1.0
    gyro.IW1, gyro.IW2, gyro.IW3 = device.wheel_inertia
    gyro.IG1, gyro.IG2, gyro.IG3 = device.gimbal_inertia
    gyro.U_s = 0.0
    gyro.U_d = 0.0
    gyro.l = 0.0
    gyro.L = 0.0
    gyro.rGcG_G = [[0.0], [0.0], [0.0]]
    gyro.massW = device.wheel_mass
    gyro.massG = device.gimbal_mass
    gyro.VSCMGModel = 0
    apply_params(gyro, device.params, f"cmg {device.name or 'device'!r}")
    return gyro


def _limit(value: float | None) -> float:
    """Return a gyro motor limit; Basilisk reads a negative one as unlimited."""
    return -1.0 if value is None else value


@effector_builder("mtb")
def build_mtb(ctx: SimContext, bundle: SpacecraftBundle, cfg: MtbConfig) -> None:
    """Attach a magnetic torque-bar effector with its array configuration.

    Raises:
        BuildError: No magnetic field model is configured for the vehicle.
    """
    field_msg = ctx.env_msgs.get((bundle.config.name, MAGNETIC_FIELD))
    if field_msg is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: an mtb effector needs an "
            "[environment.magnetic_field] model to generate torque against"
        )
    payload = messaging.MTBArrayConfigMsgPayload()
    payload.numMTB = len(cfg.bars)
    # component-major storage: axis components of every bar, x-row first
    payload.GtMatrix_B = [
        float(bar.direction_B[component]) for component in range(3) for bar in cfg.bars
    ]
    payload.maxMtbDipoles = [bar.max_dipole for bar in cfg.bars]
    params_msg = messaging.MTBArrayConfigMsg().write(payload)

    effector = MtbEffector.MtbEffector()
    effector.ModelTag = f"{bundle.config.name}_mtbEff"
    bundle.sc.addDynamicEffector(effector)
    effector.magInMsg.subscribeTo(field_msg)
    effector.mtbParamsInMsg.subscribeTo(params_msg)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)
    bundle.mtb = MtbBundle(effector=effector, params_msg=params_msg)
