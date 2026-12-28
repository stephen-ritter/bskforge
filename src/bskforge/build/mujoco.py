#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""MuJoCo scenes: ``[[mujoco]]`` on Basilisk's ``MJScene``.

Actuators must exist before ``InitializeSimulation`` and joint states can be set
only after the scene's reset, so ``_InitialState`` sets them from its own reset,
which runs after the scene's. Models in the scene's dynamics task run on every
integrator stage and must depend only on time, inputs and state.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    attTrackingError,
    inertial3D,
    mrpFeedback,
    orbElemOffset,
    rwMotorTorque,
)
from Basilisk.simulation import (
    MJCmdForceInertialToForceAtSite,
    MJIgbmAtmDensity,
    MJJointPIDController,
    MJJointReactionForces,
    MJLinearTimeInvariantSystem,
    MJStochasticAtmDensity,
    MJStochasticDragCoeff,
    MJSystemCoM,
    MJSystemMassMatrix,
    arrayMotorTorqueToSingleActuators,
    cannonballDrag,
    cmdTorqueBodyToTorqueAtSite,
    mujoco,
    orbElemConvert,
    saturationSingleActuator,
    scalarJointStatesToRWSpeed,
    simpleNav,
    svIntegrators,
    twoHingeDamper,
)
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import FSW_TASK, SimContext
from bskforge.build.environment import atmosphere_msg
from bskforge.build.mujoco_arms import build_joint_array, build_thruster_arms
from bskforge.build.mujoco_model import joint_handle, lookup
from bskforge.build.spacecraft import orbit_state
from bskforge.errors import BuildError
from bskforge.schema.mujoco import ActuatorLag, MujocoJointProfile, MujocoScene

#: The initial state follows the scene in the dynamics task, so it resets after it.
INITIAL_STATE_PRIORITY = -100
#: Equality switches run ahead of the scene's step.
SWITCH_PRIORITY = 100
#: Within the scene's dynamics task: ephemerides, profiles, then controllers.
SPICE_PRIORITY = 75
#: Saturation bound standing for no bound on that side.
UNBOUNDED = 1e300
PROFILE_PRIORITY = 50
CONTROL_PRIORITY = 25
LAG_PRIORITY = 20


def build_mujoco(ctx: SimContext) -> None:
    """Build every ``[[mujoco]]`` scene."""
    for cfg in ctx.config.mujoco:
        _build_scene(ctx, cfg)


def _build_scene(ctx: SimContext, cfg: MujocoScene) -> None:
    path = _model_path(ctx, cfg.model)
    try:
        scene = mujoco.MJScene.fromFile(str(path))
    except Exception as exc:
        raise BuildError(f"mujoco {cfg.name!r}: cannot load {path}: {exc}") from exc
    scene.ModelTag = cfg.name
    scene.extraEoMCall = True
    scene.setIntegrator(_integrator(scene, cfg))
    ctx.mujoco_scenes[cfg.name] = scene
    ctx.add_dyn(scene)
    ctx.register_tag(cfg.name, scene)
    ctx.hold(scene)

    def keep(model: Any, priority: int | None = None) -> Any:
        """Add ``model`` to the scene's dynamics task and keep it alive."""
        if priority is None:
            scene.AddModelToDynamicsTask(model)
        else:
            scene.AddModelToDynamicsTask(model, priority)
        ctx.hold(model)
        return model

    _gravity(ctx, cfg, scene, keep)
    for actuator in cfg.actuators:
        source = keep(_interpolator(actuator.points, single=True), PROFILE_PRIORITY)
        out = source.interpolatedOutMsg
        if actuator.min is not None or actuator.max is not None:
            limit = saturationSingleActuator.SaturationSingleActuator()
            limit.setMinInput(-UNBOUNDED if actuator.min is None else actuator.min)
            limit.setMaxInput(UNBOUNDED if actuator.max is None else actuator.max)
            limit.setSaturationEnabled(True)
            limit.actuatorInMsg.subscribeTo(out)
            keep(limit, CONTROL_PRIORITY)
            out = limit.actuatorOutMsg
        if actuator.lag is not None:
            lag = _lag(MJLinearTimeInvariantSystem.SingleActuatorLTI(), actuator.lag)
            lag.ModelTag = f"{cfg.name}_{actuator.name}_lag"
            lag.inMsg.subscribeTo(out)
            keep(lag, LAG_PRIORITY)
            out = lag.outMsg
        lookup(
            cfg, "actuator", actuator.name, scene.getSingleActuator
        ).actuatorInMsg.subscribeTo(out)
        ctx.add_scenario_recorder(f"{cfg.name}.{actuator.name}", out)
    for profile in cfg.joint_profiles:
        _drive_joint(cfg, scene, profile, keep)
    for drag in cfg.drag:
        _drag(ctx, cfg, scene, drag, keep)
    for damper in cfg.dampers:
        model = twoHingeDamper.TwoHingeDamper()
        model.ModelTag = f"{cfg.name}_damper_{damper.phi_joint}"
        model.dampingCoeff = damper.damping
        model.applyTo(
            joint_handle(cfg, scene, damper.phi_body, damper.phi_joint),
            joint_handle(cfg, scene, damper.theta_body, damper.theta_joint),
        )
        keep(model)
    for joint in cfg.joints:
        if joint.stream:
            handle = joint_handle(cfg, scene, joint.body, joint.name)
            ctx.add_scenario_recorder(f"{cfg.name}.{joint.name}", handle.stateOutMsg)
    for site in cfg.sites:
        handle = lookup(cfg, "site", site, scene.getSite)
        ctx.add_scenario_recorder(f"{cfg.name}.{site}", handle.stateOutMsg)
    com = MJSystemCoM.MJSystemCoM()
    com.ModelTag = f"{cfg.name}_com"
    com.scene = scene
    ctx.add_dyn(com, priority=-2)
    ctx.hold(com)
    ctx.add_scenario_recorder(f"{cfg.name}.com", com.comStatesOutMsg)
    system = _SystemModels(ctx, cfg, scene)
    if cfg.mass_matrix:
        ctx.add_scenario_recorder(
            f"{cfg.name}.mass_matrix", system.mass_matrix().massMatrixOutMsg
        )
    if cfg.reaction_forces:
        ctx.add_scenario_recorder(
            f"{cfg.name}.reaction_forces", system.reactions().reactionForcesOutMsg
        )

    if cfg.attitude_control is not None:
        _attitude_control(ctx, cfg, scene)
    for control in cfg.orbit_control:
        _orbit_control(ctx, cfg, scene, control, keep)
    if cfg.joint_array is not None:
        build_joint_array(ctx, cfg, scene, system)
    if cfg.thruster_arms is not None:
        build_thruster_arms(ctx, cfg, scene, system)

    initial = _InitialState(ctx, cfg, scene)
    initial.ModelTag = f"{cfg.name}_initial_state"
    ctx.add_dyn(initial, priority=INITIAL_STATE_PRIORITY)
    ctx.hold(initial)
    if cfg.equalities:
        switches = _EqualitySwitches(cfg, scene)
        switches.ModelTag = f"{cfg.name}_equalities"
        ctx.add_dyn(switches, priority=SWITCH_PRIORITY)
        ctx.hold(switches)


class _SystemModels:
    """The scene's mass matrix and joint reaction forces, each built once."""

    def __init__(self, ctx: SimContext, cfg: MujocoScene, scene: Any) -> None:
        self.ctx, self.cfg, self.scene = ctx, cfg, scene
        self.built: dict[str, Any] = {}

    def _model(self, name: str, factory: Any) -> Any:
        if name not in self.built:
            model = factory()
            model.ModelTag = f"{self.cfg.name}_{name}"
            model.scene = self.scene
            self.ctx.add_dyn(model, priority=-2)
            self.ctx.hold(model)
            self.built[name] = model
        return self.built[name]

    def mass_matrix(self) -> Any:
        """``MJSystemMassMatrix`` of the scene."""
        return self._model("mass_matrix", MJSystemMassMatrix.MJSystemMassMatrix)

    def reactions(self) -> Any:
        """``MJJointReactionForces`` of the scene."""
        return self._model("reactions", MJJointReactionForces.MJJointReactionForces)


def _lag(model: Any, lag: ActuatorLag, channels: int = 1) -> Any:
    """Configure an LTI model as the second-order ``lag`` on each channel."""
    if channels == 1:
        model.configureSecondOrder(lag.natural_frequency, lag.damping, lag.gain)
    else:
        model.configureSecondOrder(
            *(
                np.full(channels, v)
                for v in (lag.natural_frequency, lag.damping, lag.gain)
            )
        )
    return model


def _model_path(ctx: SimContext, model: str) -> Path:
    path = Path(model)
    if not path.is_absolute() and ctx.config.source_path is not None:
        path = Path(ctx.config.source_path).parent / path
    return path


def _integrator(scene: Any, cfg: MujocoScene) -> Any:
    if cfg.integrator == "rk4":
        return svIntegrators.svIntegratorRK4(scene)
    if cfg.integrator == "sosra":
        return svIntegrators.svStochasticIntegratorSOSRA(scene)
    if cfg.integrator == "sriw1":
        return svIntegrators.svStochasticIntegratorSRIW1(scene)
    integrator = svIntegrators.svIntegratorRKF45(scene)
    integrator.setAbsoluteTolerance(cfg.tolerance)
    integrator.setRelativeTolerance(cfg.tolerance)
    return integrator


def _gravity(ctx: SimContext, cfg: MujocoScene, scene: Any, keep: Any) -> None:
    """Pull every body with every gravity body of the scenario.

    SPICE also runs in the scene's dynamics task, so the bodies' positions follow
    each integrator stage.
    """
    spice = getattr(ctx, "spice", None)
    if spice is not None:
        scene.AddModelToDynamicsTask(spice, SPICE_PRIORITY)
    ctx.hold(ctx.grav_factory.addBodiesTo(scene))


def _interpolator(points: list[tuple[float, float]], single: bool) -> Any:
    """A first-order interpolator through ``points``, held past the ends."""
    kind = (
        mujoco.SingleActuatorInterpolator
        if single
        else mujoco.ScalarJointStateInterpolator
    )
    data = [[macros.sec2nano(t), value] for t, value in points]
    if len(data) == 1:
        data.append([data[0][0] + macros.sec2nano(1.0), data[0][1]])
    model = kind()
    model.setDataPoints(np.array(data, dtype=float), 1)
    return model


def _drive_joint(
    cfg: MujocoScene, scene: Any, profile: MujocoJointProfile, keep: Any
) -> None:
    joint = joint_handle(cfg, scene, profile.body, profile.joint)
    position = keep(_interpolator(profile.points, single=False), PROFILE_PRIORITY)
    if profile.control == "prescribed":
        joint.constrainedStateInMsg.subscribeTo(position.interpolatedOutMsg)
        return
    times = np.array([t for t, _ in profile.points])
    angles = np.array([q for _, q in profile.points])
    rates = np.append(np.diff(angles) / np.diff(times), 0.0)
    velocity = keep(
        _interpolator(
            list(zip(times.tolist(), rates.tolist(), strict=True)), single=False
        ),
        PROFILE_PRIORITY,
    )
    pid = MJJointPIDController.JointPIDController()
    pid.ModelTag = f"{cfg.name}_{profile.joint}_pid"
    pid.setProportionalGain(profile.kp)
    pid.setDerivativeGain(profile.kd)
    pid.setIntegralGain(profile.ki)
    pid.desiredPosInMsg.subscribeTo(position.interpolatedOutMsg)
    pid.desiredVelInMsg.subscribeTo(velocity.interpolatedOutMsg)
    pid.measuredPosInMsg.subscribeTo(joint.stateOutMsg)
    pid.measuredVelInMsg.subscribeTo(joint.stateDotOutMsg)
    motor = scene.addJointSingleActuator(f"{profile.joint}_motor", joint)
    motor.actuatorInMsg.subscribeTo(pid.outputOutMsg)
    keep(pid, CONTROL_PRIORITY)


def _drag(ctx: SimContext, cfg: MujocoScene, scene: Any, drag: Any, keep: Any) -> None:
    body = lookup(cfg, "body", drag.body, scene.getBody)
    assert ctx.config.environment is not None
    assert ctx.config.environment.atmosphere is not None
    centre = body.getCenterOfMass()
    density = atmosphere_msg(ctx, ctx.config.environment.atmosphere, centre.stateOutMsg)
    tag = f"{cfg.name}_{drag.body}"
    if drag.density_noise is not None:
        if drag.density_noise == "igbm":
            noise = MJIgbmAtmDensity.IgbmAtmDensity()
            noise.setMean(1.0)
        else:
            noise = MJStochasticAtmDensity.StochasticAtmDensity()
        noise.ModelTag = f"{tag}_density_noise"
        noise.setStationaryStd(drag.density_sigma)
        noise.setTimeConstant(drag.density_time_constant_s)
        noise.atmoDensInMsg.subscribeTo(density)
        density = _stochastic(scene, noise, keep).atmoDensOutMsg
    ctx.add_scenario_recorder(f"{cfg.name}.{drag.body}_density", density)
    geometry = messaging.DragGeometryMsgPayload()
    geometry.dragCoeff = drag.drag_coeff
    geometry.projectedArea = drag.area
    geometry.r_CP_S = [0.0, 0.0, 0.0]
    geometry_msg = messaging.DragGeometryMsg().write(geometry)
    ctx.hold(geometry_msg)
    geometry_out = geometry_msg
    if drag.drag_coeff_sigma is not None:
        coeff = MJStochasticDragCoeff.StochasticDragCoeff()
        coeff.ModelTag = f"{tag}_drag_coeff_noise"
        coeff.setStationaryStd(drag.drag_coeff_sigma)
        coeff.setTimeConstant(drag.drag_coeff_time_constant_s)
        coeff.dragGeomInMsg.subscribeTo(geometry_msg)
        geometry_out = _stochastic(scene, coeff, keep).dragGeomOutMsg
    model = cannonballDrag.CannonballDrag()
    model.ModelTag = f"{tag}_drag"
    model.dragGeometryInMsg.subscribeTo(geometry_out)
    model.atmoDensInMsg.subscribeTo(density)
    model.applyTo(centre)
    keep(model)
    ctx.add_scenario_recorder(f"{cfg.name}.{drag.body}_drag", model.forceOutMsg)


def _stochastic(scene: Any, noise: Any, keep: Any) -> Any:
    """A noise model in both the drift and the diffusion dynamics tasks."""
    keep(noise)
    scene.AddModelToDiffusionDynamicsTask(noise)
    return noise


def _attitude_control(ctx: SimContext, cfg: MujocoScene, scene: Any) -> None:
    """Flight software that holds a body's attitude, with wheels or at a site."""
    control = cfg.attitude_control
    assert control is not None
    tag = f"{cfg.name}_{control.body}"
    body = lookup(cfg, "body", control.body, scene.getBody)
    joints = [joint_handle(cfg, scene, w.body, w.joint) for w in control.wheels]
    motors = [
        scene.addJointSingleActuator(f"{w.joint}_motor", joint)
        for w, joint in zip(control.wheels, joints, strict=True)
    ]

    def fsw(model: Any, name: str) -> Any:
        model.ModelTag = f"{tag}_{name}"
        ctx.add_fsw(model)
        ctx.register_tag(model.ModelTag, model)
        ctx.hold(model)
        return model

    nav = fsw(simpleNav.SimpleNav(), "nav")
    nav.scStateInMsg.subscribeTo(body.getCenterOfMass().stateOutMsg)
    reference = fsw(inertial3D.inertial3D(), "inertial3D")
    reference.sigma_R0N = list(control.sigma_R0N)
    error = fsw(attTrackingError.attTrackingError(), "attTrackingError")
    error.attNavInMsg.subscribeTo(nav.attOutMsg)
    error.attRefInMsg.subscribeTo(reference.attRefOutMsg)
    ctx.add_scenario_recorder(
        f"{cfg.name}.attitude_error", error.attGuidOutMsg, task=FSW_TASK
    )

    vehicle = messaging.VehicleConfigMsgPayload()
    vehicle.ISCPntB_B = np.diag(control.inertia).ravel().tolist()
    vehicle_msg = messaging.VehicleConfigMsg().write(vehicle)
    ctx.hold(vehicle_msg)
    feedback = fsw(mrpFeedback.mrpFeedback(), "mrpFeedback")
    feedback.K, feedback.P, feedback.Ki = control.k, control.p, control.ki
    feedback.integralLimit = 0.0
    feedback.guidInMsg.subscribeTo(error.attGuidOutMsg)
    feedback.vehConfigInMsg.subscribeTo(vehicle_msg)
    if control.site is not None:
        site = lookup(cfg, "site", control.site, scene.getSite)
        torque = fsw(
            cmdTorqueBodyToTorqueAtSite.CmdTorqueBodyToTorqueAtSite(), "siteTorque"
        )
        torque.dcm_SB = rbk.MRP2C(np.asarray(control.sigma_SB, dtype=float))
        torque.cmdTorqueInMsg.subscribeTo(feedback.cmdTorqueOutMsg)
        actuator = scene.addTorqueActuator(f"{control.site}_torque", site)
        actuator.torqueInMsg.subscribeTo(torque.torqueOutMsg)
        ctx.add_scenario_recorder(
            f"{cfg.name}.{control.site}_torque", torque.torqueOutMsg, task=FSW_TASK
        )
        return

    wheels = messaging.RWArrayConfigMsgPayload()
    wheels.numRW = len(control.wheels)
    axes = [
        np.asarray(w.axis_B, float) / np.linalg.norm(w.axis_B) for w in control.wheels
    ]
    wheels.GsMatrix_B = np.concatenate(axes).tolist()
    wheels.JsList = [w.js for w in control.wheels]
    wheels.uMax = [w.max_torque for w in control.wheels]
    wheels_msg = messaging.RWArrayConfigMsg().write(wheels)
    ctx.hold(wheels_msg)

    speeds = fsw(scalarJointStatesToRWSpeed.ScalarJointStatesToRWSpeed(), "rwSpeeds")
    speeds.setNumJoints(len(joints))
    for index, joint in enumerate(joints):
        speeds.jointStateInMsgs[index].subscribeTo(joint.stateDotOutMsg)
    feedback.rwParamsInMsg.subscribeTo(wheels_msg)
    feedback.rwSpeedsInMsg.subscribeTo(speeds.rwSpeedOutMsg)
    allocation = fsw(rwMotorTorque.rwMotorTorque(), "rwMotorTorque")
    allocation.rwParamsInMsg.subscribeTo(wheels_msg)
    allocation.vehControlInMsg.subscribeTo(feedback.cmdTorqueOutMsg)
    allocation.controlAxes_B = np.eye(3).ravel().tolist()
    split = fsw(
        arrayMotorTorqueToSingleActuators.ArrayMotorTorqueToSingleActuators(), "split"
    )
    split.setNumActuators(len(joints))
    split.torqueInMsg.subscribeTo(allocation.rwMotorTorqueOutMsg)
    for index, (wheel, motor) in enumerate(zip(control.wheels, motors, strict=True)):
        limit = fsw(
            saturationSingleActuator.SaturationSingleActuator(), f"{wheel.joint}_limit"
        )
        limit.setMinInput(-wheel.max_torque)
        limit.setMaxInput(wheel.max_torque)
        limit.setSaturationEnabled(True)
        limit.actuatorInMsg.subscribeTo(split.actuatorOutMsgs[index])
        motor.actuatorInMsg.subscribeTo(limit.actuatorOutMsg)
        ctx.add_scenario_recorder(
            f"{cfg.name}.{wheel.joint}_torque", limit.actuatorOutMsg, task=FSW_TASK
        )


def _orbit_control(
    ctx: SimContext, cfg: MujocoScene, scene: Any, control: Any, keep: Any
) -> None:
    """Orbit-element feedback from the body's elements to a force on it.

    Each model reads the one before it, so all run at one priority in build order.
    """
    tag = f"{cfg.name}_{control.body}"
    centre = lookup(cfg, "body", control.body, scene.getBody).getCenterOfMass()

    def elements_of(site: Any, name: str) -> Any:
        convert = orbElemConvert.OrbElemConvert()
        convert.ModelTag = f"{cfg.name}_{name}_elements"
        convert.mu = ctx.central_mu
        convert.scStateInMsg.subscribeTo(site.stateOutMsg)
        keep(convert)
        return convert.elemOutMsg

    current = elements_of(centre, control.body)
    ctx.add_scenario_recorder(f"{cfg.name}.{control.body}_elements", current)
    if control.relative_to is None:
        target = control.target
        target_msg = _elements_msg(
            ctx,
            (target.a, target.e, target.i, target.raan, target.omega),
            target.trueAnomaly,
        )
    else:
        main = lookup(cfg, "body", control.relative_to, scene.getBody)
        offsets = control.offsets
        shift = orbElemOffset.OrbElemOffset()
        shift.ModelTag = f"{tag}_target"
        shift.useMeanAnomalyOffset = control.mean_anomaly_offset
        shift.mainElementsInMsg.subscribeTo(
            elements_of(main.getCenterOfMass(), control.relative_to)
        )
        shift.offsetElementsInMsg.subscribeTo(
            _elements_msg(
                ctx,
                (offsets.a, offsets.e, offsets.i, offsets.raan, offsets.omega),
                offsets.anomaly,
            )
        )
        keep(shift)
        target_msg = shift.elementsOutMsg
    feedback = MJLinearTimeInvariantSystem.OrbitalElementControl()
    feedback.ModelTag = f"{tag}_orbit_control"
    feedback.mu = ctx.central_mu
    feedback.setProportionalGain(np.diag(control.kp))
    if any(control.ki):
        feedback.setIntegralGain(np.diag(control.ki))
    feedback.targetOEInMsg.subscribeTo(target_msg)
    feedback.currentOEInMsg.subscribeTo(current)
    keep(feedback)
    to_site = MJCmdForceInertialToForceAtSite.CmdForceInertialToForceAtSite()
    to_site.ModelTag = f"{tag}_force_at_site"
    to_site.siteFrameStateInMsg.subscribeTo(centre.stateOutMsg)
    to_site.cmdForceInertialInMsg.subscribeTo(feedback.forceOutMsg)
    keep(to_site)
    force = to_site.forceOutMsg
    if control.lag is not None:
        lag = _lag(MJLinearTimeInvariantSystem.ForceAtSiteLTI(), control.lag, 3)
        lag.ModelTag = f"{tag}_force_lag"
        lag.inMsg.subscribeTo(force)
        keep(lag)
        force = lag.outMsg
    actuator = scene.addForceActuator(f"{control.body}_orbit_control", centre)
    actuator.forceInMsg.subscribeTo(force)
    ctx.add_scenario_recorder(f"{cfg.name}.{control.body}_applied_force", force)
    ctx.add_scenario_recorder(
        f"{cfg.name}.{control.body}_control_force", feedback.forceOutMsg
    )


def _elements_msg(
    ctx: SimContext, shape: tuple[float, float, float, float, float], anomaly: float
) -> Any:
    """A ``ClassicElementsMsg`` of a, e and angles in degrees."""
    a, e, i, raan, omega = shape
    payload = messaging.ClassicElementsMsgPayload()
    payload.a, payload.e = a, e
    payload.i, payload.Omega = np.radians(i), np.radians(raan)
    payload.omega, payload.f = np.radians(omega), np.radians(anomaly)
    msg = messaging.ClassicElementsMsg().write(payload)
    ctx.hold(msg)
    return msg


class _InitialState(sysModel.SysModel):
    """Set the configured body and joint states when the scene resets."""

    def __init__(self, ctx: SimContext, cfg: MujocoScene, scene: Any) -> None:
        super().__init__()
        self.bodies = [
            (
                lookup(cfg, "body", b.name, scene.getBody),
                *orbit_state(ctx, b.orbit),
                list(b.sigma_BN),
                list(b.omega_BN_B),
            )
            for b in cfg.bodies
        ]
        for body, *_ in self.bodies:
            if not body.isFree():
                raise BuildError(
                    f"mujoco {cfg.name!r}: an orbit sets a free body; this one "
                    "is jointed to another"
                )
        self.joints = [
            (joint_handle(cfg, scene, j.body, j.name), j.position, j.velocity)
            for j in cfg.joints
        ]

    def Reset(self, CurrentSimNanos: int) -> None:
        for body, r_N, v_N, sigma, omega in self.bodies:
            body.setPosition(r_N)
            body.setVelocity(v_N)
            body.setAttitude(sigma)
            body.setAttitudeRate(omega)
        for joint, position, velocity in self.joints:
            joint.setPosition(position)
            joint.setVelocity(velocity)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        pass


class _EqualitySwitches(sysModel.SysModel):
    """Switch the model's equality constraints at their configured times.

    The first step sets the initial states; the scene refuses them before its reset.
    """

    def __init__(self, cfg: MujocoScene, scene: Any) -> None:
        super().__init__()
        self.plan = [
            (
                lookup(cfg, "equality", e.name, scene.getEquality),
                e.active,
                sorted((macros.sec2nano(t), on) for t, on in e.switches),
            )
            for e in cfg.equalities
        ]

    def UpdateState(self, CurrentSimNanos: int) -> None:
        for equality, active, switches in self.plan:
            state = active
            for at, on in switches:
                if at <= CurrentSimNanos:
                    state = on
            equality.setActive(state)
