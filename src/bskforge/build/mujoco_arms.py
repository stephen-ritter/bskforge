#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Hinge arrays and thruster arms of a MuJoCo scene.

``hingedJointArrayMotor``, ``jointMotionCompensator`` and
``thrJointCompensation`` read the scene's mass matrix and joint reaction forces,
take every hinge of the model in model order, and need every kinematic tree to
be a free body carrying hinges only.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    attTrackingError,
    hingedJointArrayMotor,
    inertial3D,
    inertialCartFeedback,
    jointMotionCompensator,
    jointThrAllocation,
    mrpFeedback,
    thrFiringRound,
    thrJointCompensation,
)
from Basilisk.simulation import (
    jointArrayRefProfiler,
    simpleNav,
    thrOnTimeToForce,
)
from Basilisk.utilities import macros

from bskforge.build.context import FSW_PROCESS, FSW_TASK, SimContext
from bskforge.build.mujoco_model import joint_handle, lookup
from bskforge.errors import BuildError
from bskforge.schema.mujoco import (
    ArrayJoint,
    JointReference,
    MujocoJointArray,
    MujocoScene,
    MujocoThrusterArms,
)

#: FSW tasks of thruster arms run ahead of the FSW task, in this order.
OUTER_TASK_PRIORITY = 100
SEQUENCE_TASK_PRIORITY = 99
MOTION_TASK_PRIORITY = 98
FIRING_TASK_PRIORITY = 97
PROFILE_KINDS = {
    "linear": "linear",
    "cubic": "cubic",
    "quintic": "quintic",
    "low_pass": "lowPass",
}


def build_joint_array(
    ctx: SimContext, cfg: MujocoScene, scene: Any, system: Any
) -> None:
    """Move every hinge to timed targets: ``[mujoco.joint_array]``."""
    array = cfg.joint_array
    assert array is not None
    trees = _check_trees(cfg, scene, array.joints)
    joints = [joint_handle(cfg, scene, j.body, j.joint) for j in array.joints]
    tag = f"{cfg.name}_joint_array"

    def fsw(model: Any, name: str) -> Any:
        model.ModelTag = f"{tag}_{name}"
        ctx.add_fsw(model)
        ctx.register_tag(model.ModelTag, model)
        ctx.hold(model)
        return model

    initial = {(j.body, j.name): j.position for j in cfg.joints}
    targets = fsw(
        _JointTargets(
            [initial.get((j.body, j.joint), 0.0) for j in array.joints],
            [(m.at, m.angles) for m in array.moves],
        ),
        "targets",
    )
    reference = _reference(
        ctx, array.reference, joints, targets.targetsOutMsg, lambda m: fsw(m, "ref")
    )
    ctx.add_scenario_recorder(f"{cfg.name}.joint_reference", reference, task=FSW_TASK)
    motor = fsw(_motor(system, joints, array, reference), "motor")
    for index, (spec, handle) in enumerate(zip(array.joints, joints, strict=True)):
        torque = motor.motorTorquesOutMsgs[index]
        _joint_actuator(cfg, scene, spec, handle).actuatorInMsg.subscribeTo(torque)
        ctx.add_scenario_recorder(
            f"{cfg.name}.{spec.joint}_torque", torque, task=FSW_TASK
        )
    if not array.hub_torques:
        return
    for hub in array.hub_torques:
        if hub.body not in trees:
            raise BuildError(
                f"mujoco {cfg.name!r}: hub_torques body {hub.body!r} is not a free body"
            )
    compensator = fsw(
        _compensator(
            system,
            len(trees),
            [motor.motorTorquesOutMsgs[i] for i in range(len(joints))],
            array.hub_max_torque,
        ),
        "compensator",
    )
    for hub in array.hub_torques:
        tree = trees.index(hub.body)
        for axis, name in enumerate(hub.actuators):
            torque = compensator.hubTorqueOutMsgs[3 * tree + axis]
            actuator = lookup(cfg, "actuator", name, scene.getSingleActuator)
            actuator.actuatorInMsg.subscribeTo(torque)
            ctx.add_scenario_recorder(f"{cfg.name}.{name}", torque, task=FSW_TASK)


def build_thruster_arms(
    ctx: SimContext, cfg: MujocoScene, scene: Any, system: Any
) -> None:
    """Station keeping with thrusters on arms: ``[mujoco.thruster_arms]``."""
    arms = cfg.thruster_arms
    assert arms is not None
    try:
        import scipy  # noqa: F401
    except ImportError as exc:
        raise BuildError(
            f"mujoco {cfg.name!r}: thruster_arms allocates with SciPy; install "
            "bskforge[arms]"
        ) from exc
    trees = _check_trees(cfg, scene, arms.joints)
    hub = lookup(cfg, "body", arms.hub, scene.getBody)
    if arms.hub not in trees:
        raise BuildError(f"mujoco {cfg.name!r}: hub {arms.hub!r} is not a free body")
    if arms.relative_to == arms.hub or arms.relative_to not in trees:
        raise BuildError(
            f"mujoco {cfg.name!r}: relative_to {arms.relative_to!r} must be "
            "another free body of the model"
        )
    chief = lookup(cfg, "body", arms.relative_to, scene.getBody)
    joints = [joint_handle(cfg, scene, j.body, j.joint) for j in arms.joints]
    tag = f"{cfg.name}_arms"
    fsw_ns = macros.sec2nano(ctx.config.simulation.dt.fsw)
    period_ns = macros.sec2nano(arms.period_s)
    if period_ns < fsw_ns or period_ns % fsw_ns:
        raise BuildError(
            f"mujoco {cfg.name!r}: thruster_arms period_s {arms.period_s} must be "
            f"a whole number of FSW steps ({ctx.config.simulation.dt.fsw} s)"
        )
    process = ctx.processes[FSW_PROCESS]
    tasks: dict[str, str] = {}
    for kind, period, priority in (
        ("outer", period_ns, OUTER_TASK_PRIORITY),
        ("sequence", fsw_ns, SEQUENCE_TASK_PRIORITY),
        ("motion", fsw_ns, MOTION_TASK_PRIORITY),
        ("firing", fsw_ns, FIRING_TASK_PRIORITY),
    ):
        name = f"{tag}_{kind}"
        process.addTask(ctx.sim.CreateNewTask(name, period), priority)
        ctx.register_task(name)
        tasks[kind] = name

    def add(kind: str, model: Any, name: str) -> Any:
        model.ModelTag = f"{tag}_{name}"
        ctx.add_to_task(tasks[kind], model)
        ctx.register_tag(model.ModelTag, model)
        ctx.hold(model)
        return model

    def record(name: str, msg: Any) -> None:
        ctx.add_scenario_recorder(f"{cfg.name}.{name}", msg, task=FSW_TASK)

    # Every actuator reads a gateway that the motion or firing models write.
    joint_gates = [_gateway(ctx) for _ in joints]
    thrust_gates = [_gateway(ctx) for _ in arms.arms]
    hub_gates = [_gateway(ctx) for _ in range(3)]
    on_times = messaging.THRArrayOnTimeCmdMsg()
    on_times.write(messaging.THRArrayOnTimeCmdMsgPayload())  # ty: ignore
    ctx.hold(on_times)
    for spec, handle, gate in zip(arms.joints, joints, joint_gates, strict=True):
        actuator = _joint_actuator(cfg, scene, spec, handle)
        actuator.actuatorInMsg.subscribeTo(gate)
        record(spec.actuator or f"{spec.joint}_motor", gate)
    for arm, gate in zip(arms.arms, thrust_gates, strict=True):
        name = arm.thruster.actuator
        lookup(
            cfg, "actuator", name, scene.getSingleActuator
        ).actuatorInMsg.subscribeTo(gate)
        record(name, gate)
    for name, gate in zip(arms.hub_torques, hub_gates, strict=True):
        lookup(
            cfg, "actuator", name, scene.getSingleActuator
        ).actuatorInMsg.subscribeTo(gate)
        record(name, gate)

    bodies = [arms.hub, *dict.fromkeys(j.body for j in arms.joints)]
    vehicle = add(
        "outer",
        _VehicleState(hub, [lookup(cfg, "body", b, scene.getBody) for b in bodies]),
        "vehicle",
    )
    record("arms_vehicle", vehicle.stateOutMsg)
    nav = add("outer", simpleNav.SimpleNav(), "nav")
    nav.scStateInMsg.subscribeTo(vehicle.stateOutMsg)
    attitude = add("outer", inertial3D.inertial3D(), "inertial3D")
    attitude.sigma_R0N = list(arms.sigma_R0N)
    error = add("outer", attTrackingError.attTrackingError(), "attTrackingError")
    error.attNavInMsg.subscribeTo(nav.attOutMsg)
    error.attRefInMsg.subscribeTo(attitude.attRefOutMsg)
    record("arms_attitude_error", error.attGuidOutMsg)

    config = messaging.VehicleConfigMsgPayload()  # ty: ignore
    config.massSC = arms.hub_mass + sum(m.mass for a in arms.arms for m in a.masses)
    config.ISCPntB_B = np.diag(arms.inertia).ravel().tolist()
    config_msg = messaging.VehicleConfigMsg().write(config)
    arm_config = messaging.THRArmConfigMsg().write(_arm_config(arms))
    ctx.hold(config, config_msg, arm_config)

    torque = add("outer", mrpFeedback.mrpFeedback(), "mrpFeedback")
    torque.K, torque.P, torque.Ki = arms.k_attitude, arms.p_attitude, arms.ki_attitude
    torque.guidInMsg.subscribeTo(error.attGuidOutMsg)
    torque.vehConfigInMsg.subscribeTo(config_msg)
    point = add(
        "outer",
        _ReferencePoint(chief, list(arms.offset_N), ctx.central_mu),
        "reference",
    )
    force = add(
        "outer", inertialCartFeedback.InertialCartFeedback(), "inertialCartFeedback"
    )
    force.deputyNavInMsg.subscribeTo(nav.transOutMsg)
    force.deputyRefInMsg.subscribeTo(point.refOutMsg)
    force.deputyVehicleConfigInMsg.subscribeTo(config_msg)
    force.setMu(ctx.central_mu)
    force.setK(np.diag([arms.k_position] * 3).ravel().tolist())
    force.setP(np.diag([arms.p_position] * 3).ravel().tolist())
    record("arms_force_command", force.forceOutMsg)

    forces = [arm.thruster.force for arm in arms.arms]
    allocation = add(
        "outer", jointThrAllocation.JointThrAllocation(), "jointThrAllocation"
    )
    allocation.armConfigInMsg.subscribeTo(arm_config)
    allocation.hubStatesInMsg.subscribeTo(hub.getOrigin().stateOutMsg)
    allocation.transForceInMsg.subscribeTo(force.forceOutMsg)
    allocation.rotTorqueInMsg.subscribeTo(torque.cmdTorqueOutMsg)
    allocation.setWc(arms.control_weight)
    allocation.setWf(arms.thrust_weight)
    allocation.setThrForceMax(forces)
    if arms.motion_weight is not None:
        allocation.setWtheta(arms.motion_weight)
        for index, handle in enumerate(joints):
            allocation.addHingedJoint()
            allocation.jointStatesInMsgs[index].subscribeTo(handle.stateOutMsg)
    record("arms_joint_targets", allocation.desJointAnglesOutMsg)
    rounding = add("outer", thrFiringRound.ThrFiringRound(), "thrFiringRound")
    rounding.thrForceInMsg.subscribeTo(allocation.thrForceOutMsg)
    rounding.setControlPeriodSec(arms.period_s)
    rounding.setOnTimeResolutionSec(ctx.config.simulation.dt.fsw)
    rounding.setNumThrusters(len(forces))
    rounding.setThrForceMax(forces)
    if arms.min_fire_time_s is not None:
        rounding.setThrMinFireTime(arms.min_fire_time_s)
    record("arms_on_times", rounding.thrOnTimeOutMsg)

    reference = _reference(
        ctx,
        arms.reference,
        joints,
        allocation.desJointAnglesOutMsg,
        lambda m: add("motion", m, "ref"),
    )
    motor = add("motion", _motor(system, joints, arms, reference), "motor")
    for index, gate in enumerate(joint_gates):
        motor.motorTorquesOutMsgs[index] = gate
    compensator = add(
        "motion",
        _compensator(system, len(trees), joint_gates, arms.hub_max_torque),
        "compensator",
    )
    hub_tree = trees.index(arms.hub)
    for axis, gate in enumerate(hub_gates):
        compensator.hubTorqueOutMsgs[3 * hub_tree + axis] = gate

    thrusters = add("firing", thrOnTimeToForce.ThrOnTimeToForce(), "thrOnTimeToForce")
    thrusters.onTimeInMsg.subscribeTo(on_times)
    for index, gate in enumerate(thrust_gates):
        thrusters.addThruster()
        thrusters.thrusterForceOutMsgs[index] = gate
    thrusters.setThrMag(forces)
    holding = add(
        "firing", thrJointCompensation.ThrJointCompensation(), "thrJointCompensation"
    )
    holding.armConfigInMsg.subscribeTo(arm_config)
    holding.massMatrixInMsg.subscribeTo(system.mass_matrix().massMatrixOutMsg)
    holding.reactionForcesInMsg.subscribeTo(system.reactions().reactionForcesOutMsg)
    for index, gate in enumerate(thrust_gates):
        holding.addThruster()
        holding.thrForcesInMsgs[index].subscribeTo(gate)
    for index, handle in enumerate(joints):
        holding.addHingedJoint()
        holding.jointStatesInMsgs[index].subscribeTo(handle.stateOutMsg)
        holding.motorTorquesOutMsgs[index] = joint_gates[index]
    holding.setUMax([j.max_torque for j in arms.joints])

    sequence = add(
        "sequence",
        _ArmSequence(
            ctx.sim,
            tasks["motion"],
            tasks["firing"],
            allocation.desJointAnglesOutMsg,
            rounding.thrOnTimeOutMsg,
            joints,
            joint_gates + thrust_gates + hub_gates,
            thrust_gates,
            on_times,
            arms.settle_angle,
            arms.settle_rate,
        ),
        "sequence",
    )
    record("arms_mode", sequence.modeOutMsg)


def _check_trees(
    cfg: MujocoScene, scene: Any, joints: Sequence[ArrayJoint]
) -> list[str]:
    """The model's free bodies, after checking the joints come in model order."""
    names = list(scene.getBodyNames())
    trees = [n for n in names if scene.getBodyParentName(n) == "world"]
    for name in trees:
        if not scene.getBody(name).isFree():
            raise BuildError(
                f"mujoco {cfg.name!r}: body {name!r} is fixed to the world; joint "
                "arrays need every kinematic tree to start with a free body"
            )
    order = [
        names.index(lookup(cfg, "body", j.body, scene.getBody).getName())
        for j in joints
    ]
    if order != sorted(order):
        raise BuildError(
            f"mujoco {cfg.name!r}: joints must come in model order, body by body"
        )
    return trees


def _joint_actuator(cfg: MujocoScene, scene: Any, spec: ArrayJoint, joint: Any) -> Any:
    if spec.actuator is not None:
        return lookup(cfg, "actuator", spec.actuator, scene.getSingleActuator)
    return scene.addJointSingleActuator(f"{spec.joint}_motor", joint)


def _gateway(ctx: SimContext) -> Any:
    """A zero ``SingleActuatorMsg`` that several models write."""
    msg = messaging.SingleActuatorMsg()
    msg.write(messaging.SingleActuatorMsgPayload())  # ty: ignore
    ctx.hold(msg)
    return msg


def _reference(
    ctx: SimContext,
    cfg: JointReference,
    joints: list[Any],
    targets: Any,
    add: Any,
) -> Any:
    """The joint-array reference: targets as given, or profiled toward them."""
    if cfg.profile == "step":
        return targets
    profiler = jointArrayRefProfiler.JointArrayRefProfiler()
    profiler.setProfileType(PROFILE_KINDS[cfg.profile])
    if cfg.profile == "low_pass":
        profiler.setWc(cfg.cutoff_rad_s)
        profiler.setFilterDt(ctx.config.simulation.dt.fsw)
    else:
        profiler.setProfileDuration(cfg.duration_s)
    profiler.setUseShortestPath(cfg.shortest_path)
    profiler.desJointStatesInMsg.subscribeTo(targets)
    for index, joint in enumerate(joints):
        profiler.addHingedJoint()
        profiler.jointStatesInMsgs[index].subscribeTo(joint.stateOutMsg)
        profiler.jointStateDotsInMsgs[index].subscribeTo(joint.stateDotOutMsg)
    add(profiler)
    return profiler.desJointStatesOutMsg


def _motor(
    system: Any,
    joints: list[Any],
    cfg: MujocoJointArray | MujocoThrusterArms,
    reference: Any,
) -> Any:
    """``hingedJointArrayMotor`` tracking ``reference`` on every hinge."""
    motor = hingedJointArrayMotor.HingedJointArrayMotor()
    motor.massMatrixInMsg.subscribeTo(system.mass_matrix().massMatrixOutMsg)
    motor.reactionForcesInMsg.subscribeTo(system.reactions().reactionForcesOutMsg)
    motor.desJointStatesInMsg.subscribeTo(reference)
    for index, joint in enumerate(joints):
        motor.addHingedJoint()
        motor.jointStatesInMsgs[index].subscribeTo(joint.stateOutMsg)
        motor.jointStateDotsInMsgs[index].subscribeTo(joint.stateDotOutMsg)
    count = len(joints)
    motor.setKtheta((cfg.stiffness * np.eye(count)).ravel().tolist())
    motor.setPtheta((cfg.damping * np.eye(count)).ravel().tolist())
    motor.setUMax([j.max_torque for j in cfg.joints])
    return motor


def _compensator(
    system: Any, trees: int, torques: list[Any], max_torque: float | None
) -> Any:
    """``jointMotionCompensator``: hub torques that cancel the joints' reaction."""
    compensator = jointMotionCompensator.JointMotionCompensator()
    compensator.massMatrixInMsg.subscribeTo(system.mass_matrix().massMatrixOutMsg)
    compensator.reactionForcesInMsg.subscribeTo(system.reactions().reactionForcesOutMsg)
    for _ in range(trees):
        compensator.addSpacecraft()
    for index, torque in enumerate(torques):
        compensator.addHingedJoint()
        compensator.jointTorqueInMsgs[index].subscribeTo(torque)
    if max_torque is not None:
        compensator.setUMax([max_torque] * 3 * trees)
    return compensator


def _arm_config(arms: MujocoThrusterArms) -> Any:
    """The ``THRArmConfigMsgPayload`` of the arms, one tree, arms in order."""
    payload = messaging.THRArmConfigMsgPayload()  # ty: ignore
    payload.hubMass = arms.hub_mass
    _fill(payload.r_BcB_B, arms.hub_com_B)
    names = [
        "bodyArmIdx",
        "bodyJointIdx",
        "bodyMass",
        "r_LcP_P",
        "armJointCount",
        "r_CP_P",
        "shat_P",
        "dcm_C0P",
        "armTreeIdx",
        "thrArmIdx",
        "thrArmJointIdx",
        "r_TP_P",
        "fhat_P",
    ]
    fields: dict[str, list[Any]] = {name: [] for name in names}
    for index, arm in enumerate(arms.arms):
        for mass in arm.masses:
            fields["bodyArmIdx"].append(index)
            fields["bodyJointIdx"].append(mass.joint)
            fields["bodyMass"].append(mass.mass)
            fields["r_LcP_P"].extend(mass.com_P)
        fields["armJointCount"].append(len(arm.joints))
        fields["armTreeIdx"].append(0)
        for joint in arm.joints:
            fields["r_CP_P"].extend(joint.position_P)
            fields["shat_P"].extend(_unit(joint.axis_P))
            fields["dcm_C0P"].extend(np.asarray(joint.dcm_C0P).ravel(order="F"))
        thruster = arm.thruster
        fields["thrArmIdx"].append(index)
        fields["thrArmJointIdx"].append(
            len(arm.joints) - 1 if thruster.joint is None else thruster.joint
        )
        fields["r_TP_P"].extend(thruster.position_P)
        fields["fhat_P"].extend(_unit(thruster.direction_P))
    for name, values in fields.items():
        _fill(getattr(payload, name), values)
    return payload


def _fill(vector: Any, values: Sequence[Any]) -> None:
    """Replace the contents of a payload's ``std::vector`` field."""
    vector.clear()
    for value in values:
        vector.push_back(value.item() if hasattr(value, "item") else value)


def _unit(vector: list[float]) -> list[float]:
    array = np.asarray(vector, float)
    return (array / np.linalg.norm(array)).tolist()


class _JointTargets(sysModel.SysModel):
    """Write the joint targets of the move in effect; the initial ones at reset."""

    def __init__(
        self, initial: list[float], moves: list[tuple[float, list[float]]]
    ) -> None:
        super().__init__()
        self.initial = initial
        self.moves = [(macros.sec2nano(at), angles) for at, angles in moves]
        self.targetsOutMsg = messaging.JointArrayStateMsg()
        self.current: list[float] | None = None

    def _write(self, angles: list[float], now: int) -> None:
        payload = messaging.JointArrayStateMsgPayload()
        _fill(payload.states, angles)
        _fill(payload.stateDots, [0.0] * len(angles))
        _fill(payload.stateDDots, [0.0] * len(angles))
        self.targetsOutMsg.write(payload, now, self.moduleID)
        self.current = list(angles)

    def Reset(self, CurrentSimNanos: int) -> None:
        self._write(self.initial, CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        angles = self.initial
        for at, move in self.moves:
            if at <= CurrentSimNanos:
                angles = move
        if angles != self.current:
            self._write(angles, CurrentSimNanos)


class _VehicleState(sysModel.SysModel):
    """The hub's attitude with the centre of mass of the hub and its arms."""

    def __init__(self, hub: Any, bodies: list[Any]) -> None:
        super().__init__()
        self.hub = hub.getOrigin().stateOutMsg
        self.bodies = bodies
        self.centres = [b.getCenterOfMass().stateOutMsg for b in bodies]
        self.masses: np.ndarray | None = None
        self.stateOutMsg = messaging.SCStatesMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        if self.masses is None:
            self.masses = np.array([b.getMass() for b in self.bodies], float)
        weights = self.masses / self.masses.sum()
        centres = [msg.read() for msg in self.centres]
        hub = self.hub.read()
        payload = messaging.SCStatesMsgPayload()  # ty: ignore
        payload.r_BN_N = (weights @ np.array([c.r_BN_N for c in centres])).tolist()
        payload.v_BN_N = (weights @ np.array([c.v_BN_N for c in centres])).tolist()
        payload.sigma_BN = list(hub.sigma_BN)
        payload.omega_BN_B = list(hub.omega_BN_B)
        self.stateOutMsg.write(payload, CurrentSimNanos, self.moduleID)


class _ReferencePoint(sysModel.SysModel):
    """A point offset from a free body's centre of mass, with its gravity."""

    def __init__(self, body: Any, offset_N: list[float], mu: float) -> None:
        super().__init__()
        self.centre = body.getCenterOfMass().stateOutMsg
        self.offset = np.asarray(offset_N, float)
        self.mu = mu
        self.refOutMsg = messaging.TransRefMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        state = self.centre.read()
        r = np.asarray(state.r_BN_N, float)
        payload = messaging.TransRefMsgPayload()  # ty: ignore
        payload.r_RN_N = (r + self.offset).tolist()
        payload.v_RN_N = list(state.v_BN_N)
        payload.a_RN_N = (-self.mu * r / np.linalg.norm(r) ** 3).tolist()
        self.refOutMsg.write(payload, CurrentSimNanos, self.moduleID)


#: Thruster-arm modes, as streamed in ``arms_mode``.
COASTING, MOVING, FIRING = 0, 1, 2


class _ArmSequence(sysModel.SysModel):
    """Move the arms on each new allocation, fire when they settle, then coast.

    Each change of mode zeroes every actuator gateway and enables the motion
    task, the firing task or neither.
    """

    def __init__(
        self,
        sim: Any,
        motion_task: str,
        firing_task: str,
        targets: Any,
        on_times: Any,
        joints: list[Any],
        gates: list[Any],
        thrust_gates: list[Any],
        on_time_gate: Any,
        settle_angle: float,
        settle_rate: float,
    ) -> None:
        super().__init__()
        self.sim = sim
        self.motion_task, self.firing_task = motion_task, firing_task
        self.targets = messaging.JointArrayStateMsgReader()
        self.targets.subscribeTo(targets)
        self.on_times = on_times
        self.joints = joints
        self.gates, self.thrust_gates = gates, thrust_gates
        self.on_time_gate = on_time_gate
        self.settle_angle, self.settle_rate = settle_angle, settle_rate
        self.modeOutMsg = messaging.SingleActuatorMsg()
        self.mode = COASTING
        self.target_time = -1
        self.fired_at = -1

    def _enter(self, mode: int, now: int) -> None:
        for gate in self.gates:
            gate.write(messaging.SingleActuatorMsgPayload(), now)  # ty: ignore
        if mode == MOVING:
            self.sim.enableTask(self.motion_task)
        else:
            self.sim.disableTask(self.motion_task)
        if mode == FIRING:
            self.sim.enableTask(self.firing_task)
        else:
            self.sim.disableTask(self.firing_task)
        self.mode = mode

    def Reset(self, CurrentSimNanos: int) -> None:
        self.target_time = -1
        self.fired_at = -1
        self._enter(COASTING, CurrentSimNanos)

    def _settled(self) -> bool:
        target = self.targets()
        angles = np.array([j.stateOutMsg.read().state for j in self.joints])
        rates = np.array([j.stateDotOutMsg.read().state for j in self.joints])
        error = np.angle(np.exp(1j * (np.asarray(target.states) - angles)))
        rate_error = np.asarray(target.stateDots) - rates
        return bool(
            np.max(np.abs(error)) < self.settle_angle
            and np.max(np.abs(rate_error)) < self.settle_rate
        )

    def UpdateState(self, CurrentSimNanos: int) -> None:
        written = self.targets.timeWritten() if self.targets.isWritten() else -1
        if written != self.target_time and len(self.targets().states):
            self.target_time = written
            self._enter(MOVING, CurrentSimNanos)
        elif self.mode == MOVING and self._settled():
            self._enter(FIRING, CurrentSimNanos)
            payload = messaging.THRArrayOnTimeCmdMsgPayload()  # ty: ignore
            payload.OnTimeRequest = list(self.on_times.read().OnTimeRequest)
            self.on_time_gate.write(payload, CurrentSimNanos)
            self.fired_at = CurrentSimNanos
        elif (
            self.mode == FIRING
            and CurrentSimNanos > self.fired_at
            and all(abs(g.read().input) < 1e-12 for g in self.thrust_gates)
        ):
            self._enter(COASTING, CurrentSimNanos)
        mode = messaging.SingleActuatorMsgPayload()  # ty: ignore
        mode.input = float(self.mode)
        self.modeOutMsg.write(mode, CurrentSimNanos, self.moduleID)
