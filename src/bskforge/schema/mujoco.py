#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Multi-body vehicles on Basilisk's MuJoCo dynamics: ``[[mujoco]]``.

A scene is an MJCF model: its bodies, joints, sites, actuators and equality
constraints are named there, and each table here refers to them by name.
"""

from __future__ import annotations

from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import ScenarioModel, Vec3, duplicates
from bskforge.schema.orbit import ClassicalElements, OrbitConfig

#: Seconds and a value at that time.
Point = tuple[float, float]


class ActuatorLag(ScenarioModel):
    """Second-order lag between a command and its actuator.

    ``k·wn² / (s² + 2·zeta·wn·s + wn²)`` on Basilisk's LTI system models.

    Attributes:
        natural_frequency: Natural frequency ``wn`` [rad/s].
        damping: Damping ratio ``zeta``.
        gain: Static gain ``k``.
    """

    natural_frequency: float = Field(gt=0)
    damping: float = Field(1.0, ge=0)
    gain: float = 1.0


class MujocoBodyState(ScenarioModel):
    """Initial state of a free body: ``[[mujoco.bodies]]``.

    Attributes:
        name: Body name in the model.
        orbit: Orbit of the body about the central body.
        sigma_BN: Initial attitude, as MRP.
        omega_BN_B: Initial body rate [rad/s].
    """

    name: str
    orbit: OrbitConfig
    sigma_BN: Vec3 = [0.0, 0.0, 0.0]
    omega_BN_B: Vec3 = [0.0, 0.0, 0.0]


class MujocoJointState(ScenarioModel):
    """Initial state of a hinge or slide joint: ``[[mujoco.joints]]``.

    Attributes:
        body: Body the joint moves.
        name: Joint name in the model.
        position: Initial angle [rad] or offset [m].
        velocity: Initial rate [rad/s or m/s].
        stream: Stream the joint state as ``<scene>.<joint>``.
    """

    body: str
    name: str
    position: float = 0.0
    velocity: float = 0.0
    stream: bool = True


class MujocoActuatorInput(ScenarioModel):
    """Input to an actuator of the model over time: ``[[mujoco.actuators]]``.

    Attributes:
        name: Actuator name in the model.
        points: Seconds and input, interpolated between and held past the ends.
        min: Lowest input passed on (``saturationSingleActuator``).
        max: Highest input passed on.
        lag: Lag after the limits (``SingleActuatorLTI``).
    """

    name: str
    points: list[Point] = Field(min_length=1)
    min: float | None = None
    max: float | None = None
    lag: ActuatorLag | None = None

    @model_validator(mode="after")
    def _check(self) -> MujocoActuatorInput:
        if self.min is not None and self.max is not None and self.min >= self.max:
            raise ValueError(f"actuator {self.name!r}: min must be below max")
        return self


class MujocoJointProfile(ScenarioModel):
    """Drive a joint along an angle profile: ``[[mujoco.joint_profiles]]``.

    ``control = "pid"`` adds a motor on the joint driven by a
    ``JointPIDController``; ``"prescribed"`` holds the joint to the profile
    as a constraint.

    Attributes:
        body: Body the joint moves.
        joint: Joint name in the model.
        points: Seconds and joint position, interpolated between.
        control: How the joint follows the profile.
        kp: Proportional gain [N·m/rad].
        kd: Derivative gain [N·m·s/rad].
        ki: Integral gain [N·m/(rad·s)].
    """

    body: str
    joint: str
    points: list[Point] = Field(min_length=2)
    control: Literal["pid", "prescribed"] = "pid"
    kp: float = 1.0
    kd: float = 1.0
    ki: float = 0.0


class MujocoDrag(ScenarioModel):
    """Cannonball drag on a body: ``[[mujoco.drag]]``.

    Density comes from ``[environment.atmosphere]`` and streams as
    ``<scene>.<body>_density``. Noise on the density or the drag coefficient
    needs a stochastic integrator: ``density_noise = "additive"``
    (``StochasticAtmDensity``) takes ``"sosra"`` or ``"sriw1"``, ``"igbm"``
    (``IgbmAtmDensity``, multiplicative and positive) takes ``"sriw1"``.

    Attributes:
        body: Body the drag acts on, at its centre of mass.
        drag_coeff: Drag coefficient.
        area: Projected area [m^2].
        density_noise: Kind of density noise.
        density_sigma: Relative one-sigma of the density noise.
        density_time_constant_s: Correlation time of the density noise [s].
        drag_coeff_sigma: One-sigma of mean-reverting noise on the drag
            coefficient (``StochasticDragCoeff``).
        drag_coeff_time_constant_s: Correlation time of that noise [s].
    """

    body: str
    drag_coeff: float = Field(2.2, gt=0)
    area: float = Field(gt=0)
    density_noise: Literal["additive", "igbm"] | None = None
    density_sigma: float = Field(0.15, gt=0)
    density_time_constant_s: float = Field(108.0, gt=0)
    drag_coeff_sigma: float | None = Field(None, gt=0)
    drag_coeff_time_constant_s: float = Field(108.0, gt=0)

    @property
    def noisy(self) -> bool:
        """Whether this drag carries noise."""
        return self.density_noise is not None or self.drag_coeff_sigma is not None


class MujocoEquality(ScenarioModel):
    """A model equality switched on and off: ``[[mujoco.equalities]]``.

    A weld equality joins two bodies, as for docking.

    Attributes:
        name: Equality name in the model.
        active: Whether the constraint holds at the start.
        switches: Seconds and the state from then on.
    """

    name: str
    active: bool = False
    switches: list[tuple[float, bool]] = Field(default_factory=list)


class MujocoDamper(ScenarioModel):
    """Damp a two-hinge gimbal with ``twoHingeDamper``: ``[[mujoco.dampers]]``.

    Attributes:
        phi_body: Body of the first hinge.
        phi_joint: First hinge.
        theta_body: Body of the second hinge.
        theta_joint: Second hinge.
        damping: Damping coefficient [N·m·s].
    """

    phi_body: str
    phi_joint: str
    theta_body: str
    theta_joint: str
    damping: float = Field(gt=0)


class MujocoWheel(ScenarioModel):
    """A reaction wheel of the model: a body spun by a hinge joint.

    Attributes:
        body: Wheel body.
        joint: Spin joint.
        axis_B: Spin axis in the hub's body frame.
        js: Spin-axis inertia [kg·m^2].
        max_torque: Motor torque limit [N·m].
    """

    body: str
    joint: str
    axis_B: Vec3
    js: float = Field(gt=0)
    max_torque: float = Field(gt=0)


class MujocoAttitudeControl(ScenarioModel):
    """Hold a body's attitude: ``[mujoco.attitude_control]``.

    ``simpleNav`` reads the body's centre of mass, ``inertial3D`` and
    ``attTrackingError`` give the error, ``mrpFeedback`` the torque and
    ``rwMotorTorque`` the wheel commands, each limited to the wheel's
    ``max_torque``. With ``site`` the whole torque acts there instead, as an
    ideal actuator (``cmdTorqueBodyToTorqueAtSite``). Streams
    ``<scene>.attitude_error`` and ``<scene>.<joint>_torque`` per wheel, or
    ``<scene>.<site>_torque``.

    Attributes:
        body: Body whose attitude is held.
        inertia: Principal inertia about the centre of mass [kg·m^2].
        sigma_R0N: Reference attitude, as MRP.
        k: Proportional gain.
        p: Rate gain.
        ki: Integral gain; negative turns the integral off.
        wheels: The body's wheels.
        site: Site of the body the torque acts at, in place of ``wheels``.
        sigma_SB: Attitude of the site's frame in the body's, as MRP.
    """

    body: str
    inertia: Vec3
    sigma_R0N: Vec3 = [0.0, 0.0, 0.0]
    k: float = 3.5
    p: float = 30.0
    ki: float = -1.0
    wheels: list[MujocoWheel] = Field(default_factory=list)
    site: str | None = None
    sigma_SB: Vec3 = [0.0, 0.0, 0.0]

    @model_validator(mode="after")
    def _one_actuator(self) -> MujocoAttitudeControl:
        if bool(self.wheels) == (self.site is not None):
            raise ValueError(
                "attitude_control turns the body with wheels or at a site; give one"
            )
        return self


class ElementOffsets(ScenarioModel):
    """Differences in classical elements; angles in degrees."""

    a: float = 0.0
    e: float = 0.0
    i: float = 0.0
    raan: float = 0.0
    omega: float = 0.0
    anomaly: float = 0.0


class MujocoOrbitControl(ScenarioModel):
    """Steer a body's orbit elements with a force: ``[[mujoco.orbit_control]]``.

    ``OrbitalElementControl`` drives the body's elements (``orbElemConvert`` on
    its centre of mass) to ``target``, or with ``relative_to`` to that body's
    elements plus ``offsets`` (``orbElemOffset``). Streams
    ``<scene>.<body>_elements``, ``<scene>.<body>_control_force`` (inertial) and
    ``<scene>.<body>_applied_force`` (at the body, after any lag).

    Attributes:
        body: Body the force acts on.
        target: Elements to reach.
        relative_to: Body whose elements, offset, are the target.
        offsets: Element differences from ``relative_to``.
        mean_anomaly_offset: Offset the mean anomaly, not the true anomaly.
        kp: Proportional gains on a, e, i, raan, omega, anomaly.
        ki: Integral gains in the same order.
        lag: Lag on each axis of the force (``ForceAtSiteLTI``).
    """

    body: str
    target: ClassicalElements | None = None
    relative_to: str | None = None
    offsets: ElementOffsets = Field(default_factory=ElementOffsets)
    mean_anomaly_offset: bool = True
    kp: list[float] = Field(min_length=6, max_length=6)
    ki: list[float] = Field(
        default_factory=lambda: [0.0] * 6, min_length=6, max_length=6
    )
    lag: ActuatorLag | None = None

    @model_validator(mode="after")
    def _check(self) -> MujocoOrbitControl:
        if (self.target is None) == (self.relative_to is None):
            raise ValueError(
                f"orbit control of {self.body!r}: give a target or relative_to"
            )
        return self


JointProfileKind = Literal["step", "linear", "cubic", "quintic", "low_pass"]


class JointReference(ScenarioModel):
    """How joint targets become a reference (``jointArrayRefProfiler``).

    ``"step"`` passes targets straight through. ``"linear"``, ``"cubic"`` and
    ``"quintic"`` reach each target over ``duration_s``, the last two at rest;
    ``"low_pass"`` filters the targets at ``cutoff_rad_s``.

    Attributes:
        profile: Shape of the reference.
        duration_s: Time to reach a target [s].
        cutoff_rad_s: Cutoff of the low-pass filter [rad/s].
        shortest_path: Turn each joint the shorter way round.
    """

    profile: JointProfileKind = "quintic"
    duration_s: float = Field(10.0, gt=0)
    cutoff_rad_s: float = Field(1.0, gt=0)
    shortest_path: bool = False


class ArrayJoint(ScenarioModel):
    """A hinge driven by ``hingedJointArrayMotor``.

    Attributes:
        body: Body the hinge moves.
        joint: Hinge name in the model.
        actuator: Model actuator on the hinge; without one, a motor is added.
        max_torque: Motor torque limit [N·m].
    """

    body: str
    joint: str
    actuator: str | None = None
    max_torque: float = Field(gt=0)


class JointMove(ScenarioModel):
    """Joint targets from a time on.

    Attributes:
        at: Seconds from the start.
        angles: One angle per joint of the array [rad].
    """

    at: float = Field(ge=0)
    angles: list[float] = Field(min_length=1)


class HubTorques(ScenarioModel):
    """Torque actuators on a free body that carries hinges.

    Attributes:
        body: The free body.
        actuators: Model actuators about its x, y and z axes.
    """

    body: str
    actuators: list[str] = Field(min_length=3, max_length=3)


class MujocoJointArray(ScenarioModel):
    """Move every hinge of the model together: ``[mujoco.joint_array]``.

    ``hingedJointArrayMotor`` sets motor torques from the mass matrix, with the
    hub free to translate and held in rotation. Each kinematic tree is a free
    body with hinges only, and ``joints`` lists every hinge of the model in model
    order. With ``hub_torques``, ``jointMotionCompensator`` cancels the
    reaction on each hub. Streams ``<scene>.joint_reference`` and
    ``<scene>.<joint>_torque`` per joint.

    Attributes:
        joints: Every hinge of the model, in model order.
        moves: Targets over time; before the first, the initial joint positions.
        reference: How targets become a reference.
        stiffness: Proportional gain on angle error [1/s^2].
        damping: Gain on rate error [1/s].
        hub_torques: Hub torque actuators per free body.
        hub_max_torque: Torque limit of each hub torque actuator [N·m].
    """

    joints: list[ArrayJoint] = Field(min_length=1)
    moves: list[JointMove] = Field(default_factory=list)
    reference: JointReference = Field(default_factory=JointReference)
    stiffness: float = Field(1.0, gt=0)
    damping: float = Field(2.0, gt=0)
    hub_torques: list[HubTorques] = Field(default_factory=list)
    hub_max_torque: float | None = Field(None, gt=0)

    @model_validator(mode="after")
    def _check(self) -> MujocoJointArray:
        for move in self.moves:
            if len(move.angles) != len(self.joints):
                raise ValueError(
                    f"joint move at {move.at} s gives {len(move.angles)} angles "
                    f"for {len(self.joints)} joints"
                )
        times = [m.at for m in self.moves]
        if times != sorted(times):
            raise ValueError("joint move times must rise")
        repeated = duplicates(h.body for h in self.hub_torques)
        if repeated:
            raise ValueError(f"hub_torques repeat {repeated}")
        return self


Mat3 = tuple[Vec3, Vec3, Vec3]
IDENTITY: Mat3 = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])


class ArmJoint(ArrayJoint):
    """A hinge of a thruster arm and where it sits on its parent.

    The parent frame is the previous hinge's frame, or the hub's body frame for
    an arm's first hinge.

    Attributes:
        position_P: Parent hinge to this hinge, in the parent frame [m].
        axis_P: Spin axis, in the parent frame.
        dcm_C0P: ``[C0P]`` by rows: parent-frame components to this hinge's
            frame at zero angle.
    """

    position_P: Vec3 = [0.0, 0.0, 0.0]
    axis_P: Vec3
    dcm_C0P: Mat3 = IDENTITY


class ArmMass(ScenarioModel):
    """A body of a thruster arm.

    Attributes:
        joint: Index in the arm of the nearest hinge above the body.
        mass: Body mass [kg].
        com_P: Hinge to the body's centre of mass, in the hinge frame [m].
    """

    joint: int = Field(ge=0)
    mass: float = Field(gt=0)
    com_P: Vec3


class ArmThruster(ScenarioModel):
    """The thruster at the end of an arm.

    Attributes:
        actuator: Model actuator that applies the thrust.
        force: Thrust when firing [N].
        joint: Index in the arm of the nearest hinge above the thruster; the
            last hinge when not given.
        position_P: Hinge to the thruster, in the hinge frame [m].
        direction_P: Direction of the force, in the hinge frame.
    """

    actuator: str
    force: float = Field(gt=0)
    joint: int | None = Field(None, ge=0)
    position_P: Vec3
    direction_P: Vec3


class ThrusterArm(ScenarioModel):
    """One serial arm carrying one thruster."""

    joints: list[ArmJoint] = Field(min_length=1)
    masses: list[ArmMass] = Field(min_length=1)
    thruster: ArmThruster

    @model_validator(mode="after")
    def _check(self) -> ThrusterArm:
        count = len(self.joints)
        for index in [m.joint for m in self.masses] + [self.thruster.joint or 0]:
            if index >= count:
                raise ValueError(f"arm joint index {index} is past its {count} joints")
        return self


class MujocoThrusterArms(ScenarioModel):
    """Hold a hub at a point with thrusters on jointed arms.

    ``[mujoco.thruster_arms]``: every ``period_s``, ``mrpFeedback`` and
    ``inertialCartFeedback`` ask for a torque and force,
    ``jointThrAllocation`` picks joint angles and thrusts for them and
    ``thrFiringRound`` rounds the thrusts to on-times. The arms then move
    (``hingedJointArrayMotor``, with ``jointMotionCompensator`` holding the hub),
    and when they settle the thrusters fire (``thrOnTimeToForce``, with
    ``thrJointCompensation`` holding the joints). The hub then coasts until the
    next period. The point is ``relative_to``'s centre of mass plus
    ``offset_N``, with its gravity fed forward.

    Streams ``<scene>.arms_vehicle``, ``<scene>.arms_attitude_error``,
    ``<scene>.arms_force_command``, ``<scene>.arms_joint_targets``,
    ``<scene>.arms_on_times``, ``<scene>.arms_mode`` (0 coasting, 1 moving,
    2 firing) and ``<scene>.<actuator>`` for every joint, thruster and hub
    torque. Needs SciPy (``bskforge[arms]``).

    Attributes:
        hub: The hub body.
        hub_mass: Hub mass [kg].
        hub_com_B: Hub origin to its centre of mass, in the hub frame [m].
        inertia: Principal inertia of the vehicle about its centre of mass
            [kg·m^2].
        relative_to: Free body whose centre of mass the point follows.
        offset_N: Point relative to that body, in the inertial frame [m].
        sigma_R0N: Attitude to hold, as MRP.
        period_s: Time between allocations [s].
        k_position: Position gain [N/m].
        p_position: Velocity gain [N·s/m].
        k_attitude: Attitude gain [N·m].
        p_attitude: Rate gain [N·m·s].
        ki_attitude: Integral gain; negative turns the integral off.
        stiffness: Joint motor gain on angle error [1/s^2].
        damping: Joint motor gain on rate error [1/s].
        control_weight: Weight on matching the asked-for force and torque.
        thrust_weight: Weight on thrust.
        motion_weight: Weight on joint motion away from the current angles.
        min_fire_time_s: Shortest firing; shorter ones are dropped.
        settle_angle: Joint angle error under which the arms have arrived [rad].
        settle_rate: Joint rate under which the arms have arrived [rad/s].
        reference: How joint targets become a reference.
        hub_torques: Hub torque actuators about x, y and z.
        hub_max_torque: Torque limit of each hub torque actuator [N·m].
        arms: The arms, packed in model order.
    """

    hub: str
    hub_mass: float = Field(gt=0)
    hub_com_B: Vec3 = [0.0, 0.0, 0.0]
    inertia: Vec3
    relative_to: str
    offset_N: Vec3 = [0.0, 0.0, 0.0]
    sigma_R0N: Vec3 = [0.0, 0.0, 0.0]
    period_s: float = Field(10.0, gt=0)
    k_position: float = Field(gt=0)
    p_position: float = Field(gt=0)
    k_attitude: float = Field(gt=0)
    p_attitude: float = Field(gt=0)
    ki_attitude: float = -1.0
    stiffness: float = Field(gt=0)
    damping: float = Field(gt=0)
    control_weight: float = Field(1.0, gt=0)
    thrust_weight: float = Field(1e-6, ge=0)
    motion_weight: float | None = Field(None, ge=0)
    min_fire_time_s: float | None = Field(None, gt=0)
    settle_angle: float = Field(1e-3, gt=0)
    settle_rate: float = Field(1e-3, gt=0)
    reference: JointReference = Field(
        default_factory=lambda: JointReference(profile="step")
    )
    hub_torques: list[str] = Field(min_length=3, max_length=3)
    hub_max_torque: float | None = Field(None, gt=0)
    arms: list[ThrusterArm] = Field(min_length=1)

    @property
    def joints(self) -> list[ArmJoint]:
        """Every hinge of every arm, in arm order."""
        return [joint for arm in self.arms for joint in arm.joints]


class MujocoScene(ScenarioModel):
    """One MuJoCo scene: ``[[mujoco]]``.

    Every body is pulled by the scenario's gravity bodies (``NBodyGravity``).
    Streams: ``<name>.<site>`` for each site in ``sites``, ``<name>.<joint>``
    for each joint state, ``<name>.com`` for the scene's centre of mass and,
    with ``reaction_forces``, ``<name>.reaction_forces``.

    Attributes:
        name: Scene name, the prefix of its streams.
        model: MJCF file; a relative path is from the scenario file.
        integrator: ``"rk4"``, ``"rkf45"`` (adaptive; equalities and
            prescribed joints need it), or ``"sosra"`` and ``"sriw1"`` (stochastic, for
            noisy drag).
        tolerance: Absolute tolerance of an adaptive integrator.
        bodies: Initial states of free bodies.
        joints: Initial states of joints.
        actuators: Inputs to the model's actuators.
        joint_profiles: Joints driven along profiles.
        drag: Drag on bodies.
        equalities: Equality constraints switched over the run.
        dampers: Two-hinge dampers.
        sites: Sites whose states stream.
        reaction_forces: Stream the joint reaction forces.
        mass_matrix: Stream the system mass matrix as ``<name>.mass_matrix``.
        attitude_control: Wheel attitude control of one body.
        orbit_control: Orbit-element control of bodies.
        joint_array: Every hinge moved together to targets.
        thruster_arms: Station keeping with thrusters on jointed arms.
    """

    name: str
    model: str
    integrator: Literal["rk4", "rkf45", "sosra", "sriw1"] = "rk4"
    tolerance: float = Field(1e-8, gt=0)
    bodies: list[MujocoBodyState] = Field(default_factory=list)
    joints: list[MujocoJointState] = Field(default_factory=list)
    actuators: list[MujocoActuatorInput] = Field(default_factory=list)
    joint_profiles: list[MujocoJointProfile] = Field(default_factory=list)
    drag: list[MujocoDrag] = Field(default_factory=list)
    equalities: list[MujocoEquality] = Field(default_factory=list)
    dampers: list[MujocoDamper] = Field(default_factory=list)
    sites: list[str] = Field(default_factory=list)
    reaction_forces: bool = False
    mass_matrix: bool = False
    attitude_control: MujocoAttitudeControl | None = None
    orbit_control: list[MujocoOrbitControl] = Field(default_factory=list)
    joint_array: MujocoJointArray | None = None
    thruster_arms: MujocoThrusterArms | None = None

    @model_validator(mode="after")
    def _check(self) -> MujocoScene:
        prefix = f"mujoco {self.name!r}"
        for label, names in (
            ("bodies", [b.name for b in self.bodies]),
            ("joints", [(j.body, j.name) for j in self.joints]),
            ("actuators", [a.name for a in self.actuators]),
            ("joint_profiles", [(p.body, p.joint) for p in self.joint_profiles]),
            ("equalities", [e.name for e in self.equalities]),
            ("sites", self.sites),
        ):
            repeated = duplicates(names)
            if repeated:
                raise ValueError(f"{prefix}: {label} repeat {repeated}")
        stochastic = self.integrator in ("sosra", "sriw1")
        noisy = any(d.noisy for d in self.drag)
        if noisy and not stochastic:
            raise ValueError(
                f'{prefix}: noisy drag needs integrator = "sosra" or "sriw1"'
            )
        if stochastic and not noisy:
            raise ValueError(
                f"{prefix}: integrator {self.integrator!r} is for noisy drag, "
                "and no drag is noisy"
            )
        if self.integrator == "sosra" and any(
            d.density_noise == "igbm" for d in self.drag
        ):
            raise ValueError(
                f'{prefix}: igbm density noise is multiplicative; use "sriw1"'
            )
        constrained = bool(self.equalities) or any(
            p.control == "prescribed" for p in self.joint_profiles
        )
        if constrained and self.integrator != "rkf45":
            raise ValueError(
                f"{prefix}: equalities and prescribed joints are stiff "
                'constraints; use integrator = "rkf45"'
            )
        driven = self.joint_array or self.thruster_arms
        if self.joint_array is not None and self.thruster_arms is not None:
            raise ValueError(
                f"{prefix}: joint_array and thruster_arms both drive every hinge; "
                "give one"
            )
        if self.thruster_arms is not None and self.attitude_control is not None:
            raise ValueError(
                f"{prefix}: thruster_arms and attitude_control both hold the hub's "
                "attitude; give one"
            )
        if driven is not None:
            hinges = [(j.body, j.joint) for j in driven.joints]
            repeated = duplicates(hinges)
            if repeated:
                raise ValueError(f"{prefix}: joints repeat {repeated}")
            profiled = sorted(
                set(hinges) & {(p.body, p.joint) for p in self.joint_profiles}
            )
            if profiled:
                raise ValueError(
                    f"{prefix}: joints {profiled} are in joint_profiles and are "
                    "driven by the joint array too"
                )
        for profile in self.joint_profiles:
            times = [t for t, _ in profile.points]
            if times != sorted(times):
                raise ValueError(
                    f"{prefix}: joint profile {profile.joint!r} times must rise"
                )
        return self
