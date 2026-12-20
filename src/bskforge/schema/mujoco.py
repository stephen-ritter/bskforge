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
    """

    name: str
    points: list[Point] = Field(min_length=1)
    min: float | None = None
    max: float | None = None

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
    """Hold a body's attitude with its wheels: ``[mujoco.attitude_control]``.

    ``simpleNav`` reads the body's centre of mass, ``inertial3D`` and
    ``attTrackingError`` give the error, ``mrpFeedback`` the torque and
    ``rwMotorTorque`` the wheel commands, each limited to the wheel's
    ``max_torque``. Streams ``<scene>.attitude_error`` and
    ``<scene>.<joint>_torque`` per wheel.

    Attributes:
        body: Body whose attitude is held.
        inertia: Principal inertia about the centre of mass [kg·m^2].
        sigma_R0N: Reference attitude, as MRP.
        k: Proportional gain.
        p: Rate gain.
        ki: Integral gain; negative turns the integral off.
        wheels: The body's wheels.
    """

    body: str
    inertia: Vec3
    sigma_R0N: Vec3 = [0.0, 0.0, 0.0]
    k: float = 3.5
    p: float = 30.0
    ki: float = -1.0
    wheels: list[MujocoWheel] = Field(min_length=1)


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
    ``<scene>.<body>_elements`` and ``<scene>.<body>_control_force``.

    Attributes:
        body: Body the force acts on.
        target: Elements to reach.
        relative_to: Body whose elements, offset, are the target.
        offsets: Element differences from ``relative_to``.
        mean_anomaly_offset: Offset the mean anomaly, not the true anomaly.
        kp: Proportional gains on a, e, i, raan, omega, anomaly.
        ki: Integral gains in the same order.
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

    @model_validator(mode="after")
    def _check(self) -> MujocoOrbitControl:
        if (self.target is None) == (self.relative_to is None):
            raise ValueError(
                f"orbit control of {self.body!r}: give a target or relative_to"
            )
        return self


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
        for profile in self.joint_profiles:
            times = [t for t, _ in profile.points]
            if times != sorted(times):
                raise ValueError(
                    f"{prefix}: joint profile {profile.joint!r} times must rise"
                )
        return self
