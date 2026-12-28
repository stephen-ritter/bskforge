#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Effector models: ``[[spacecraft.effectors]]``."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3
from bskforge.schema.recorder import RecorderConfig


class WheelConfig(PassthroughModel):
    """A single reaction wheel device.

    Attributes:
        name: Optional device label (5 characters max).
        direction_B: Spin-axis unit vector in the body frame.
        max_speed: Maximum wheel speed.
        max_torque: Motor torque limit; ``None`` uses the factory default.
        jitter_model: Jitter model for the effector integration.
        initial_speed: Wheel speed at ``Reset()``.
        mass: Wheel mass. It counts with ``own_mass``, and with
            ``jitter_model = "speedDependent"``, where unset is Basilisk's 1 kg.
        position_B: Wheel centre in the body frame [m]; the origin when unset.
        params: Extra keyword arguments forwarded to
            :meth:`simIncludeRW.rwFactory.create` (e.g. ``fCoulomb``,
            ``rWB_B``, ``useRWfriction``).
    """

    name: str | None = None
    direction_B: Vec3 = [1.0, 0.0, 0.0]
    max_speed: float = Field(5500.0, gt=0, description="Max speed [rad/s]")
    max_torque: float | None = Field(None, gt=0, description="Motor torque limit [Nm]")
    jitter_model: Literal["none", "constant", "speedDependent"] = "none"
    initial_speed: float = Field(0.0, description="Initial wheel speed [rpm]")
    mass: float | None = Field(None, gt=0, description="Wheel mass [kg]")
    position_B: Vec3 | None = None

    @model_validator(mode="after")
    def _params_leave_mass_to_its_fields(self) -> WheelConfig:
        if "mass" in self.params:
            raise ValueError("a wheel's params cannot set its mass; use mass")
        if self.position_B is not None and "rWB_B" in self.params:
            raise ValueError("a wheel takes position_B or params rWB_B, not both")
        return self


class WheelVoltageConfig(ScenarioModel):
    """Wheel motors driven through a voltage.

    ``rwMotorVoltage`` turns each commanded torque into a voltage, scaled so
    a wheel's ``max_torque`` asks for ``max_v``; ``motorVoltageInterface``
    turns the voltage back into torque through ``gain`` times the wheel's
    scale factor plus its bias.

    Attributes:
        max_v: Largest voltage [V].
        min_v: Voltage added to any non-zero command, modelling a motor dead
            band [V].
        speed_gain: Gain of the loop that compares each wheel's measured spin
            acceleration with its command; 0 runs open loop.
        scale_factors: Per-wheel torque scale errors; 1 when unset.
        biases_Nm: Per-wheel torque biases [N*m]; 0 when unset.
    """

    max_v: float = Field(gt=0)
    min_v: float = Field(0.0, ge=0)
    speed_gain: float = Field(0.0, ge=0)
    scale_factors: list[float] | None = None
    biases_Nm: list[float] | None = None


class WheelEncoderConfig(ScenarioModel):
    """``encoder``: wheel speeds counted in clicks over each step.

    Attributes:
        clicks_per_rotation: Encoder resolution.
    """

    clicks_per_rotation: int = Field(gt=0)


class ReactionWheelsConfig(PassthroughModel):
    """Reaction-wheel set: ``type = "reactionWheels"``.

    Attributes:
        wheels: Individual wheel devices of this set.
        inertia: Spin-axis moment of inertia, shared by all wheels.
        voltage: Drive the motors through a voltage.
        encoder: Give the flight software encoder-measured wheel speeds.
        recorder: Recorder for the aggregate wheel-speed message.
        own_mass: Count each wheel's mass, position and inertia in the vehicle's.
            The hub's mass properties then leave the wheels out, and every wheel
            gives its ``mass``. Wheels with
            ``jitter_model = "speedDependent"`` always count their own.
    """

    type: Literal["reactionWheels"] = "reactionWheels"
    wheels: list[WheelConfig] = Field(default_factory=list)
    inertia: float = Field(0.01, gt=0, description="Spin inertia Js [kg*m^2]")
    voltage: WheelVoltageConfig | None = None
    encoder: WheelEncoderConfig | None = None
    own_mass: bool = False
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _require_wheels(self) -> ReactionWheelsConfig:
        if not self.wheels:
            raise ValueError(
                "a reactionWheels effector needs at least one "
                "[[spacecraft.effectors.wheels]] entry"
            )
        if self.own_mass and any(wheel.mass is None for wheel in self.wheels):
            raise ValueError(
                "own_mass counts each wheel's mass; set mass on every wheel"
            )
        volts = self.voltage
        if volts is None:
            return self
        if any(wheel.max_torque is None for wheel in self.wheels):
            raise ValueError(
                "voltage scales each wheel's command by its max_torque; set "
                "max_torque on every wheel"
            )
        if volts.min_v >= volts.max_v:
            raise ValueError("voltage min_v is below max_v")
        for field in ("scale_factors", "biases_Nm"):
            values = getattr(volts, field)
            if values is not None and len(values) != len(self.wheels):
                raise ValueError(
                    f"voltage {field} has {len(values)} entries for "
                    f"{len(self.wheels)} wheels"
                )
        return self


class ThrusterDevice(PassthroughModel):
    """A single thruster device.

    Attributes:
        name: Optional device label (5 characters max).
        direction_B: Force direction unit vector in the body frame.
        position_B: Thruster location in the body frame.
        max_thrust: Peak force; forwarded as ``MaxThrust``.
        min_on_time: Smallest firing; forwarded as ``MinOnTime``.
        model: ``simIncludeThruster`` preset name (e.g.
            ``"MOOG_Monarc_5"``); ``"Blank_Thruster"`` takes its
            characteristics from the knobs and ``params`` below.
        mount: A ``spinningBodyTwoDOF`` body that carries the thruster;
            ``position_B`` and ``direction_B`` are then in its second stage's
            frame.
        params: Extra keyword arguments forwarded to
            :meth:`simIncludeThruster.thrusterFactory.create` (e.g.
            ``steadyIsp``, ``areaNozzle``, ``useMinPulseTime``).
    """

    name: str | None = None
    mount: str | None = None
    direction_B: Vec3 = [1.0, 0.0, 0.0]
    position_B: Vec3 = [0.0, 0.0, 0.0]
    max_thrust: float | None = Field(None, gt=0, description="Peak force [N]")
    min_on_time: float | None = Field(
        None,
        gt=0,
        description="Smallest firing [s]; required for a hillFrameRelative hold "
        "under pulses authority",
    )
    model: str = "Blank_Thruster"
    cutoff_frequency: float | None = Field(
        None,
        gt=0,
        description="Thrust rise and decay rate [rad/s]; firstOrder sets only",
    )


class SpringSlosh(ScenarioModel):
    """Slosh mass on a spring along one axis: ``type = "spring"``.

    Attributes:
        mass: Sloshing propellant mass, carried in addition to ``fuel_mass``.
        k: Spring stiffness along ``direction_B``.
        c: Damping along ``direction_B``.
        position_B: Equilibrium position in the body frame; the tank center
            when unset.
        direction_B: Slosh axis in the body frame.
        rho_init: Initial displacement along the axis.
        rho_dot_init: Initial rate along the axis.
    """

    type: Literal["spring"] = "spring"
    mass: float = Field(gt=0, description="Slosh mass [kg]")
    k: float = Field(gt=0, description="Spring stiffness [N/m]")
    c: float = Field(0.0, ge=0, description="Damping [N*s/m]")
    position_B: Vec3 | None = None
    direction_B: Vec3 = [1.0, 0.0, 0.0]
    rho_init: float = Field(0.0, description="Initial displacement [m]")
    rho_dot_init: float = Field(0.0, description="Initial rate [m/s]")

    @model_validator(mode="after")
    def _axis_is_nonzero(self) -> SpringSlosh:
        if not any(self.direction_B):
            raise ValueError("spring slosh: direction_B must be non-zero")
        return self


class PendulumSlosh(ScenarioModel):
    """Slosh mass on a spherical pendulum about the tank center: ``type = "pendulum"``.

    Attributes:
        mass: Sloshing propellant mass, carried in addition to ``fuel_mass``.
        length: Distance from the tank center to the pendulum mass.
        damping: Damping about each pendulum axis.
        phi_dot_init: Initial rate about the first swing axis.
        theta_dot_init: Initial rate about the second swing axis.
    """

    type: Literal["pendulum"] = "pendulum"
    mass: float = Field(gt=0, description="Slosh mass [kg]")
    length: float = Field(gt=0, description="Pendulum length [m]")
    damping: float = Field(0.0, ge=0, description="Damping [N*s/m]")
    phi_dot_init: float = Field(0.0, description="Initial swing rate [rad/s]")
    theta_dot_init: float = Field(0.0, description="Initial swing rate [rad/s]")


SloshConfig = Annotated[SpringSlosh | PendulumSlosh, Field(discriminator="type")]
"""Discriminated slosh union for ``[[spacecraft.effectors.fuel_tank.slosh]]``."""


class FuelTankConfig(ScenarioModel):
    """Optional propellant tank feeding the thruster set.

    The tank drains as the set fires; without one the set never runs dry.

    Attributes:
        radius_m: Constant-volume tank radius; the load stays centered, so only
            mass (not CoM migration) enters the dynamics.
        position_B: Tank center in the body frame [m].
        slosh: Sloshing masses that move inside the tank.
    """

    fuel_mass: float = Field(gt=0, description="Propellant load [kg]")
    radius_m: float = Field(0.1, gt=0, description="Tank radius [m]")
    position_B: Vec3 = [0.0, 0.0, 0.0]
    slosh: list[SloshConfig] = Field(default_factory=list)


class ThrustersConfig(PassthroughModel):
    """Thruster set: ``type = "thrusters"``.

    Attributes:
        thrusters: Individual thruster devices of this set.
        fuel_tank: Optional propellant tank; without one the set never runs dry.
        dynamics: ``"instant"`` switches thrust on and off with the command, and
            each pulse delivers its impulse whatever the dynamics step. A device
            with blowdown ``params`` makes the set sample thrust within the step
            instead, so a pulse there should last whole steps;
            ``"firstOrder"`` makes it rise and decay at each device's
            ``cutoff_frequency``.
    """

    type: Literal["thrusters"] = "thrusters"
    thrusters: list[ThrusterDevice] = Field(default_factory=list)
    fuel_tank: FuelTankConfig | None = None
    dynamics: Literal["instant", "firstOrder"] = "instant"

    def blowdown(self) -> bool:
        """Whether a device's thrust or specific impulse falls as the tank drains."""
        keys = {"thrBlowDownCoeff", "ispBlowDownCoeff"}
        return any(keys & device.params.keys() for device in self.thrusters)

    @model_validator(mode="after")
    def _require_thrusters(self) -> ThrustersConfig:
        if not self.thrusters:
            raise ValueError(
                "a thrusters effector needs at least one "
                "[[spacecraft.effectors.thrusters.thrusters]] entry"
            )
        if self.dynamics == "firstOrder" and self.blowdown():
            raise ValueError('blowdown params need dynamics = "instant"')
        if self.dynamics == "instant":
            named = [
                d.name or str(i)
                for i, d in enumerate(self.thrusters)
                if d.cutoff_frequency
            ]
            if named:
                raise ValueError(
                    f'thrusters {named}: cutoff_frequency needs dynamics = "firstOrder"'
                )
        return self


class MtbBar(PassthroughModel):
    """A single magnetic torque bar.

    Attributes:
        name: Optional device label.
        direction_B: Dipole axis unit vector in the body frame.
        max_dipole: Peak magnetic dipole moment.
    """

    name: str | None = None
    direction_B: Vec3 = [1.0, 0.0, 0.0]
    max_dipole: float = Field(0.12, gt=0, description="Peak dipole [A*m^2]")


class MtbConfig(PassthroughModel):
    """Magnetic torque-bar set: ``type = "mtb"``.

    Requires an ``[environment.magnetic_field]`` model.

    Attributes:
        bars: Individual torque-bar devices of this set.
    """

    type: Literal["mtb"] = "mtb"
    bars: list[MtbBar] = Field(default_factory=list)

    @model_validator(mode="after")
    def _require_bars(self) -> MtbConfig:
        if not self.bars:
            raise ValueError(
                "an mtb effector needs at least one [[spacecraft.effectors.bars]] entry"
            )
        return self


class CmgDevice(PassthroughModel):
    """One variable-speed control moment gyro: a spinning wheel on a gimbal.

    Attributes:
        name: Optional device label.
        gimbal_axis_B: Gimbal axis in the body frame.
        spin_axis_B: Wheel spin axis at zero gimbal angle; perpendicular to
            ``gimbal_axis_B``.
        position_B: Gimbal frame origin in the body frame.
        wheel_speed_rpm: Initial wheel speed, and the nominal speed the
            steering law weighs against.
        gimbal_angle_deg: Initial gimbal angle.
        max_wheel_speed_rpm: Wheel speed limit.
        max_wheel_torque: Wheel motor torque limit; unlimited when unset.
        max_gimbal_torque: Gimbal motor torque limit; unlimited when unset.
        wheel_inertia: Wheel inertia about its spin, transverse and gimbal axes.
        gimbal_inertia: Gimbal frame inertia about its spin, transverse and
            gimbal axes.
        wheel_mass: Wheel mass.
        gimbal_mass: Gimbal mass.
        params: Extra ``VSCMGConfigMsgPayload`` fields (e.g. ``U_s``, ``U_d``,
            ``VSCMGModel``).
    """

    name: str | None = None
    gimbal_axis_B: Vec3
    spin_axis_B: Vec3
    position_B: Vec3 = [0.0, 0.0, 0.0]
    wheel_speed_rpm: float = Field(2000.0, description="Initial wheel speed [rpm]")
    gimbal_angle_deg: float = Field(0.0, description="Initial gimbal angle [deg]")
    max_wheel_speed_rpm: float = Field(
        6000.0, gt=0, description="Wheel speed limit [rpm]"
    )
    max_wheel_torque: float | None = Field(
        None, gt=0, description="Wheel torque limit [N*m]"
    )
    max_gimbal_torque: float | None = Field(
        None, gt=0, description="Gimbal torque limit [N*m]"
    )
    wheel_inertia: Vec3 = Field(
        [0.1, 0.05, 0.05], description="Wheel inertia, spin/transverse/gimbal [kg*m^2]"
    )
    gimbal_inertia: Vec3 = Field(
        [0.1, 0.2, 0.3], description="Gimbal inertia, spin/transverse/gimbal [kg*m^2]"
    )
    wheel_mass: float = Field(6.0, gt=0, description="Wheel mass [kg]")
    gimbal_mass: float = Field(6.0, gt=0, description="Gimbal mass [kg]")

    @model_validator(mode="after")
    def _axes_are_perpendicular(self) -> CmgDevice:
        g, s = self.gimbal_axis_B, self.spin_axis_B
        ng = sum(c * c for c in g) ** 0.5
        ns = sum(c * c for c in s) ** 0.5
        if ng == 0 or ns == 0:
            raise ValueError("cmg: gimbal_axis_B and spin_axis_B must be non-zero")
        if abs(sum(a * b for a, b in zip(g, s, strict=True))) > 1e-6 * ng * ns:
            raise ValueError("cmg: spin_axis_B must be perpendicular to gimbal_axis_B")
        if abs(self.wheel_speed_rpm) > self.max_wheel_speed_rpm:
            raise ValueError("cmg: wheel_speed_rpm is above max_wheel_speed_rpm")
        return self


class CmgsConfig(PassthroughModel):
    """Control moment gyro set: ``type = "cmgs"``.

    Steered by an ``allocation = { type = "cmgSteering" }``, or by commands
    written to the effector's ``cmdsInMsg``.

    Attributes:
        devices: Individual gyros of this set.
        recorder: Recorder for the wheel speeds and gimbal angles.
    """

    type: Literal["cmgs"] = "cmgs"
    devices: list[CmgDevice] = Field(default_factory=list)
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _require_devices(self) -> CmgsConfig:
        if not self.devices:
            raise ValueError(
                "a cmgs effector needs at least one "
                "[[spacecraft.effectors.devices]] entry"
            )
        return self


class GravityGradientDisturbance(PassthroughModel):
    """Gravity-gradient torque: ``type = "gravityGradient"``.

    Uses the central body's ``mu`` and the vehicle's mass properties.
    """

    type: Literal["gravityGradient"] = "gravityGradient"


class DragFacet(ScenarioModel):
    """One flat plate of a faceted drag geometry.

    Attributes:
        area: Facet area.
        drag_coeff: Facet drag coefficient.
        normal_B: Outward unit normal in the body frame.
        location_B: Facet center-of-pressure offset in the body frame.
    """

    area: float = Field(gt=0, description="Facet area [m^2]")
    drag_coeff: float = Field(2.2, gt=0, description="Facet drag coeff [-]")
    normal_B: Vec3
    location_B: Vec3 = [0.0, 0.0, 0.0]


class SrpFacet(ScenarioModel):
    """One facet of a faceted SRP geometry.

    Attributes:
        area: Facet area.
        nHat_B: Outward unit normal in the body frame.
        location_B: Facet center-of-pressure offset in the body frame.
        diffuse_coeff: Diffuse reflection fraction.
        specular_coeff: Specular reflection fraction.
    """

    area: float = Field(gt=0, description="Facet area [m^2]")
    nHat_B: Vec3
    location_B: Vec3 = [0.0, 0.0, 0.0]
    diffuse_coeff: float = Field(0.2, ge=0, le=1)
    specular_coeff: float = Field(0.5, ge=0, le=1)


class DensityNoise(ScenarioModel):
    """A random correction to the drag density, in stationary form.

    ``meanReverting`` adds an Ornstein-Uhlenbeck term to the relative
    correction; ``igbm`` scales the density by a factor that stays positive
    and reverts to ``mean``.

    Attributes:
        std: Stationary standard deviation of the relative correction.
        time_constant: Correlation time [s].
        mean: Mean of the ``igbm`` density factor.
    """

    type: Literal["meanReverting", "igbm"] = "meanReverting"
    std: float = Field(gt=0, description="Stationary standard deviation [-]")
    time_constant: float = Field(gt=0, description="Correlation time [s]")
    mean: float | None = Field(None, gt=0, description="igbm factor mean [-]")

    @model_validator(mode="after")
    def _check(self) -> DensityNoise:
        if self.mean is not None and self.type != "igbm":
            raise ValueError("mean sets the igbm density factor")
        return self


class DragDisturbance(PassthroughModel):
    """Atmospheric drag: ``type = "drag"``.

    Requires an ``[environment.atmosphere]`` model to source density.

    Attributes:
        model: ``"cannonball"`` (single area/Cd) or ``"faceted"``.
        area: Cannonball projected area.
        drag_coeff: Drag coefficient ``dragCoeff``.
        facets: Facet list when ``model = "faceted"``.
        density_noise: Random density correction, cannonball drag only.
    """

    type: Literal["drag"] = "drag"
    model: Literal["cannonball", "faceted"] = "cannonball"
    area: float = Field(20.0, gt=0, description="Projected area [m^2]")
    drag_coeff: float = Field(2.2, gt=0, description="Drag coeff [-]")
    facets: list[DragFacet] = Field(default_factory=list)
    density_noise: DensityNoise | None = None

    @model_validator(mode="after")
    def _check_facets(self) -> DragDisturbance:
        if self.model == "faceted" and not self.facets:
            raise ValueError('drag model "faceted" requires facets')
        if self.model == "faceted" and self.density_noise is not None:
            raise ValueError(
                "density_noise applies to cannonball drag; facetDrag takes no "
                "density correction"
            )
        return self


class SolarRadiationPressureDisturbance(PassthroughModel):
    """Solar radiation pressure: ``type = "solarRadiationPressure"``.

    Sun position comes from ``[world]`` (static) or SPICE; add
    ``[environment.eclipse]`` to shadow the spacecraft in eclipse.

    Attributes:
        model: ``"cannonball"`` (single area/cr), ``"faceted"`` (fixed
            ``facets``), or ``"surface"`` (``facetedSRPEffector`` on
            ``[spacecraft.surface]``, whose facets may turn).
        area: Cannonball area.
        reflection_coeff: Momentum transfer coefficient
            ``coefficientReflection`` (1 = absorbing, 2 = specular).
        facets: Facet list when ``model = "faceted"``.
    """

    type: Literal["solarRadiationPressure"] = "solarRadiationPressure"
    model: Literal["cannonball", "faceted", "surface"] = "cannonball"
    area: float = Field(20.0, gt=0, description="Cannonball area [m^2]")
    reflection_coeff: float = Field(
        1.3, ge=0, le=2, description="coefficientReflection [-]"
    )
    facets: list[SrpFacet] = Field(default_factory=list)

    @model_validator(mode="after")
    def _check_facets(self) -> SolarRadiationPressureDisturbance:
        if self.model == "faceted" and not self.facets:
            raise ValueError('solarRadiationPressure model "faceted" requires facets')
        return self


class ExternalTorqueDisturbance(PassthroughModel):
    """Constant external torque and force: ``type = "externalTorque"``.

    Attributes:
        name: Disturbance ModelTag; unique within the vehicle.
        torque_B: Body-frame torque about the center of mass [N*m].
        force_B: Body-frame force at the center of mass [N].
    """

    type: Literal["externalTorque"] = "externalTorque"
    name: str = "externalTorque"
    torque_B: Vec3 = [0.0, 0.0, 0.0]
    force_B: Vec3 | None = Field(None, description="External force [N]")

    @model_validator(mode="after")
    def _require_torque_or_force(self) -> ExternalTorqueDisturbance:
        if not any(self.torque_B) and self.force_B is None:
            raise ValueError("externalTorque needs a non-zero torque_B or a force_B")
        return self


class TorquePulseDisturbance(PassthroughModel):
    """Torque arriving in pulses: ``type = "torquePulse"``.

    Each cycle applies the amplitude for ``on_ticks``, its reverse for
    ``on_ticks``, then rests for ``off_ticks``; the net momentum per cycle is zero.

    Attributes:
        name: Disturbance ModelTag; unique within the vehicle.
        amplitude_B: Torque during the pulse, body frame [N*m].
        interval_s: Length of one tick ``pulseInterval`` [s].
        on_ticks: Ticks the torque holds each way ``countOnPulse``.
        off_ticks: Ticks of rest between cycles ``countOff``.
    """

    type: Literal["torquePulse"] = "torquePulse"
    name: str = "torquePulse"
    amplitude_B: Vec3 = [0.0, 0.0, 0.0]
    interval_s: float = Field(1.0, gt=0, description="pulseInterval [s]")
    on_ticks: int = Field(1, ge=1, description="countOnPulse [ticks]")
    off_ticks: int = Field(0, ge=0, description="countOff [ticks]")

    @model_validator(mode="after")
    def _check_amplitude(self) -> TorquePulseDisturbance:
        if not any(self.amplitude_B):
            raise ValueError("torquePulse needs a non-zero amplitude_B")
        return self


DisturbanceConfig = Annotated[
    GravityGradientDisturbance
    | DragDisturbance
    | SolarRadiationPressureDisturbance
    | ExternalTorqueDisturbance
    | TorquePulseDisturbance,
    Field(discriminator="type"),
]
"""Discriminated disturbance union for ``[[spacecraft.disturbances]]``."""


EffectorConfig = Annotated[
    ReactionWheelsConfig | ThrustersConfig | MtbConfig | CmgsConfig,
    Field(discriminator="type"),
]
"""Discriminated effector union for ``[[spacecraft.effectors]]``."""
