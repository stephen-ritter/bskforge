#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Articulated bodies: ``[[spacecraft.bodies]]`` and the motors that drive them.

Each entry is one Basilisk state effector named by its class: spinning and
translating bodies, chains of hinged panels, and prescribed-motion bodies moved
by a profiler. Angles are degrees and rates degrees per second in the scenario;
the builder converts them to radians.
"""

from __future__ import annotations

from typing import Annotated, Any, Literal

from pydantic import AfterValidator, Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3
from bskforge.schema.recorder import RecorderConfig
from bskforge.schema.visualization import PartViz


def _inertia(value: Any) -> list[float]:
    """Accept a 3-entry diagonal or a flat row-major 9-entry tensor."""
    values = [float(v) for v in value]
    if len(values) == 3:
        values = [values[0], 0.0, 0.0, 0.0, values[1], 0.0, 0.0, 0.0, values[2]]
    if len(values) != 9:
        raise ValueError("inertia must be 3 diagonal entries or 9 row-major entries")
    if any(values[i] <= 0.0 for i in (0, 4, 8)):
        raise ValueError("inertia diagonal entries must be positive")
    return values


Inertia = Annotated[list[float], AfterValidator(_inertia)]
"""An inertia tensor: 3 diagonal entries or 9 row-major entries [kg m^2]."""


class LinearProfile(ScenarioModel):
    """A ramp from one angle to another: Basilisk's ``hingedBodyLinearProfiler``."""

    start_s: float = Field(ge=0, description="startTime [s]")
    end_s: float = Field(description="endTime [s]")
    start_deg: float = Field(description="startTheta [deg]")
    end_deg: float = Field(description="endTheta [deg]")

    @model_validator(mode="after")
    def _ends_after_start(self) -> LinearProfile:
        if self.end_s <= self.start_s:
            raise ValueError("profile end_s must be after start_s")
        return self


class SunTracking(ScenarioModel):
    """Turn a solar array about its drive axis to face the Sun.

    ``solarArrayReference`` sets the target angle from the vehicle's current
    attitude and the Sun direction; the drive axis is the joint's own axis.

    Attributes:
        normal_B: The array's power-generating face at zero angle, body frame.
    """

    normal_B: Vec3


class MotorSensorConfig(ScenarioModel):
    """``hingedRigidBodyMotorSensor``: what the motor measures of its joint.

    Attributes:
        angle_noise_deg: One-sigma angle noise [deg].
        rate_noise_dps: One-sigma rate noise [deg/s].
        angle_bias_deg: Angle bias [deg].
        rate_bias_dps: Rate bias [deg/s].
        angle_lsb_deg: Angle resolution [deg]; 0 is continuous.
        rate_lsb_dps: Rate resolution [deg/s]; 0 is continuous.
    """

    angle_noise_deg: float = Field(0.0, ge=0)
    rate_noise_dps: float = Field(0.0, ge=0)
    angle_bias_deg: float = 0.0
    rate_bias_dps: float = 0.0
    angle_lsb_deg: float = Field(0.0, ge=0)
    rate_lsb_dps: float = Field(0.0, ge=0)


class MotorConfig(ScenarioModel):
    """A motor that holds a hinge or a one-axis spinning body at a target angle.

    ``hingedRigidBodyMotor`` runs in the dynamics task; setting ``ki`` uses the
    flight-software ``hingedRigidBodyPIDMotor`` instead, which has no torque
    limit. The target is ``angle_deg``, a ramp in ``profile``, or the Sun with
    ``track_sun``. With ``sensor`` the motor acts on the measured joint state.
    """

    kp_Nm_per_rad: float = Field(ge=0, description="K [N m/rad]")
    kd_Nm_s_per_rad: float = Field(0.0, ge=0, description="P [N m s/rad]")
    ki_Nm_per_rad_s: float | None = Field(
        None, ge=0, description="I [N m/(rad s)]; set to use hingedRigidBodyPIDMotor"
    )
    max_torque_Nm: float | None = Field(None, gt=0, description="uMax [N m]")
    angle_deg: float | None = Field(None, description="fixed target angle [deg]")
    profile: LinearProfile | None = None
    track_sun: SunTracking | None = None
    sensor: MotorSensorConfig | None = None
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _one_target(self) -> MotorConfig:
        targets = [self.angle_deg, self.profile, self.track_sun]
        if sum(target is not None for target in targets) != 1:
            raise ValueError(
                "a motor needs exactly one of angle_deg, profile or track_sun"
            )
        if self.ki_Nm_per_rad_s is not None and self.max_torque_Nm is not None:
            raise ValueError(
                "max_torque_Nm needs hingedRigidBodyMotor; drop ki_Nm_per_rad_s"
            )
        return self


class _Body(PassthroughModel):
    """Fields every articulated body has."""

    name: str
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)


class SpinningAxis(ScenarioModel):
    """One rotating stage of a spinning body.

    Attributes:
        location: Joint origin in the parent frame: the body frame for the first
            stage, the previous stage's frame for the next (``r_SB_B`` or ``r_SP_P``).
        sigma_S0P: MRP of the stage frame at zero angle relative to its parent.
    """

    mass_kg: float = Field(gt=0, description="mass [kg]")
    inertia_kg_m2: Inertia = Field(description="ISPntSc_S about the stage CoM [kg m^2]")
    location: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="[m]")
    com_S: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_ScS_S [m]"
    )
    axis_S: Vec3 = Field(default_factory=lambda: [1.0, 0.0, 0.0], description="sHat_S")
    sigma_S0P: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="MRP")
    stiffness_Nm_per_rad: float = Field(0.0, ge=0, description="k [N m/rad]")
    damping_Nm_s_per_rad: float = Field(0.0, ge=0, description="c [N m s/rad]")
    angle_init_deg: float = Field(0.0, description="thetaInit [deg]")
    angle_rate_init_dps: float = Field(0.0, description="thetaDotInit [deg/s]")
    angle_ref_deg: float | None = Field(
        None, description="reference angle the spring pulls toward [deg]"
    )
    locked: bool = Field(False, description="hold the stage fixed (motorLockInMsg)")
    viz: PartViz | None = None


class SpinningBodyOneDOFConfig(_Body):
    """``spinningBodyOneDOFStateEffector``: one rotating stage, maybe on a motor."""

    type: Literal["spinningBodyOneDOF"]
    axis: SpinningAxis
    motor: MotorConfig | None = None


class SpinningBodyTwoDOFConfig(_Body):
    """``spinningBodyTwoDOFStateEffector``: two stages, the second on the first."""

    type: Literal["spinningBodyTwoDOF"]
    axes: list[SpinningAxis] = Field(min_length=2, max_length=2)


class SpinningBodyNDOFConfig(_Body):
    """``spinningBodyNDOFStateEffector``: a chain of rotating stages."""

    type: Literal["spinningBodyNDOF"]
    axes: list[SpinningAxis] = Field(min_length=1)


class TranslatingAxis(ScenarioModel):
    """One sliding stage of a translating body.

    Attributes:
        location: Stage origin at zero offset in the parent frame (``r_F0B_B`` or
            ``r_F0P_P``).
        axis_P: Sliding direction in the parent frame (``fHat_B`` or ``fHat_P``).
        sigma_FP: MRP of the stage frame relative to its parent.
    """

    mass_kg: float = Field(gt=0, description="mass [kg]")
    inertia_kg_m2: Inertia = Field(description="IPntFc_F about the stage CoM [kg m^2]")
    location: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="[m]")
    com_F: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_FcF_F [m]"
    )
    axis_P: Vec3 = Field(default_factory=lambda: [1.0, 0.0, 0.0], description="fHat")
    sigma_FP: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="MRP")
    stiffness_N_per_m: float = Field(0.0, ge=0, description="k [N/m]")
    damping_N_s_per_m: float = Field(0.0, ge=0, description="c [N s/m]")
    offset_init_m: float = Field(0.0, description="rhoInit [m]")
    rate_init_m_s: float = Field(0.0, description="rhoDotInit [m/s]")
    offset_ref_m: float | None = Field(
        None, description="reference offset the spring pulls toward [m]"
    )
    locked: bool = Field(False, description="hold the stage fixed (motorLockInMsg)")
    viz: PartViz | None = None


class LinearTranslationOneDOFConfig(_Body):
    """``linearTranslationOneDOFStateEffector``: one body sliding along an axis."""

    type: Literal["linearTranslationOneDOF"]
    axis: TranslatingAxis


class LinearTranslationNDOFConfig(_Body):
    """``linearTranslationNDOFStateEffector``: a chain of sliding stages."""

    type: Literal["linearTranslationNDOF"]
    axes: list[TranslatingAxis] = Field(min_length=1)


class Panel(ScenarioModel):
    """One panel of a hinged chain: mass, CoM distance from its hinge, spring."""

    mass_kg: float = Field(gt=0, description="mass [kg]")
    com_distance_m: float = Field(ge=0, description="d: hinge to panel CoM [m]")
    inertia_kg_m2: Inertia = Field(description="IPntS_S about the panel CoM [kg m^2]")
    stiffness_Nm_per_rad: float = Field(0.0, ge=0, description="k [N m/rad]")
    damping_Nm_s_per_rad: float = Field(0.0, ge=0, description="c [N m s/rad]")
    angle_init_deg: float = Field(0.0, description="thetaInit [deg]")
    angle_rate_init_dps: float = Field(0.0, description="thetaDotInit [deg/s]")
    viz: PartViz | None = None


class DualHingedRigidBodyConfig(_Body):
    """``dualHingedRigidBodyStateEffector``: a panel on the bus, one on that panel."""

    type: Literal["dualHingedRigidBody"]
    hinge_location_B: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_H1B_B [m]"
    )
    sigma_HB: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="MRP")
    hinge_spacing_m: float = Field(gt=0, description="l1: first hinge to second [m]")
    second_hinge_offset_deg: float = Field(0.0, description="thetaH2S1 [deg]")
    panels: list[Panel] = Field(min_length=2, max_length=2)


class NHingedRigidBodyConfig(_Body):
    """``nHingedRigidBodyStateEffector``: panels end to end on parallel hinges."""

    type: Literal["nHingedRigidBody"]
    hinge_location_B: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_HB_B [m]"
    )
    sigma_HB: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="MRP")
    panels: list[Panel] = Field(min_length=1)


class RotationProfile(ScenarioModel):
    """``prescribedRotation1DOF``: a bang-coast-bang turn about one axis."""

    type: Literal["rotation1DOF"] = "rotation1DOF"
    axis_M: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 1.0], description="rotHat_M"
    )
    angle_init_deg: float = Field(0.0, description="thetaInit [deg]")
    angle_ref_deg: float = Field(description="target angle [deg]")
    max_accel_dps2: float = Field(gt=0, description="thetaDDotMax [deg/s^2]")
    coast_bang_s: float = Field(0.0, ge=0, description="coastOptionBangDuration [s]")
    smoothing_s: float = Field(0.0, ge=0, description="smoothingDuration [s]")


class Rotation2DOFProfile(ScenarioModel):
    """``prescribedRot2DOF``: a turn built from two successive axis rotations."""

    type: Literal["rotation2DOF"]
    axis1_M: Vec3 = Field(description="rotAxis1_M")
    axis2_P1: Vec3 = Field(description="rotAxis2_P1")
    angle1_ref_deg: float = Field(description="first reference angle [deg]")
    angle2_ref_deg: float = Field(description="second reference angle [deg]")
    max_accel_dps2: float = Field(gt=0, description="phiDDotMax [deg/s^2]")


class StepCommand(ScenarioModel):
    """A stepper motor's target angle from ``at`` on."""

    at: float = Field(ge=0, description="time [s]")
    angle_deg: float = Field(description="target angle [deg]")


class StepperProfile(ScenarioModel):
    """``stepperMotor``: whole steps about one axis toward each commanded angle.

    Each step is a bang-bang turn of ``step_angle_deg`` taking ``step_time_s``;
    a new command waits for the step under way to finish.
    """

    type: Literal["stepper"]
    axis_M: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 1.0], description="rotation axis"
    )
    angle_init_deg: float = Field(0.0, description="thetaInit [deg]")
    step_angle_deg: float = Field(gt=0, description="stepAngle [deg]")
    step_time_s: float = Field(gt=0, description="stepTime [s]")
    commands: list[StepCommand] = Field(min_length=1)

    @model_validator(mode="after")
    def _in_order(self) -> StepperProfile:
        times = [command.at for command in self.commands]
        if times != sorted(times):
            raise ValueError("stepper commands run in increasing time")
        return self


class TranslationProfile(ScenarioModel):
    """``prescribedLinearTranslation``: a bang-coast-bang slide along one axis."""

    axis_M: Vec3 = Field(
        default_factory=lambda: [1.0, 0.0, 0.0], description="transHat_M"
    )
    offset_init_m: float = Field(0.0, description="transPosInit [m]")
    offset_ref_m: float = Field(description="target offset [m]")
    max_accel_m_s2: float = Field(gt=0, description="transAccelMax [m/s^2]")
    coast_bang_s: float = Field(0.0, ge=0, description="coastOptionBangDuration [s]")
    smoothing_s: float = Field(0.0, ge=0, description="smoothingDuration [s]")


class PrescribedMotionConfig(_Body):
    """``prescribedMotionStateEffector``: a body moved along a set path on its mount.

    The mount frame M sits at ``mount_location_B`` with attitude ``sigma_MB``;
    ``rotation`` and ``translation`` profile the body's frame P inside it.
    """

    type: Literal["prescribedMotion"]
    mass_kg: float = Field(gt=0, description="mass [kg]")
    inertia_kg_m2: Inertia = Field(description="IPntPc_P about the body CoM [kg m^2]")
    mount_location_B: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_MB_B [m]"
    )
    sigma_MB: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0], description="MRP")
    com_P: Vec3 = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_PcP_P [m]"
    )
    rotation: RotationProfile | Rotation2DOFProfile | StepperProfile | None = None
    translation: TranslationProfile | None = None
    viz: PartViz | None = None


BodyConfig = Annotated[
    SpinningBodyOneDOFConfig
    | SpinningBodyTwoDOFConfig
    | SpinningBodyNDOFConfig
    | LinearTranslationOneDOFConfig
    | LinearTranslationNDOFConfig
    | DualHingedRigidBodyConfig
    | NHingedRigidBodyConfig
    | PrescribedMotionConfig,
    Field(discriminator="type"),
]
"""Discriminated union for ``[[spacecraft.bodies]]``."""


__all__ = [
    "BodyConfig",
    "DualHingedRigidBodyConfig",
    "LinearProfile",
    "LinearTranslationNDOFConfig",
    "LinearTranslationOneDOFConfig",
    "MotorConfig",
    "NHingedRigidBodyConfig",
    "Panel",
    "PrescribedMotionConfig",
    "Rotation2DOFProfile",
    "RotationProfile",
    "SpinningAxis",
    "SpinningBodyNDOFConfig",
    "SpinningBodyOneDOFConfig",
    "SpinningBodyTwoDOFConfig",
    "TranslatingAxis",
    "TranslationProfile",
]
