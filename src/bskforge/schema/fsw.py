#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Flight-software stack models: ``[spacecraft.fsw]``.

Each block names a Basilisk module by ``type``; the builder wires the standard
message graph between them.
"""

from __future__ import annotations

import difflib
import math
from typing import Annotated, Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3, duplicates
from bskforge.schema.opnav import OpNavConfig


# --- Guidance --------------------------------------------------------------
class Inertial3DGuidance(PassthroughModel):
    """Inertial pointing reference: ``type = "inertial3D"``.

    Attributes:
        sigma_R0N: MRP of the reference frame relative to inertial.
    """

    type: Literal["inertial3D"] = "inertial3D"
    sigma_R0N: Vec3 = [0.0, 0.0, 0.0]


class Inertial3DSpinGuidance(PassthroughModel):
    """Spin at a fixed rate from an inertial frame: ``type = "inertial3DSpin"``.

    Attributes:
        sigma_R0N: MRP of the starting reference frame relative to inertial.
        rate_deg_s: Spin rate in the starting frame ``omega_RR0_R0`` [deg/s].
    """

    type: Literal["inertial3DSpin"] = "inertial3DSpin"
    sigma_R0N: Vec3 = [0.0, 0.0, 0.0]
    rate_deg_s: Vec3


class OpNavPointGuidance(PassthroughModel):
    """Point the camera at the optical-navigation target: ``type = "opNavPoint"``.

    ``opNavPoint`` turns ``align_axis_C`` onto the body seen in the frames of
    ``[spacecraft.fsw.opnav]``; with no recent sighting it searches by spinning
    at ``search_rate_deg_s``.

    Attributes:
        align_axis_C: Camera-frame axis to point at the body.
        search_rate_deg_s: Body rates of the search [deg/s].
        timeout_s: Seconds without a sighting before the search begins.
    """

    type: Literal["opNavPoint"] = "opNavPoint"
    align_axis_C: Vec3 = [0.0, 0.0, 1.0]
    search_rate_deg_s: Vec3 = [0.06, 0.0, -0.06]
    timeout_s: float = Field(100.0, gt=0)


class VelocityPointGuidance(PassthroughModel):
    """Velocity (ram) pointing: ``type = "velocityPoint"``.

    Points the mission axis along the velocity vector of the orbit.
    """

    type: Literal["velocityPoint"] = "velocityPoint"
    mu: float | None = Field(
        None,
        gt=0,
        description="Central-body gravitational parameter "
        "[m^3/s^2]; taken from the world's central body when unset",
    )


class HillPointGuidance(PassthroughModel):
    """LVLH (nadir) pointing: ``type = "hillPoint"``."""

    type: Literal["hillPoint"] = "hillPoint"


class SunSafePointGuidance(PassthroughModel):
    """Sun-safe pointing: ``type = "sunSafePoint"``.

    Steers ``sun_axis_B`` at the sun, optionally spinning about the
    sunline. The sun direction comes from the vehicle's navigation state
    and the ``[world]`` sun ephemeris; the module output feeds the control
    law directly (it emits a tracking error, not a reference frame).
    """

    type: Literal["sunSafePoint"] = "sunSafePoint"
    sun_axis_B: Vec3 = [1.0, 0.0, 0.0]
    spin_rate: float = Field(
        0.0, description="Spin about the sunline [rad/s] when the sun is not visible"
    )


class LocationPointingGuidance(PassthroughModel):
    """Ground/body/target pointing: ``type = "locationPointing"``.

    Exactly one target: ``target_body`` (another gravity body),
    ``target_latlon`` (a point fixed on the central body, requiring
    SPICE planet orientation), ``target_position_N`` (a fixed inertial
    position) or ``target_strip`` (the moving point of a ``[[strip]]``).
    """

    type: Literal["locationPointing"] = "locationPointing"
    target_body: str | None = None
    target_latlon: list[float] | None = Field(
        None,
        description="[latitude, longitude, elevation] [deg, deg, m] "
        "on the central body",
    )
    target_position_N: Vec3 | None = None
    target_strip: str | None = None
    point_axis_B: Vec3 = [1.0, 0.0, 0.0]
    scan_axis_B: Vec3 = [0.0, 1.0, 0.0]

    @model_validator(mode="after")
    def _one_target(self) -> LocationPointingGuidance:
        targets = [
            self.target_body is not None,
            self.target_latlon is not None,
            self.target_position_N is not None,
            self.target_strip is not None,
        ]
        if sum(targets) != 1:
            raise ValueError(
                "locationPointing needs exactly one of target_body, "
                "target_latlon, target_position_N or target_strip"
            )
        if self.target_latlon is not None and len(self.target_latlon) != 3:
            raise ValueError("target_latlon is [lat_deg, lon_deg, elev_m]")
        return self


class VehiclePointGuidance(PassthroughModel):
    """Point at another vehicle: ``type = "vehiclePoint"``.

    The reference follows the target vehicle's navigation state.

    Attributes:
        target: Name of the vehicle to hold on the boresight.
        point_axis_B: Body axis that carries the sightline.
        scan_axis_B: Body axis that fixes roll about the sightline.
    """

    type: Literal["vehiclePoint"] = "vehiclePoint"
    target: str
    point_axis_B: Vec3 = [0.0, 0.0, -1.0]
    scan_axis_B: Vec3 = [0.0, 1.0, 0.0]

    @model_validator(mode="after")
    def _axes_define_a_frame(self) -> VehiclePointGuidance:
        """Reject axes that leave roll about the sightline undefined."""
        norms = [
            math.sqrt(sum(coef * coef for coef in axis))
            for axis in (self.point_axis_B, self.scan_axis_B)
        ]
        if any(norm == 0.0 for norm in norms):
            raise ValueError(
                "vehiclePoint: point_axis_B and scan_axis_B must be non-zero vectors"
            )
        point, scan = self.point_axis_B, self.scan_axis_B
        cross = [
            point[1] * scan[2] - point[2] * scan[1],
            point[2] * scan[0] - point[0] * scan[2],
            point[0] * scan[1] - point[1] * scan[0],
        ]
        if math.sqrt(sum(coef * coef for coef in cross)) < 1e-9 * norms[0] * norms[1]:
            raise ValueError(
                "vehiclePoint: point_axis_B and scan_axis_B are parallel, so they "
                "cannot define roll about the sightline"
            )
        return self


class CelestialTwoBodyPointGuidance(PassthroughModel):
    """Two-body constrained pointing: ``type = "celestialTwoBodyPoint"``.

    Points at ``target_body`` while keeping the ``constraint_body`` (the
    sun by default) in a safe cone; both bodies need SPICE ephemerides.
    """

    type: Literal["celestialTwoBodyPoint"] = "celestialTwoBodyPoint"
    target_body: str
    constraint_body: str = "sun"


class WaypointReferenceGuidance(PassthroughModel):
    """File-driven attitude timeline: ``type = "waypointReference"``.

    Attributes:
        waypoint_file: CSV/TXT with columns time, attitude, rate and
            angular acceleration per row (relative paths resolve against
            the scenario file's directory).
        delimiter: Column separator.
        attitude_type: 0 = MRP, 1 = quaternion (w, x, y, z),
            2 = quaternion (x, y, z, w).
        reference_frame: Rates/accelerations expressed in the reference
            frame (True) or the inertial frame (False).
        header_lines: Rows to skip at the top of the file.
    """

    type: Literal["waypointReference"] = "waypointReference"
    waypoint_file: str
    delimiter: str = ","
    attitude_type: Literal[0, 1, 2] = 0
    reference_frame: bool = False
    header_lines: int = Field(0, ge=0)


class DockAlignGuidance(PassthroughModel):
    """Hold the docked attitude toward a joint's parent: ``type = "dockAlign"``.

    The reference is the parent's attitude turned by the joint's
    ``sigma_child_parent``, turning at the parent's rate. Both are read from the
    parent's state, or from the sensor of a ``dock`` translation on the same joint
    with ``sensor_attitude``. The vehicle is the joint's child.

    Attributes:
        constraint: The ``[[constraints]]`` joint to dock with.
    """

    type: Literal["dockAlign"] = "dockAlign"
    constraint: str


class SolarArrayPointGuidance(PassthroughModel):
    """Point one axis and keep the arrays sunlit: ``type = "solarArrayPoint"``.

    ``oneAxisSolarArrayPoint`` aligns ``heading_B`` with ``heading_N`` or the
    direction to ``target_body``, and turns about it so the array drive axis
    ``array_axis_B`` is as near perpendicular to the Sun as it can be. The Sun
    direction comes from the vehicle's ``simpleNav``.

    Attributes:
        heading_B: Body axis to point.
        heading_N: Fixed inertial direction to point it at.
        target_body: Gravity body to point it at, instead of ``heading_N``.
        array_axis_B: Solar-array drive axis.
        array_normal_B: Body axis kept nearest the Sun when two attitudes fit.
        priority: ``"heading"`` holds the heading exactly; ``"array"`` holds
            the array drive perpendicular to the Sun.
    """

    type: Literal["solarArrayPoint"] = "solarArrayPoint"
    heading_B: Vec3 = [0.0, 0.0, 1.0]
    heading_N: Vec3 | None = None
    target_body: str | None = None
    array_axis_B: Vec3 = [0.0, 1.0, 0.0]
    array_normal_B: Vec3 | None = None
    priority: Literal["heading", "array"] = "heading"

    @model_validator(mode="after")
    def _one_target(self) -> SolarArrayPointGuidance:
        if (self.heading_N is None) == (self.target_body is None):
            raise ValueError("solarArrayPoint needs one of heading_N or target_body")
        return self


class SlewBoresight(PassthroughModel):
    """A body direction and the half-angle it keeps out of or inside a zone.

    Attributes:
        boresight_B: Instrument boresight in the body frame.
        fov_deg: Half-angle of the zone around the body's direction [deg].
    """

    boresight_B: Vec3
    fov_deg: float = Field(gt=0, lt=180)


class SlewZone(PassthroughModel):
    """A celestial body and the boresights its zone constrains.

    Attributes:
        body: ``sun``, or another body with an ephemeris.
        boresights: Up to ten body directions.
    """

    body: str = "sun"
    boresights: list[SlewBoresight] = Field(min_length=1, max_length=10)


class ConstrainedSlewGuidance(PassthroughModel):
    """A planned slew around keep-out and keep-in zones: ``type = "constrainedSlew"``.

    ``constrainedAttitudeManeuver`` searches a grid of attitudes for a path from
    the attitude at ``at`` to ``sigma_BN_goal`` that keeps every ``keep_out``
    boresight outside its zone and one ``keep_in`` boresight inside, then
    splines it. Before ``at`` the reference holds the starting attitude; after
    the path it holds the goal. Only the grid points are checked against the
    zones; a finer ``grid`` lowers the chance the spline cuts a corner.

    Attributes:
        at: When the slew starts [s].
        sigma_BN_goal: Attitude at the end of the slew.
        omega_BN_B_goal: Body rate at the end of the slew [rad/s].
        avg_rate_deg_s: Average rate along the path [deg/s].
        grid: Grid points per MRP axis.
        cost: ``distance`` (fast search for a short path), ``shortest`` (the
            grid's shortest path, a longer search) or ``effort`` (least torque).
        spline: ``interpolate`` through the path or ``approximate`` it.
    """

    type: Literal["constrainedSlew"] = "constrainedSlew"
    at: float = Field(0.0, ge=0)
    sigma_BN_goal: Vec3
    omega_BN_B_goal: Vec3 = [0.0, 0.0, 0.0]
    avg_rate_deg_s: float = Field(1.0, gt=0)
    grid: int = Field(7, ge=3, le=15)
    cost: Literal["distance", "shortest", "effort"] = "distance"
    spline: Literal["interpolate", "approximate"] = "interpolate"
    keep_out: SlewZone | None = None
    keep_in: SlewZone | None = None


class SpacecraftPointingGuidance(PassthroughModel):
    """Point a body axis at another vehicle: ``type = "spacecraftPointing"``.

    ``spacecraftPointing`` aligns ``alignment_B`` with the line to ``target``
    and feeds forward the line's rate.

    Attributes:
        target: Vehicle to point at.
        alignment_B: Body axis that points at it.
    """

    type: Literal["spacecraftPointing"] = "spacecraftPointing"
    target: str
    alignment_B: Vec3 = [1.0, 0.0, 0.0]


class HillToAttRefGuidance(PassthroughModel):
    """Attitude from the state relative to a chief: ``type = "hillToAttRef"``.

    ``hillToAttRef`` turns the Hill-frame position and velocity relative to
    ``chief`` into an attitude offset from ``sigma_R0N`` through ``gain``, so
    drag or SRP area steers the formation.

    Attributes:
        chief: Vehicle whose Hill frame the state is in.
        gain: 3x6 matrix from the Hill state to the MRP offset.
        sigma_R0N: Inertial attitude the offset is applied to.
        mrp_limit: Largest magnitude of each offset component.
    """

    type: Literal["hillToAttRef"] = "hillToAttRef"
    chief: str
    gain: list[list[float]]
    sigma_R0N: Vec3 = [0.0, 0.0, 0.0]
    mrp_limit: float = Field(0.2, gt=0)

    @model_validator(mode="after")
    def _three_by_six(self) -> HillToAttRefGuidance:
        if len(self.gain) != 3 or any(len(row) != 6 for row in self.gain):
            raise ValueError("hillToAttRef gain is 3 rows of 6")
        return self


GuidanceConfig = Annotated[
    Inertial3DGuidance
    | Inertial3DSpinGuidance
    | OpNavPointGuidance
    | VelocityPointGuidance
    | HillPointGuidance
    | SunSafePointGuidance
    | LocationPointingGuidance
    | VehiclePointGuidance
    | CelestialTwoBodyPointGuidance
    | WaypointReferenceGuidance
    | DockAlignGuidance
    | SolarArrayPointGuidance
    | ConstrainedSlewGuidance
    | SpacecraftPointingGuidance
    | HillToAttRefGuidance,
    Field(discriminator="type"),
]


class MrpRotationReference(PassthroughModel):
    """Turn the reference by a set MRP and rate: ``type = "mrpRotation"``.

    Attributes:
        sigma_RR0: Starting rotation from the guidance's frame.
        omega_RR0_R: Rotation rate relative to it, in the new frame [rad/s].
    """

    type: Literal["mrpRotation"] = "mrpRotation"
    sigma_RR0: Vec3 = [0.0, 0.0, 0.0]
    omega_RR0_R: Vec3 = [0.0, 0.0, 0.0]


class RasterLeg(PassthroughModel):
    """One leg of a raster: start angles, rates and how long it lasts.

    Attributes:
        angles_deg: Yaw, pitch and roll at the start of the leg.
        rates_dps: Their rates during the leg [deg/s].
        duration_s: Length of the leg [s].
    """

    angles_deg: Vec3
    rates_dps: Vec3 = [0.0, 0.0, 0.0]
    duration_s: float = Field(gt=0)


class EulerRotationReference(PassthroughModel):
    """Turn the reference by 3-2-1 Euler angles: ``type = "eulerRotation"``.

    With ``raster``, ``rasterManager`` restarts the angles and rates at each
    leg and cycles through the legs; ``angles_deg`` and ``rates_dps`` then
    apply to no leg.

    Attributes:
        angles_deg: Starting yaw, pitch and roll from the guidance's frame.
        rates_dps: Their rates [deg/s].
        raster: Up to 36 legs flown in order and repeated.
    """

    type: Literal["eulerRotation"] = "eulerRotation"
    angles_deg: Vec3 = [0.0, 0.0, 0.0]
    rates_dps: Vec3 = [0.0, 0.0, 0.0]
    raster: list[RasterLeg] = Field(default_factory=list, max_length=36)


ReferenceRotationConfig = Annotated[
    MrpRotationReference | EulerRotationReference, Field(discriminator="type")
]


class TorqueFilterConfig(PassthroughModel):
    """Low-pass filter on the commanded torque: ``[spacecraft.fsw.torque_filter]``.

    Attributes:
        cutoff_hz: Second-order cut-off frequency [Hz], below the FSW Nyquist.
    """

    cutoff_hz: float = Field(gt=0, description="cut-off frequency [Hz]")


#: Guidance types whose module gives the tracking error rather than a reference.
GUIDANCE_ERROR_TYPES = frozenset({"sunSafePoint"})

#: Kinds of runtime guidance parameter: a 3-vector, a number, or a vehicle name.
ParameterKind = Literal["vec3", "float", "vehicle"]


def runtime_parameters(guidance: GuidanceConfig) -> dict[str, ParameterKind]:
    """Return the parameters a mode with this guidance can change while flying."""
    if isinstance(guidance, Inertial3DGuidance):
        return {"sigma_R0N": "vec3"}
    if isinstance(guidance, LocationPointingGuidance):
        if guidance.target_latlon is not None:
            return {"lat": "float", "lon": "float", "alt": "float"}
        if guidance.target_position_N is not None:
            return {"target_position_N": "vec3"}
        return {}
    if isinstance(guidance, VehiclePointGuidance):
        return {"target": "vehicle"}
    return {}


def did_you_mean(name: str, options: list[str]) -> str:
    """Return `` (did you mean 'x'?)`` for the closest option, or an empty string."""
    close = difflib.get_close_matches(name, options, n=1, cutoff=0.5)
    return f" (did you mean {close[0]!r}?)" if close else ""


class FswMode(ScenarioModel):
    """``[[spacecraft.fsw.modes]]``: a named pointing mode and its guidance.

    Every mode's guidance module is built at start; the active mode's output
    feeds the one tracking-error and control chain.

    Attributes:
        name: Mode name: lowercase letters, digits and ``_``.
        guidance: The guidance block, as ``[spacecraft.fsw.guidance]`` takes it.
    """

    name: str = Field(
        pattern=r"^[a-z][a-z0-9_]*$",
        description="Lowercase letters, digits and _",
    )
    guidance: GuidanceConfig = Field(
        description="Guidance block; runtime parameters depend on its type"
    )


# --- Estimator -------------------------------------------------------------
class NavigationErrors(ScenarioModel):
    """Errors on a vehicle's own navigation: ``[spacecraft.fsw.estimator.errors]``.

    An offset is constant, a drift is a Gauss-Markov error with ``drift_time_s``, and
    jitter and noise are new each FSW step. Sigmas are per axis.

    Attributes:
        attitude_offset_deg: Constant attitude error, a body-frame rotation vector.
        attitude_drift_deg: Sigma of the attitude's drift.
        attitude_jitter_deg: Sigma of the attitude's jitter.
        rate_offset_degps: Constant body rate error.
        rate_noise_degps: Sigma of the body rate's noise.
        accel_scale: Share by which the measured velocity change is too large.
        accel_noise_mps: Sigma of the measured velocity change over one second.
        position_drift_m: Sigma of the position's drift, inertial axes.
        velocity_drift_mps: Sigma of the velocity's drift, inertial axes.
        drift_time_s: Correlation time of the drifts.
        rng_seed: Noise seed; the fixed default keeps the noise independent of the
            vehicle name.
    """

    attitude_offset_deg: Vec3 = [0.0, 0.0, 0.0]
    attitude_drift_deg: float = Field(0.0, ge=0, description="Attitude drift [deg]")
    attitude_jitter_deg: float = Field(0.0, ge=0, description="Attitude jitter [deg]")
    rate_offset_degps: Vec3 = [0.0, 0.0, 0.0]
    rate_noise_degps: float = Field(0.0, ge=0, description="Rate noise [deg/s]")
    accel_scale: float = Field(0.0, gt=-1, description="Velocity change scale error")
    accel_noise_mps: float = Field(0.0, ge=0, description="Noise in one second [m/s]")
    position_drift_m: float = Field(0.0, ge=0, description="Position drift [m]")
    velocity_drift_mps: float = Field(0.0, ge=0, description="Velocity drift [m/s]")
    drift_time_s: float = Field(300.0, gt=0, description="Drift correlation time [s]")
    rng_seed: int = Field(0x4E4156, ge=1, description="Noise RNG seed")


class SimpleNavEstimator(PassthroughModel):
    """The vehicle's true state, with ``errors`` if given: ``type = "simpleNav"``.

    Attributes:
        errors: Errors on the attitude, rate, position and velocity that flight
            software reads. With them, a ``dock`` approach and a ``relativeNav`` sensor
            read this navigation in place of the vehicle's true state.
    """

    type: Literal["simpleNav"] = "simpleNav"
    errors: NavigationErrors | None = None


class InertialUkfEstimator(PassthroughModel):
    """Star-tracker inertial unscented Kalman filter: ``type = "inertialUKF"``.

    Estimates attitude and body rate from the vehicle's star trackers.

    Attributes:
        st_sensors: Star-tracker sensor names to fuse; all when empty.
        process_noise_att: Attitude process-noise sigma [rad].
        process_noise_rate: Body-rate process-noise sigma [rad/s].
        covar_init_att: Initial attitude covariance (variance).
        covar_init_rate: Initial rate covariance (variance).
        switch_mag: Measurement switch threshold on the MRP error norm.
    """

    type: Literal["inertialUKF"] = "inertialUKF"
    st_sensors: list[str] = Field(default_factory=list)
    measurement_noise: float = Field(
        0.00017, gt=0, description="ST attitude measurement sigma [rad]"
    )
    process_noise_att: float = Field(0.0017, gt=0)
    process_noise_rate: float = Field(0.00017, gt=0)
    covar_init_att: float = Field(0.04, gt=0)
    covar_init_rate: float = Field(0.0001, gt=0)
    switch_mag: float = Field(1.2, gt=0)
    alpha: float = Field(0.02, gt=0, description="UKF spread parameter")
    beta: float = Field(2.0, gt=0, description="UKF prior distribution knob")
    kappa: float = Field(0.0, ge=0, description="UKF secondary scaling")


class CssWlsEstEstimator(PassthroughModel):
    """CSS weighted-least-squares sunline estimator: ``type = "cssWlsEst"``."""

    type: Literal["cssWlsEst"] = "cssWlsEst"
    cluster: str = "css"
    use_weights: bool | None = None


#: Sun-line filters and the size of their state.
SUNLINE_FILTERS = {
    "sunlineSuKF": 6,
    "sunlineUKF": 6,
    "sunlineEKF": 6,
    "sunlineSEKF": 5,
    "okeefeEKF": 3,
}


class SunlineFilterEstimator(PassthroughModel):
    """A CSS sun-line filter, by ``type``: one of ``SUNLINE_FILTERS``.

    ``sunlineSuKF``, ``sunlineUKF``, ``sunlineEKF``, ``sunlineSEKF`` and
    ``okeefeEKF`` each estimate the body-frame sun direction from a CSS cluster; the
    Kalman filters switch to a linearised update while the residuals exceed
    ``ekf_switch``.

    Attributes:
        measurement_noise: CSS measurement sigma, cosine units.
        process_noise: Process sigma; unset takes the filter's default.
        sensor_threshold: Least CSS reading used; unset is five sigma.
        ekf_switch: EKF residual switch (EKF, SEKF and O'Keefe filters).
        initial_sunline_B: Starting sun direction estimate.
    """

    type: Literal["sunlineSuKF", "sunlineUKF", "sunlineEKF", "sunlineSEKF", "okeefeEKF"]
    cluster: str = "css"
    measurement_noise: float = Field(0.017, gt=0, description="CSS sigma [-]")
    process_noise: float | None = Field(None, gt=0, description="Process sigma")
    sensor_threshold: float | None = Field(None, ge=0)
    ekf_switch: float = Field(5.0, gt=0)
    initial_sunline_B: Vec3 = [1.0, 0.1, 0.0]


#: Estimators that give the Sun direction in the body frame and no attitude.
SUN_DIRECTION_ESTIMATORS = frozenset({"cssWlsEst", *SUNLINE_FILTERS})


EstimatorConfig = Annotated[
    SimpleNavEstimator
    | InertialUkfEstimator
    | CssWlsEstEstimator
    | SunlineFilterEstimator,
    Field(discriminator="type"),
]


# --- Control ---------------------------------------------------------------
def _integral_limit(ki: float, explicit: float | None) -> float:
    """Return ``explicit`` if set, else ``0.2 / ki``; zero when ``ki <= 0``."""
    if explicit is not None:
        return explicit
    if ki <= 0:
        return 0.0
    return 2.0 / ki * 0.1


class MrpFeedbackControl(PassthroughModel):
    """MRP feedback attitude control: ``type = "mrpFeedback"``.

    Attributes:
        k: Proportional gain on the attitude error MRP.
        p: Proportional gain on the rate error.
        ki: Integral gain (negative disables integral action).
        integral_limit: Integral-term saturation; auto-derived when unset.
        known_torque: Feed-forward torque cancellation ``knownTorquePntB_B``.
    """

    type: Literal["mrpFeedback"] = "mrpFeedback"
    k: float = 3.5
    p: float = 30.0
    ki: float = -1.0
    integral_limit: float | None = Field(None, gt=0)
    known_torque: Vec3 = [0.0, 0.0, 0.0]

    def resolved_integral_limit(self) -> float:
        """Return the explicit limit, or derive it from ``ki``."""
        return _integral_limit(self.ki, self.integral_limit)


class MrpPdControl(PassthroughModel):
    """MRP + rate PD control: ``type = "mrpPD"``.

    PD control law with no integral action.
    """

    type: Literal["mrpPD"] = "mrpPD"
    k: float = Field(3.5, description="Position gain on sigma_eb")
    p: float = Field(30.0, description="Rate gain on omega_bn")
    known_torque: Vec3 = [0.0, 0.0, 0.0]


class MrpPdRustControl(MrpPdControl):
    """The ``mrpPD`` law in Basilisk's Rust build: ``type = "mrpPDRust"``."""

    type: Literal["mrpPDRust"] = "mrpPDRust"  # ty: ignore


class RateServoControl(PassthroughModel):
    """Steering + rate-servo control: ``type = "rateServo"``.

    Chains ``mrpSteering`` (generates a rate command bounded by
    ``max_rate``) into ``rateServoFullNonlinear`` (PI rate tracking with
    wheel-space decomposition when wheels are configured).
    """

    type: Literal["rateServo"] = "rateServo"
    p: float = 150.0
    ki: float = 0.01
    integral_limit: float | None = Field(None, gt=0)
    known_torque: Vec3 = [0.0, 0.0, 0.0]
    max_rate: float = Field(0.005, gt=0, description="Steering rate limit [rad/s]")
    steering: Literal["mrp", "prv"] = Field(
        "mrp", description="mrpSteering or prvSteering"
    )
    steering_k1: float = Field(
        1.0, description="mrpSteering linear gain K1 on the error MRP"
    )
    steering_k3: float = Field(
        0.0, description="mrpSteering cubic gain K3 on the error MRP"
    )

    def resolved_integral_limit(self) -> float:
        """Return the explicit limit, or derive it from ``ki``."""
        return _integral_limit(self.ki, self.integral_limit)


ControlConfig = Annotated[
    MrpFeedbackControl | MrpPdControl | MrpPdRustControl | RateServoControl,
    Field(discriminator="type"),
]


# --- Translation -----------------------------------------------------------
class HillFrameRelativeTranslation(PassthroughModel):
    """Hold a point in another vehicle's Hill frame: ``type = "hillFrameRelative"``.

    Uses Basilisk's ``hillFrameRelativeControl``. ``authority = "pulses"`` fires
    the declared thrusters and drains the tank; ``"ideal"`` applies the force
    directly and consumes no propellant.

    Attributes:
        target: Vehicle whose Hill frame is the reference.
        hold_H: Hold point in that frame [m].
        hold_v_H: Relative velocity at the hold point [m/s].
        p: Rate gain; damping ratio is ``p / (2 * sqrt(k))``.
        period: Seconds between hold decisions; the command is held between them.
        outer_m: Position error above which the hold re-arms after ``inner_m``.
        mu: Central-body gravitational parameter; taken from the world when unset.
    """

    type: Literal["hillFrameRelative"] = "hillFrameRelative"
    target: str
    hold_H: Vec3 = [0.0, 0.0, 0.0]
    hold_v_H: Vec3 = [0.0, 0.0, 0.0]
    k: float = Field(1.0e-4, gt=0, description="position gain [1/s^2]")
    p: float = Field(2.0e-2, gt=0, description="rate gain [1/s]")
    period: float = Field(10.0, gt=0, description="hold decision interval [s]")
    inner_m: float = Field(0.5, ge=0, description="no force inside this [m]")
    outer_m: float = Field(1.0, ge=0, description="re-arm above this [m]")
    max_force: float | None = Field(None, gt=0, description="force ceiling [N]")
    authority: Literal["pulses", "ideal"] = "pulses"
    mu: float | None = Field(None, gt=0, description="central-body mu [m^3/s^2]")

    @model_validator(mode="after")
    def _deadband_has_a_band(self) -> HillFrameRelativeTranslation:
        """Reject an inner bound above the outer bound."""
        if self.inner_m > self.outer_m:
            raise ValueError(
                f"hillFrameRelative: inner bound {self.inner_m:g} m is outside "
                f"the outer bound {self.outer_m:g} m"
            )
        return self


class DockTranslation(PassthroughModel):
    """Fly a joint's child to its port and in: ``type = "dock"``.

    The vehicle holds ``standoff_m`` out from the parent's port along
    ``approach_axis_B``, then from ``approach_at_s`` closes at
    ``closing_speed`` until its port reaches the parent's, where the joint's
    capture closes it. ``hillFrameRelativeControl`` follows the moving point
    in the parent's Hill frame and applies an ideal force. It stops while the
    joint holds; after a release it backs out to the standoff and holds while
    capture is disarmed, and closes again once re-armed. Pair it with
    ``dockAlign`` guidance.

    ``authority = "pulses"`` flies the approach on the declared thrusters: every
    ``period`` seconds it fires the velocity change that puts the vehicle where
    it should be next, from the Clohessy-Wiltshire equations, and coasts on its
    orbit between. It reaches the standoff at ``transfer_speed``, stays within
    ``hold_m`` of it, and backs out to try again if it passes the port
    uncaptured. With ``sensor`` it steers on that sensor's estimate: it waits
    for one before its first pulse, and one that is lost for longer than the
    sensor carries it sends the vehicle back to its standoff, where it waits for
    the sensor.

    Attributes:
        constraint: The ``[[constraints]]`` joint to dock with; the vehicle
            is its child.
        standoff_m: Hold distance out from the parent's port.
        closing_speed: Approach speed from the standoff to the port.
        approach_at_s: Time the approach leaves the standoff.
        approach_axis_B: Direction out of the parent's port, parent body
            frame; along ``parent_point_B`` when unset.
        k: Position gain.
        p: Rate gain; damping ratio is ``p / (2 * sqrt(k))``.
        max_force: Force ceiling.
        mu: Central-body gravitational parameter; taken from the world when unset.
        authority: ``"ideal"`` applies the control force directly; ``"pulses"``
            fires the declared thrusters and drains the tank. ``k``, ``p``,
            ``max_force`` and ``mu`` shape the ideal force only;
            ``transfer_speed``, ``period`` and ``hold_m`` the pulses only.
        transfer_speed: Average speed to the standoff and of a retreat to it.
        period: Seconds between firing decisions.
        hold_m: Drift from the aim point that calls for a pulse.
        sensor: What to steer on: a ``relativeNav`` sensor on the joint's parent,
            or one of the vehicle's ``modules`` with that sensor's ``relOutMsg`` and
            ``statusOutMsg``; the vehicles' true states when unset. Pulses only.
        sensor_attitude: Take the parent's attitude from ``sensor`` too, a module with
            ``attOutMsg`` and ``attStatusOutMsg``, for the approach and for
            ``dockAlign`` on the same joint. The approach closes only while it is
            usable. The true attitude when false.
        planned_sigma_PH: Attitude the parent is meant to hold in its Hill frame,
            which stands in until ``sensor`` has a usable one.
    """

    type: Literal["dock"] = "dock"
    constraint: str
    standoff_m: float = Field(10.0, ge=0, description="Standoff distance [m]")
    closing_speed: float = Field(0.02, gt=0, description="Approach speed [m/s]")
    approach_at_s: float = Field(0.0, ge=0, description="Approach start [s]")
    approach_axis_B: Vec3 | None = None
    k: float = Field(4.0e-3, gt=0, description="position gain [1/s^2]")
    p: float = Field(0.13, gt=0, description="rate gain [1/s]")
    max_force: float | None = Field(None, gt=0, description="force ceiling [N]")
    mu: float | None = Field(None, gt=0, description="central-body mu [m^3/s^2]")
    authority: Literal["ideal", "pulses"] = "ideal"
    transfer_speed: float = Field(0.1, gt=0, description="Speed to the standoff [m/s]")
    period: float = Field(10.0, gt=0, description="Firing decision interval [s]")
    hold_m: float = Field(0.3, gt=0, description="Drift allowed at the standoff [m]")
    sensor: str | None = None
    sensor_attitude: bool = False
    planned_sigma_PH: Vec3 = [0.0, 0.0, 0.0]

    @model_validator(mode="after")
    def _attitude_needs_a_sensor(self) -> DockTranslation:
        """Reject an attitude taken from a sensor that is not named."""
        if self.sensor_attitude and self.sensor is None:
            raise ValueError("dock: sensor_attitude needs a sensor")
        return self


class MeanOeFeedbackTranslation(PassthroughModel):
    """Hold a mean-element offset from another vehicle: ``type = "meanOEFeedback"``.

    Basilisk's ``meanOEFeedback`` applies an ideal inertial force, from J2 mean
    elements, that drives the difference to ``target_difference``.

    Attributes:
        target: Vehicle whose elements are the reference.
        elements: ``classic`` (a, e, i, RAAN, argument of periapsis, mean
            anomaly) or ``equinoctial``.
        target_difference: Wanted mean-element difference; ``a`` is divided by
            the target's ``a`` and angles are in radians.
        gain: Diagonal feedback gain.
        j2: Central body's J2; Basilisk's constant for a planet when unset.
        radius: Central body's equatorial radius; the planet's when unset.
    """

    type: Literal["meanOEFeedback"] = "meanOEFeedback"
    target: str
    elements: Literal["classic", "equinoctial"] = "classic"
    target_difference: list[float] = Field(min_length=6, max_length=6)
    gain: float = Field(1.0e7, gt=0)
    j2: float | None = Field(None, ge=0)
    radius: float | None = Field(None, gt=0, description="equatorial radius [m]")
    mu: float | None = Field(None, gt=0, description="central-body mu [m^3/s^2]")


class SmallBodyWaypoint(PassthroughModel):
    """A point near a small body, held from ``at`` until the next waypoint.

    Attributes:
        at: When the vehicle starts for this waypoint [s].
        position_O: Position in the body's Hill frame [m].
        velocity_O: Velocity relative to the body, in its Hill frame [m/s].
    """

    at: float = Field(ge=0)
    position_O: Vec3
    velocity_O: Vec3 = [0.0, 0.0, 0.0]


class SmallBodyWaypointTranslation(PassthroughModel):
    """Fly between points near a small body: ``type = "smallBodyWaypoint"``.

    ``smallBodyWaypointFeedback`` applies an ideal body-frame force, a
    Lyapunov law that models the body's point-mass gravity, solar gravity and
    SRP, toward the active waypoint. The Hill frame ``O`` has its first axis
    from the Sun to the body and its third along the body's orbit normal.

    Attributes:
        body: The small body, a gravity body with an ephemeris.
        waypoints: Points flown in time order.
        position_gain: Diagonal position gain.
        velocity_gain: Diagonal velocity gain.
        area_m2: Area the law's SRP model sees [m^2].
    """

    type: Literal["smallBodyWaypoint"] = "smallBodyWaypoint"
    body: str
    waypoints: list[SmallBodyWaypoint] = Field(min_length=1)
    position_gain: float = Field(5.0e-4, gt=0)
    velocity_gain: float = Field(1.0, gt=0)
    area_m2: float = Field(1.0, gt=0)

    @model_validator(mode="after")
    def _in_order(self) -> SmallBodyWaypointTranslation:
        times = [w.at for w in self.waypoints]
        if times != sorted(times) or len(set(times)) != len(times):
            raise ValueError(f"waypoints run in increasing time, saw {times}")
        return self


class ArcApproach(ScenarioModel):
    """A half circle around the target, then a straight approach and a hold.

    ``arcLineHoldRef`` starts at ``radius_m`` on the target's inertial +y side
    and circles in the plane tilted 45 deg about y to its -y side, blends to
    ``blend_y_m`` on the y axis, slows to ``hold_y_m`` and stays there. Positions
    are relative to the target, in the inertial frame, from the start of the run.

    Attributes:
        radius_m: Radius of the arc.
        blend_y_m: Where on the y axis the blend ends.
        hold_y_m: Where on the y axis the vehicle holds.
        circle_s: Seconds on the arc.
        blend_s: Seconds from the arc to ``blend_y_m``.
        line_s: Seconds from ``blend_y_m`` to ``hold_y_m``.
    """

    radius_m: float = Field(gt=0)
    blend_y_m: float
    hold_y_m: float
    circle_s: float = Field(ge=0)
    blend_s: float = Field(gt=0)
    line_s: float = Field(gt=0)


class InertialCartFeedbackTranslation(PassthroughModel):
    """Track a point fixed to another vehicle: ``type = "inertialCartFeedback"``.

    ``inertialCartFeedback`` applies an ideal inertial force that cancels the
    central body's point-mass gravity, adds the reference's acceleration and
    feeds back the position and velocity error. The reference sits at
    ``offset_N`` from ``target`` and moves with it.

    Attributes:
        target: Vehicle the reference moves with.
        offset_N: Reference position relative to the target, inertial [m].
        approach: Path about the target that the reference flies, in place of
            ``offset_N``.
        k: Position gain [N/m].
        p: Velocity gain [N*s/m].
    """

    type: Literal["inertialCartFeedback"] = "inertialCartFeedback"
    target: str
    offset_N: Vec3 = [0.0, 0.0, 0.0]
    approach: ArcApproach | None = None
    k: float = Field(1.0, gt=0)
    p: float = Field(30.0, gt=0)

    @model_validator(mode="after")
    def _one_reference(self) -> InertialCartFeedbackTranslation:
        if self.approach is not None and "offset_N" in self.model_fields_set:
            raise ValueError(
                "inertialCartFeedback takes offset_N or approach, not both"
            )
        return self


class ElectrostaticTractorTranslation(PassthroughModel):
    """Hold station on a charged object: ``type = "etSphericalControl"``.

    ``etSphericalControl`` holds the servicer at ``distance_m`` from ``debris``
    and at Basilisk's in-plane and out-of-plane angles ``theta_deg`` and
    ``phi_deg`` about it, with an ideal inertial force that accounts for the
    electrostatic force on the servicer. Both vehicles need
    ``[spacecraft.charging]``.

    Attributes:
        debris: The charged vehicle to hold station on.
        distance_m: Separation [m].
        theta_deg: In-plane angle [deg].
        phi_deg: Out-of-plane angle [deg].
        k: Position gain.
        p: Velocity gain.
    """

    type: Literal["etSphericalControl"] = "etSphericalControl"
    debris: str
    distance_m: float = Field(gt=0)
    theta_deg: float = 0.0
    phi_deg: float = 0.0
    k: float = Field(4.0e-7, gt=0)
    p: float = Field(1.17e-3, gt=0)


class SpacecraftReconfigTranslation(PassthroughModel):
    """Reach a mean-element offset by thruster burns: ``type = "spacecraftReconfig"``.

    ``spacecraftReconfig`` plans up to three burns over one orbit, two at
    periapsis and apoapsis, that take the vehicle to ``target_difference`` from
    ``chief``. It turns the vehicle's thrusters along each burn ``slew_s``
    before it and fires them; burns closer than that merge. Between burns the
    vehicle follows its own guidance.

    Attributes:
        chief: Vehicle the elements are relative to.
        target_difference: Wanted classic element difference; ``a`` divided by
            the chief's ``a`` and angles in radians.
        slew_s: Seconds the vehicle gets to turn to a burn.
    """

    type: Literal["spacecraftReconfig"] = "spacecraftReconfig"
    chief: str
    target_difference: list[float] = Field(min_length=6, max_length=6)
    slew_s: float = Field(600.0, gt=0)


TranslationConfig = Annotated[
    HillFrameRelativeTranslation
    | DockTranslation
    | MeanOeFeedbackTranslation
    | SmallBodyWaypointTranslation
    | InertialCartFeedbackTranslation
    | ElectrostaticTractorTranslation
    | SpacecraftReconfigTranslation,
    Field(discriminator="type"),
]


class SmallBodyNavConfig(PassthroughModel):
    """Relative navigation near a small body: ``[spacecraft.fsw.small_body_nav]``.

    ``smallBodyNavEKF`` estimates the vehicle's position and velocity in the
    body's Hill frame and the body's attitude and rate; its estimate feeds a
    ``smallBodyWaypoint`` translation. ``smallBodyNavUKF`` estimates position,
    velocity and the non-Keplerian acceleration in the body-fixed frame. Both
    start from their first measurement. Measurements come from a ``simpleNav``
    with ``position_sigma_m`` and ``velocity_sigma`` and, for the EKF, a
    ``planetNav`` with ``attitude_sigma_deg`` and ``rate_sigma_dps``; each
    noise wanders within its sigma.

    Attributes:
        type: ``smallBodyNavEKF`` or ``smallBodyNavUKF``.
        body: The small body, a gravity body with an ephemeris.
        position_sigma_m: Measured position noise [m].
        velocity_sigma: Measured velocity noise [m/s].
        attitude_sigma_deg: Measured body attitude noise [deg]; EKF only.
        rate_sigma_dps: Measured body rate noise [deg/s]; EKF only.
        process_noise: Process noise variances by state group: position,
            velocity, then attitude and rate (EKF) or acceleration (UKF).
        initial_variance: Starting variance of each state.
    """

    type: Literal["smallBodyNavEKF", "smallBodyNavUKF"] = "smallBodyNavEKF"
    body: str
    position_sigma_m: float = Field(10.0, gt=0)
    velocity_sigma: float = Field(0.01, gt=0)
    attitude_sigma_deg: float = Field(1.0, gt=0)
    rate_sigma_dps: float = Field(0.1, gt=0)
    process_noise: list[float] | None = None
    initial_variance: float = Field(0.1, gt=0)

    @model_validator(mode="after")
    def _noise_groups(self) -> SmallBodyNavConfig:
        groups = 4 if self.type == "smallBodyNavEKF" else 3
        if self.process_noise is not None and len(self.process_noise) != groups:
            raise ValueError(
                f"{self.type} takes {groups} process_noise values, "
                f"saw {len(self.process_noise)}"
            )
        return self


# --- Allocation ------------------------------------------------------------
class RwMotorTorqueAllocation(PassthroughModel):
    """Map commanded torque to RW motor torques: ``type = "rwMotorTorque"``."""

    type: Literal["rwMotorTorque"] = "rwMotorTorque"


class ThrusterTorqueAllocation(PassthroughModel):
    """Map commanded torque to thruster pulses: ``type = "thrusterTorque"``.

    Uses ``thrForceMapping`` followed by a firing-logic stage. With
    ``carry_force`` the thrusters also deliver the translation law's force
    through ``forceTorqueThrForceMapping``, in place of the ideal force.

    Attributes:
        force_sign: Sign convention between commanded and produced torque.
        ang_err_thresh: Null-space steering angle threshold [rad]; above pi
            disables re-steering.
        firing: ``"schmitt"`` adds hysteresis; ``"round"`` snaps on-times;
            ``"remainder"`` carries each on-time's unfired fraction to the
            next step (``thrFiringRemainder``).
        level_on: Schmitt trigger turn-on force fraction (of peak force).
        level_off: Schmitt trigger turn-off force fraction.
        carry_force: Map the translation law's force onto the thrusters too.
    """

    type: Literal["thrusterTorque"] = "thrusterTorque"
    force_sign: Literal[-1, 1] = 1
    ang_err_thresh: float | None = None
    firing: Literal["schmitt", "round", "remainder"] = "schmitt"
    carry_force: bool = False
    min_fire_time: float = Field(0.002, gt=0, description="Min on-time [s]")
    level_on: float = Field(0.75, gt=0, le=1)
    level_off: float = Field(0.25, ge=0, lt=1)


class DipoleMappingAllocation(PassthroughModel):
    """Map commanded torque to MTB dipoles: ``type = "dipoleMapping"``.

    Requires an ``[environment.magnetic_field]`` model.

    Attributes:
        steering_matrix: Row-major N-by-3 ``dipoleMapping`` steering matrix;
            the pseudo-inverse of the bar axes when unset.
    """

    type: Literal["dipoleMapping"] = "dipoleMapping"
    steering_matrix: list[float] | None = Field(None, description="9 entries")


class CmgSteeringAllocation(PassthroughModel):
    """Steer control moment gyros to the commanded torque: ``type = "cmgSteering"``.

    ``vscmgVelocitySteering`` turns the torque into wheel accelerations and
    gimbal rates, weighting the wheels up near a gimbal singularity;
    ``vscmgGimbalRateServo`` turns those into motor torques.

    Attributes:
        mu: Singularity weighting rate; larger shifts effort to the wheels sooner.
        wheel_weight: Wheel-acceleration weight away from a singularity.
        gimbal_weight: Gimbal-rate weight.
        gimbal_rate_gain: Servo gain on the gimbal-rate error [1/s].
    """

    type: Literal["cmgSteering"] = "cmgSteering"
    mu: float = Field(1e-9, ge=0, description="Singularity weighting rate [-]")
    wheel_weight: float = Field(200.0, gt=0, description="Wheel weight [-]")
    gimbal_weight: float = Field(1.0, gt=0, description="Gimbal weight [-]")
    gimbal_rate_gain: float = Field(1.0, gt=0, description="K_gammaDot [1/s]")


AllocationConfig = Annotated[
    RwMotorTorqueAllocation
    | ThrusterTorqueAllocation
    | DipoleMappingAllocation
    | CmgSteeringAllocation,
    Field(discriminator="type"),
]


# --- Momentum management -----------------------------------------------------
class ThrMomentumDumping(PassthroughModel):
    """Dump RW momentum through the thrusters: ``type = "thrMomentumDumping"``.

    Requires ``reactionWheels`` and ``thrusters`` effectors and takes over the
    thruster command path.

    Attributes:
        max_counter_value: FSW periods to wait between subsequent firings.
        rearm_period: Seconds between dump re-evaluations;
            ``thrMomentumManagement`` computes delta-H only on reset.
    """

    type: Literal["thrMomentumDumping"] = "thrMomentumDumping"
    hs_min: float = Field(0.0, ge=0, description="Momentum threshold [N*m*s]")
    thr_min_fire_time: float = Field(0.02, gt=0, description="Min on-time [s]")
    max_counter_value: int = Field(100, gt=0)
    rearm_period: float = Field(10.0, gt=0, description="Re-evaluation [s]")


class MtbMomentumManagementSimpleMM(PassthroughModel):
    """Dump RW momentum through MTBs: ``type = "mtbMomentumManagementSimple"``.

    Requires ``reactionWheels`` and ``mtb`` effectors plus an
    ``[environment.magnetic_field]`` model.

    Attributes:
        kp: Proportional gain on the wheel-momentum error.
        feedforward: Take the bars' torque out of the wheels' command
            (``mtbFeedforward``); needs the ``rwMotorTorque`` allocation.
    """

    type: Literal["mtbMomentumManagementSimple"] = "mtbMomentumManagementSimple"
    kp: float = Field(0.003, gt=0)
    feedforward: bool = False


class MtbMomentumManagementMM(PassthroughModel):
    """Hold the wheels at set speeds with MTBs: ``type = "mtbMomentumManagement"``.

    ``mtbMomentumManagement`` sits between the ``rwMotorTorque`` allocation and
    the wheels: it commands dipoles whose torque moves each wheel toward its
    target speed, and adds to the wheel torques the part that cancels the bars'
    torque on the body. Requires ``reactionWheels`` and ``mtb`` effectors plus
    an ``[environment.magnetic_field]`` model.

    Attributes:
        gain: Gain on the wheel-speed error (``cGain``) [1/s].
        target_speeds_rpm: Speed each wheel is driven toward; 0 when unset.
    """

    type: Literal["mtbMomentumManagement"] = "mtbMomentumManagement"
    gain: float = Field(0.003, gt=0)
    target_speeds_rpm: list[float] | None = None


class ThrustRWDesat(PassthroughModel):
    """Unload the wheels with thruster pulses: ``type = "thrustRWDesat"``.

    ``thrustRWDesat`` fires the thruster whose torque best opposes the wheel
    momentum once it passes ``threshold``, one pulse per ``firing_period_s``.

    Attributes:
        threshold: Momentum magnitude that starts a dump [N*m*s].
        firing_period_s: Seconds between pulses.
        max_firing_s: Longest pulse [s].
    """

    type: Literal["thrustRWDesat"] = "thrustRWDesat"
    threshold: float = Field(0.01, gt=0)
    firing_period_s: float = Field(10.0, gt=0)
    max_firing_s: float = Field(1.0, gt=0)


MomentumManagementConfig = Annotated[
    ThrMomentumDumping
    | MtbMomentumManagementSimpleMM
    | MtbMomentumManagementMM
    | ThrustRWDesat,
    Field(discriminator="type"),
]


# --- Desaturation ------------------------------------------------------------
class RwNullSpaceDesat(PassthroughModel):
    """Wheel-speed null-space steering: ``type = "rwNullSpace"``.

    Requires a ``rwMotorTorque`` allocation.

    Attributes:
        omega_gain: Speed-error feedback gain.
        tau: Null-space projection time constant.
        desired_speeds: Per-wheel bias speeds [rad/s]; zeros when unset.
    """

    type: Literal["rwNullSpace"] = "rwNullSpace"
    omega_gain: float = Field(3e-7, gt=0)
    tau: float | None = None
    desired_speeds: list[float] = Field(default_factory=list)


DesaturationConfig = Annotated[RwNullSpaceDesat, Field(discriminator="type")]


class PointingDeadbandConfig(PassthroughModel):
    """``[spacecraft.fsw.deadband]``: pointing deadband with hysteresis.

    Control switches off inside both inner bounds and back on once an outer
    bound is crossed.
    """

    inner_att_deg: float = Field(gt=0, description="inner attitude bound [deg]")
    outer_att_deg: float = Field(gt=0, description="outer attitude bound [deg]")
    inner_rate_dps: float = Field(gt=0, description="inner rate bound [deg/s]")
    outer_rate_dps: float = Field(gt=0, description="outer rate bound [deg/s]")

    @model_validator(mode="after")
    def _inner_inside_outer(self) -> PointingDeadbandConfig:
        """Reject an inner bound above its outer bound."""
        for label, inner, outer in (
            ("attitude", self.inner_att_deg, self.outer_att_deg),
            ("rate", self.inner_rate_dps, self.outer_rate_dps),
        ):
            if inner > outer:
                raise ValueError(
                    f"deadband: inner {label} bound {inner:g} is outside the "
                    f"outer {label} bound {outer:g}"
                )
        return self


class CmEstimationConfig(ScenarioModel):
    """``thrustCMEstimation`` for a thruster platform.

    It estimates the centre of mass from the integral feedback torque the
    controller builds while the platform thrusts, and the platform aims
    through the estimate.

    Attributes:
        initial_cm_B: First estimate [m].
        initial_sigma_m: One-sigma of the first estimate, per axis [m].
        noise_sigma: One-sigma of the torque measurement noise [N*m].
        attitude_tolerance: Attitude error under which measurements count.
    """

    initial_cm_B: Vec3 = [0.0, 0.0, 0.0]
    initial_sigma_m: float = Field(0.05, gt=0)
    noise_sigma: float = Field(1.0e-5, gt=0)
    attitude_tolerance: float = Field(1.0e-6, gt=0)


class PlatformMotors(ScenarioModel):
    """PID motors that drive a thruster platform's axes, through ``torqueScheduler``.

    Attributes:
        kp: Angle gain [N*m/rad].
        kd: Rate gain [N*m*s/rad].
        ki: Integral gain [N*m/(rad*s)].
        schedule: ``"both"`` drives both axes at once; ``"first"`` drives the
            first axis until ``switch_s`` and then the second; ``"second"``
            the reverse. An axis not driven is locked.
        switch_s: When a ``"first"`` or ``"second"`` schedule changes axis [s].
    """

    kp: float = Field(gt=0)
    kd: float = Field(0.0, ge=0)
    ki: float = Field(0.0, ge=0)
    schedule: Literal["both", "first", "second"] = "both"
    switch_s: float = Field(0.0, ge=0)


class DvAccumulationConfig(ScenarioModel):
    """Integrate an IMU's accelerations into Δv: ``[spacecraft.fsw.dv_accumulation]``.

    ``dvAccumulation`` reads the IMU's samples in the body frame and streams
    the accumulated Δv as ``<vehicle>.accumulated_dv`` (``vehAccumDV``).

    Attributes:
        imu: Name of the vehicle's ``imuSensor``.
    """

    imu: str = "imu"


class EphemerisNavConfig(ScenarioModel):
    """The position from an uploaded ephemeris: ``[spacecraft.fsw.ephemeris_nav]``.

    bskforge predicts the orbit about the central body from the initial state
    on two-body motion and fits it piecewise over ``span_s``; the flight
    software reads the fit through ``ephemNavConverter`` as its translation
    estimate, streamed as ``<vehicle>.ephemeris_nav``. ``"chebyshev"``
    (``chebyPosEphem``) fits the position, up to 4 records of 13
    coefficients; ``"elements"`` (``oeStateEphem``) fits the orbit elements,
    up to 10 records of 20.

    Attributes:
        model: Which fit.
        records: Pieces the span splits into.
        coefficients: Chebyshev coefficients per piece.
        span_s: Seconds the fit covers; the run's duration when unset.
    """

    model: Literal["chebyshev", "elements"] = "chebyshev"
    records: int = Field(4, ge=1, le=10)
    coefficients: int = Field(12, ge=2, le=20)
    span_s: float | None = Field(None, gt=0)

    @model_validator(mode="after")
    def _check(self) -> EphemerisNavConfig:
        if self.model == "chebyshev" and (self.records > 4 or self.coefficients > 13):
            raise ValueError(
                "chebyPosEphem holds up to 4 records of 13 coefficients, saw "
                f"{self.records} of {self.coefficients}"
            )
        return self


class ThrusterPlatformConfig(ScenarioModel):
    """``[spacecraft.fsw.thruster_platform]``: aim a gimballed thruster.

    ``thrusterPlatformReference`` turns the two axes of ``body`` so the
    mounted ``thruster`` points through the centre of mass, offset by ``k``
    times the wheel momentum to dump it; ``thrusterPlatformState`` gives the
    thruster's body-frame direction and location from the axis angles. Each
    axis tracks its reference with the body's own stiffness and damping, or
    with ``motors``.

    Attributes:
        body: The ``spinningBodyTwoDOF`` carrying the thruster.
        thruster: The mounted thruster's name.
        sigma_MB: Mount frame M relative to the body frame.
        r_BM_M: Body origin from the mount origin, in M [m].
        r_FM_F: Platform frame origin from the mount origin, in F [m].
        max_angles_deg: Largest first and second axis angles [deg].
        k: Momentum-dumping gain [1/s]; needs reaction wheels.
        ki: Momentum-dumping integral gain.
        fire: Fire the thruster continuously.
        cm_estimation: Estimate the centre of mass in flight.
        motors: Drive the axes with motors instead of their springs.
    """

    body: str
    thruster: str
    sigma_MB: Vec3 = [0.0, 0.0, 0.0]
    r_BM_M: Vec3 = [0.0, 0.0, 0.0]
    r_FM_F: Vec3 = [0.0, 0.0, 0.0]
    max_angles_deg: list[float] = Field(
        default_factory=lambda: [15.0, 15.0], min_length=2, max_length=2
    )
    k: float = Field(0.0, ge=0)
    ki: float = Field(0.0, ge=0)
    fire: bool = True
    cm_estimation: CmEstimationConfig | None = None
    motors: PlatformMotors | None = None


class FswSection(PassthroughModel):
    """``[spacecraft.fsw]``: the per-vehicle flight-software stack.

    Attributes:
        guidance: Attitude reference generator.
        modes: Named pointing modes, each with its own guidance; replaces
            ``guidance``.
        default_mode: The mode active at start; required with ``modes``.
        estimator: Attitude estimate feeding the control law.
        control: Attitude control law producing a commanded body torque.
        deadband: Pointing deadband in front of the control law.
        allocation: Maps the commanded torque onto effector commands.
        translation: Translation control: Hill-frame holds, mean-element and
            formation laws, docking or small-body waypoints.
        small_body_nav: Relative navigation near a small body.
        thruster_platform: A gimballed thruster aimed through the centre of
            mass.
        momentum_management: Wheel momentum dumping through thrusters or MTBs.
        desaturation: Wheel-speed null-space steering.
        ephemeris_nav: The translation estimate from an uploaded ephemeris.
        dv_accumulation: Δv integrated from an IMU.
        opnav: Optical navigation on one of the vehicle's cameras.
        mass_properties: ``"configured"`` gives the flight software the hub's
            mass and inertia; ``"live"`` gives it the whole vehicle's as they
            change, through ``simpleMassProps``, so draining fuel, slosh and
            moving parts reach the modules that read them every step.
    """

    guidance: GuidanceConfig | None = None
    modes: list[FswMode] = Field(
        default_factory=list,
        description="Named pointing modes; the active one feeds the controller",
    )
    default_mode: str | None = Field(
        None, description="Mode active at start; required with modes"
    )
    estimator: EstimatorConfig | None = None
    control: ControlConfig | None = None
    deadband: PointingDeadbandConfig | None = None
    allocation: AllocationConfig | None = None
    translation: TranslationConfig | None = None
    small_body_nav: SmallBodyNavConfig | None = None
    thruster_platform: ThrusterPlatformConfig | None = None
    momentum_management: MomentumManagementConfig | None = None
    desaturation: DesaturationConfig | None = None
    mass_properties: Literal["configured", "live"] = "configured"
    ephemeris_nav: EphemerisNavConfig | None = None
    dv_accumulation: DvAccumulationConfig | None = None
    opnav: OpNavConfig | None = None
    reference_rotation: ReferenceRotationConfig | None = None
    reference_offset_B: Vec3 | None = Field(
        None,
        description="MRP from the body frame to the frame that tracks the "
        "reference (attRefCorrection sigma_BcB)",
    )
    torque_filter: TorqueFilterConfig | None = None

    @model_validator(mode="after")
    def _reference_adjustments(self) -> FswSection:
        """Rotation and offset follow one guidance and feed a controller."""
        adjusted = [
            name
            for name, value in (
                ("reference_rotation", self.reference_rotation),
                ("reference_offset_B", self.reference_offset_B),
            )
            if value is not None
        ]
        if not adjusted:
            return self
        if self.guidance is None:
            raise ValueError(
                f"{adjusted} adjust [spacecraft.fsw.guidance]; with modes or "
                "without a guidance there is none"
            )
        if self.guidance.type in GUIDANCE_ERROR_TYPES:
            raise ValueError(
                f"{adjusted} adjust a reference frame; {self.guidance.type!r} "
                "gives the tracking error directly"
            )
        if self.control is None:
            raise ValueError(f"{adjusted} feed a controller; declare one")
        return self

    @model_validator(mode="after")
    def _solar_array_point_needs_simple_nav(self) -> FswSection:
        """Refuse an estimator other than simpleNav under solarArrayPoint."""
        if self.estimator is None or self.estimator.type == "simpleNav":
            return self
        if any(guid.type == "solarArrayPoint" for guid in self.guidances()):
            raise ValueError(
                "solarArrayPoint reads the Sun direction from simpleNav; use "
                f"estimator simpleNav or none, not {self.estimator.type!r}"
            )
        return self

    @model_validator(mode="after")
    def _sun_direction_feeds_sun_safe_point(self) -> FswSection:
        """A sun-line estimate steers a controller only through sunSafePoint."""
        if self.estimator is None or self.control is None:
            return self
        if self.estimator.type not in SUN_DIRECTION_ESTIMATORS:
            return self
        others = sorted({g.type for g in self.guidances() if g.type != "sunSafePoint"})
        if others or not self.guidances():
            raise ValueError(
                f"estimator {self.estimator.type!r} gives the Sun direction, not "
                "an attitude; a controller can follow it only through "
                "sunSafePoint guidance"
                + (f", not {others}" if others else "")
                + "; use simpleNav or inertialUKF for other pointing"
            )
        return self

    @model_validator(mode="after")
    def _filter_needs_control(self) -> FswSection:
        if self.torque_filter is not None and self.control is None:
            raise ValueError("torque_filter smooths a controller's torque; declare one")
        return self

    @model_validator(mode="after")
    def _deadband_needs_control(self) -> FswSection:
        """Reject a deadband without a control law."""
        if self.deadband is not None and self.control is None:
            raise ValueError(
                "deadband: a pointing deadband filters the control input; "
                "declare [spacecraft.fsw.control] as well"
            )
        return self

    @model_validator(mode="after")
    def _modes_are_consistent(self) -> FswSection:
        """Check mode names, the default mode and what modes need."""
        if not self.modes:
            if self.default_mode is not None:
                raise ValueError(
                    "default_mode names a mode, but no [[spacecraft.fsw.modes]] "
                    "are declared"
                )
            return self
        if self.guidance is not None:
            raise ValueError(
                "declare either [spacecraft.fsw.guidance] or "
                "[[spacecraft.fsw.modes]], not both; a single guidance is one mode"
            )
        names = [mode.name for mode in self.modes]
        repeated = duplicates(names)
        if repeated:
            raise ValueError(f"mode names {repeated} are used more than once")
        if self.default_mode is None:
            raise ValueError(
                f"default_mode is required with modes; declared modes: {names}"
            )
        if self.default_mode not in names:
            raise ValueError(
                f"default_mode {self.default_mode!r} is not a declared mode"
                f"{did_you_mean(self.default_mode, names)}; declared modes: {names}"
            )
        if self.control is None:
            raise ValueError(
                "modes choose the reference a controller follows; declare "
                "[spacecraft.fsw.control] as well"
            )
        return self

    def guidances(self) -> list[GuidanceConfig]:
        """Return every guidance block: the single one, or one per mode."""
        if self.guidance is not None:
            return [self.guidance]
        return [mode.guidance for mode in self.modes]
