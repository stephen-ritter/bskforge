#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Sensor models: ``[[spacecraft.sensors]]`` and CSS constellations."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3
from bskforge.schema.recorder import RecorderConfig


class CoarseSunSensorConfig(PassthroughModel):
    """Coarse sun sensor: ``type = "coarseSunSensor"``.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        boresight_B: Unit boresight direction ``nHat_B`` in the body frame.
        fov_deg: Half-angle field of view.
        noise_sigma: Stationary sigma on the cosine output.
        correlation_time_s: Error correlation time; needs ``noise_sigma``.
        bias: Additive sensor bias on the cosine output.
        scale: Scale factor ``scaleFactor`` (1 is nominal).
        max_output: Upper output ``maxOutput``; a cosine above it is clipped.
        fault_state: Failure applied from the start of the run.
        fault_noise_sigma: Sigma of the readings under ``"random"``.
    """

    type: Literal["coarseSunSensor"] = "coarseSunSensor"
    name: str = "css"
    boresight_B: Vec3 = [1.0, 0.0, 0.0]
    fov_deg: float = Field(30.0, gt=0, description="Half-angle FOV [deg]")
    noise_sigma: float | None = Field(None, ge=0, description="Output noise sigma [-]")
    correlation_time_s: float | None = Field(
        None, gt=0, description="Error correlation time [s]"
    )
    bias: float | None = Field(None, description="Output bias [-]")
    scale: float | None = Field(None, gt=0, description="scaleFactor [1]")
    max_output: float | None = Field(None, gt=0, description="maxOutput [-]")
    fault_state: Literal[
        "nominal", "off", "stuck_current", "stuck_max", "stuck_random", "random"
    ] = "nominal"
    fault_noise_sigma: float | None = Field(None, ge=0)
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _correlation_needs_sigma(self) -> CoarseSunSensorConfig:
        if self.correlation_time_s is not None and self.noise_sigma is None:
            raise ValueError("correlation_time_s needs noise_sigma")
        return self


class StarTrackerConfig(PassthroughModel):
    """Star tracker: ``type = "starTracker"``.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        sigma_SB: MRP orientation of sensor frame relative to body frame.
        noise_sigma: Attitude random-walk standard deviation [rad].
        white_noise: Stationary measurement error sigma [rad].
        correlation_time_s: Error correlation time; needs ``white_noise``.
    """

    type: Literal["starTracker"] = "starTracker"
    name: str = "st"
    sigma_SB: Vec3 = [0.0, 0.0, 0.0]
    noise_sigma: float | None = Field(None, ge=0, description="Random-walk sigma [rad]")
    white_noise: float | None = Field(
        None, ge=0, description="Stationary error sigma [rad]"
    )
    correlation_time_s: float | None = Field(
        None, gt=0, description="Error correlation time [s]"
    )
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _correlation_needs_sigma(self) -> StarTrackerConfig:
        if self.correlation_time_s is not None and self.white_noise is None:
            raise ValueError("correlation_time_s needs white_noise")
        return self


class ImuSensorConfig(PassthroughModel):
    """Inertial measurement unit: ``type = "imuSensor"``.

    Sigmas are stationary one-sigma errors; a correlation time makes the error
    a Gauss-Markov process instead of white noise.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        sigma_PB: MRP orientation of platform frame relative to body frame.
        gyro_bias: Gyro output bias [rad/s].
        accel_bias: Accelerometer output bias [m/s^2].
        gyro_walk: Gyro random-walk bounds [rad/s].
        accel_walk: Accelerometer random-walk bounds [m/s^2].
        gyro_noise_sigma: Stationary gyro error sigma [rad/s].
        accel_noise_sigma: Stationary accelerometer error sigma [m/s^2].
        gyro_correlation_time_s: Gyro error correlation time [s].
        accel_correlation_time_s: Accelerometer error correlation time [s].
        gyro_scale: Per-axis gyro scale factor ``gyroScale`` (1 is nominal).
        accel_scale: Per-axis accelerometer scale factor ``accelScale``.
        gyro_limit: Gyro saturation limit ``senRotMax`` [rad/s].
        accel_limit: Accelerometer output limit ``senTransMax`` [m/s^2].
        rng_seed: Noise-process seed; a derived constant when omitted.
    """

    type: Literal["imuSensor"] = "imuSensor"
    name: str = "imu"
    sigma_PB: Vec3 = [0.0, 0.0, 0.0]
    gyro_bias: Vec3 = [0.0, 0.0, 0.0]
    accel_bias: Vec3 = [0.0, 0.0, 0.0]
    gyro_walk: Vec3 | None = Field(None, description="Gyro random walk")
    accel_walk: Vec3 | None = Field(None, description="Accel random walk")
    gyro_noise_sigma: float | None = Field(
        None, ge=0, description="Stationary gyro error sigma [rad/s]"
    )
    accel_noise_sigma: float | None = Field(
        None, ge=0, description="Stationary accel error sigma [m/s^2]"
    )
    gyro_correlation_time_s: float | None = Field(
        None, gt=0, description="Gyro correlation time [s]"
    )
    accel_correlation_time_s: float | None = Field(
        None, gt=0, description="Accel correlation time [s]"
    )
    gyro_scale: Vec3 | None = Field(None, description="gyroScale [1]")
    accel_scale: Vec3 | None = Field(None, description="accelScale [1]")
    gyro_limit: float | None = Field(None, gt=0, description="senRotMax [rad/s]")
    accel_limit: float | None = Field(None, gt=0, description="senTransMax [m/s^2]")
    rng_seed: int | None = Field(None, ge=1, description="Error-process RNG seed")
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _correlation_needs_sigma(self) -> ImuSensorConfig:
        for group, sigma, tau in (
            ("gyro", self.gyro_noise_sigma, self.gyro_correlation_time_s),
            ("accel", self.accel_noise_sigma, self.accel_correlation_time_s),
        ):
            if tau is not None and sigma is None:
                raise ValueError(
                    f"{group}_correlation_time_s needs {group}_noise_sigma"
                )
        return self


class MagnetometerConfig(PassthroughModel):
    """Magnetometer: ``type = "magnetometer"``.

    Requires an ``[environment.magnetic_field]`` model to measure.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        sigma_SB: MRP orientation of sensor frame relative to body frame.
        noise_sigma: Stationary field error sigma per axis [T].
        correlation_time_s: Error correlation time; needs ``noise_sigma``.
        bias: Additive sensor bias [T].
        scale: Scale factor ``scaleFactor`` (1 is nominal).
        output_limit: Symmetric output clipping limit [T].
        fault_state: Failure applied to every axis unless ``axis`` narrows it.
        stuck_value: Value reported under ``"stuck_value"`` [T].
        spike_probability: Chance per call of a spike under ``"spiking"``.
        spike_amount: Reading multiplier under ``"spiking"``.
        axis: Single sensor axis (0, 1 or 2) the fault is applied to.
    """

    type: Literal["magnetometer"] = "magnetometer"
    name: str = "magnetometer"
    sigma_SB: Vec3 = [0.0, 0.0, 0.0]
    noise_sigma: float | None = Field(None, ge=0, description="Noise sigma [T]")
    correlation_time_s: float | None = Field(
        None, gt=0, description="Error correlation time [s]"
    )
    bias: Vec3 | None = Field(None, description="Sensor bias [T]")
    scale: float | None = Field(None, gt=0, description="scaleFactor [1]")
    output_limit: float | None = Field(None, gt=0, description="+/- clamp [T]")
    fault_state: Literal["nominal", "stuck_current", "stuck_value", "spiking"] = (
        "nominal"
    )
    stuck_value: Vec3 | None = Field(None, description="stuckValue [T]")
    spike_probability: float | None = Field(None, gt=0, le=1)
    spike_amount: float | None = Field(None, gt=0, description="spikeAmount [1]")
    axis: int | None = Field(
        None, ge=0, le=2, description="Sensor axis the fault is applied to"
    )
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _correlation_needs_sigma(self) -> MagnetometerConfig:
        if self.correlation_time_s is not None and self.noise_sigma is None:
            raise ValueError("correlation_time_s needs noise_sigma")
        return self


class GpsReceiverConfig(PassthroughModel):
    """GNSS receiver: ``type = "gpsReceiver"``.

    A ``SimpleNav`` with Gauss-Markov error on position and velocity only,
    written to ``navTransMsg``.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        rng_seed: Error-process RNG seed; the fixed default keeps the noise
            independent of the vehicle name.
    """

    type: Literal["gpsReceiver"] = "gpsReceiver"
    name: str = "gnss"
    pos_sigma_m: float = Field(15.0, gt=0, description="Position error sigma [m]")
    vel_sigma_m_s: float = Field(0.01, gt=0, description="Velocity error sigma [m/s]")
    rng_seed: int = Field(0x475053, ge=1, description="Error-process RNG seed")
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)


class RelativeNavConfig(PassthroughModel):
    """Ranging sensor on another vehicle, with its filter: ``type = "relativeNav"``.

    Measures range and direction to ``target`` while it is within ``max_range_m`` and
    ``fov_deg`` of the boresight, as a lidar or a camera with a ranger does. A Kalman
    filter on the Clohessy-Wiltshire equations estimates the vehicle's position and
    velocity in the target's Hill frame, written to ``relOutMsg`` each FSW step, and
    carries the estimate through an outage. ``statusOutMsg`` reads 1 while the
    estimate is fit to steer on: settled, and at most ``max_coast_s`` past its last
    measurement. The vehicle's own attitude and the target's orbit are taken as known;
    under ``[spacecraft.fsw.estimator.errors]`` both come from the vehicle's navigation.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        target: Spacecraft it measures.
        boresight_B: Middle of the field of view, body frame.
        fov_deg: Half-angle field of view.
        range_sigma_m: Range noise at any distance.
        range_sigma_ratio: Range noise per distance, combined with ``range_sigma_m``.
        bearing_sigma_deg: Direction noise about each axis across the line of sight.
        rng_seed: Noise seed; the fixed default keeps the noise independent of the
            vehicle name.
    """

    type: Literal["relativeNav"] = "relativeNav"
    name: str = "relnav"
    target: str
    boresight_B: Vec3 = [1.0, 0.0, 0.0]
    fov_deg: float = Field(25.0, gt=0, le=180, description="Half-angle FOV [deg]")
    max_range_m: float = Field(5000.0, gt=0, description="Longest range [m]")
    range_sigma_m: float = Field(0.02, gt=0, description="Range noise sigma [m]")
    range_sigma_ratio: float = Field(5.0e-4, ge=0, description="Range noise per m")
    bearing_sigma_deg: float = Field(0.02, gt=0, description="Bearing noise [deg]")
    max_coast_s: float = Field(30.0, ge=0, description="Longest outage carried [s]")
    rng_seed: int = Field(0x52454C, ge=1, description="Noise RNG seed")
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _boresight_is_a_direction(self) -> RelativeNavConfig:
        if not any(self.boresight_B):
            raise ValueError("relativeNav boresight_B is a direction, not zero")
        return self


class LandmarkConfig(ScenarioModel):
    """A fixed landmark on the camera's target body.

    Attributes:
        position: Landmark position in the target-centered frame [m].
        normal: Outward surface normal in the target frame (unit).
    """

    position: Vec3
    normal: Vec3 = [1.0, 0.0, 0.0]


class CameraConfig(PassthroughModel):
    """Pinhole landmark camera: ``type = "camera"``.

    Requires the optional ``bsk-opnav`` package and ``[world.spice]``; the
    target must appear in ``[[world.gravities]]``.

    Attributes:
        name: Sensor ModelTag; unique within the vehicle.
        sigma_CB: MRP orientation of camera frame relative to body frame.
        focal_length: Focal length ``f`` [m].
        pixel_size: Square pixel pitch ``wPixel`` [m].
        resolution: Image size in pixels ``[nx, ny]``.
        target: Gravity-body name; defaults to the central body.
        landmarks: Landmarks projected into the image.
        sun_mask_angle: Minimum solar incidence angle for a lit landmark [rad];
            the Basilisk default is ``-pi/2``.
    """

    type: Literal["camera"] = "camera"
    name: str = "camera"
    sigma_CB: Vec3 = [0.0, 0.0, 0.0]
    focal_length: float = Field(25.0e-3, gt=0, description="Focal length f [m]")
    pixel_size: float = Field(11.0e-6, gt=0, description="Pixel pitch [m]")
    resolution: list[int] = Field(default_factory=lambda: [1024, 1024])
    target: str | None = Field(None, description="Target body name")
    landmarks: list[LandmarkConfig] = Field(default_factory=list)
    sun_mask_angle: float | None = Field(None, description="maskSun [rad]")
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _check_resolution(self) -> CameraConfig:
        if len(self.resolution) != 2 or any(int(n) <= 0 for n in self.resolution):
            raise ValueError("camera resolution must be [nx, ny] with positive pixels")
        return self


class CssConstellationConfig(ScenarioModel):
    """Aggregates several CSS sensors into one sunline measurement.

    Feeds the ``cssWlsEst`` and sun-line filter estimators.

    Attributes:
        name: Handle referenced by estimators.
        members: ``[[spacecraft.sensors]]`` names of the coarse sun sensors.
    """

    name: str = "css"
    members: list[str] = Field(min_length=2)


SensorConfig = Annotated[
    CoarseSunSensorConfig
    | StarTrackerConfig
    | ImuSensorConfig
    | MagnetometerConfig
    | GpsReceiverConfig
    | RelativeNavConfig
    | CameraConfig,
    Field(discriminator="type"),
]
"""Discriminated sensor union for ``[[spacecraft.sensors]]``."""
