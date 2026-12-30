#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Sensor build phase: attitude, field, orbit and relative sensors, pinhole camera."""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import (
    coarseSunSensor,
    ephemerisConverter,
    imuSensor,
    magnetometer,
    simpleNav,
    starTracker,
)
from Basilisk.utilities import macros

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import ECLIPSE, MAGNETIC_FIELD, albedo_key
from bskforge.build.registry import apply_params
from bskforge.build.relative_nav import RelativeNavigator
from bskforge.errors import BuildError
from bskforge.schema.sensors import (
    CameraConfig,
    CoarseSunSensorConfig,
    GpsReceiverConfig,
    ImuSensorConfig,
    MagnetometerConfig,
    RelativeNavConfig,
    StarTrackerConfig,
)

#: Ahead of every guidance and control module on the FSW task.
RELATIVE_NAV_PRIORITY = 100

SENSOR_BUILDERS: dict[str, Callable[..., None]] = {}


def sensor_builder(type_name: str) -> Callable[[Callable], Callable]:
    """Register a builder function for a sensor ``type``."""

    def _decorator(fn: Callable) -> Callable:
        SENSOR_BUILDERS[type_name] = fn
        return fn

    return _decorator


@sensor_builder("coarseSunSensor")
def _build_css(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: CoarseSunSensorConfig
) -> None:
    """Instantiate a coarse sun sensor and subscribe sun + state inputs."""
    sensor = coarseSunSensor.CoarseSunSensor()
    sensor.ModelTag = f"{bundle.config.name}_{cfg.name}"
    sensor.nHat_B = list(cfg.boresight_B)
    sensor.fov = cfg.fov_deg * macros.D2R
    dt = ctx.config.simulation.dt.dynamics
    armed = cfg.fault_state != "nominal" or cfg.fault_noise_sigma is not None
    if cfg.noise_sigma is not None:
        phi, innovation = _markov_step(cfg.noise_sigma, cfg.correlation_time_s, dt)
        sensor.senNoiseStd = innovation
        if phi:
            sensor.setAMatrix([[phi]])
        armed = True
    if cfg.bias is not None:
        sensor.senBias = cfg.bias
    if cfg.scale is not None:
        sensor.scaleFactor = cfg.scale
    if cfg.max_output is not None:
        sensor.maxOutput = cfg.max_output
    if cfg.fault_noise_sigma is not None:
        sensor.faultNoiseStd = cfg.fault_noise_sigma
    if cfg.fault_state != "nominal":
        sensor.faultState = _CSS_FAULTS[cfg.fault_state]
    sensor.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    sensor.stateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    eclipse_msg = ctx.env_msgs.get((bundle.config.name, ECLIPSE))
    if eclipse_msg is not None:
        sensor.sunEclipseInMsg.subscribeTo(eclipse_msg)
    albedo_msg = ctx.env_msgs.get((bundle.config.name, albedo_key(cfg.name)))
    if albedo_msg is not None:
        sensor.albedoInMsg.subscribeTo(albedo_msg)
    apply_params(sensor, cfg.params, f"sensor {sensor.ModelTag!r}")
    if armed:
        _seed_rng(sensor)
    _finalize(ctx, bundle, sensor, cfg)


_CSS_FAULTS: dict[str, int] = {
    "off": coarseSunSensor.CSSFAULT_OFF,
    "stuck_current": coarseSunSensor.CSSFAULT_STUCK_CURRENT,
    "stuck_max": coarseSunSensor.CSSFAULT_STUCK_MAX,
    "stuck_random": coarseSunSensor.CSSFAULT_STUCK_RAND,
    "random": coarseSunSensor.CSSFAULT_RAND,
}
"""``CSSFaultState_t`` values addressed by name in ``fault_state``."""


@sensor_builder("starTracker")
def _build_star_tracker(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: StarTrackerConfig
) -> None:
    """Instantiate a star tracker with body-to-sensor DCM from ``sigma_SB``."""
    sensor = starTracker.StarTracker()
    sensor.ModelTag = f"{bundle.config.name}_{cfg.name}"
    sensor.dcm_CB = _sigma_to_dcm(cfg.sigma_SB)
    noisy = False
    if cfg.noise_sigma is not None:
        sensor.setWalkBounds([cfg.noise_sigma] * 3)
        noisy = True
    if cfg.white_noise is not None:
        dt = ctx.config.simulation.dt.dynamics
        phi, innovation = _markov_step(cfg.white_noise, cfg.correlation_time_s, dt)
        sensor.PMatrix = np.eye(3) * innovation
        if phi:
            sensor.setAMatrix(np.eye(3) * phi)
        noisy = True
    if noisy:
        _seed_rng(sensor)
    sensor.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    apply_params(sensor, cfg.params, f"sensor {sensor.ModelTag!r}")
    _finalize(ctx, bundle, sensor, cfg)


@sensor_builder("imuSensor")
def _build_imu(ctx: SimContext, bundle: SpacecraftBundle, cfg: ImuSensorConfig) -> None:
    """Instantiate an IMU with platform DCM, biases and error behaviour."""
    sensor = imuSensor.ImuSensor()
    sensor.ModelTag = f"{bundle.config.name}_{cfg.name}"
    sensor.dcm_PB = _sigma_to_dcm(cfg.sigma_PB)
    sensor.senRotBias = list(cfg.gyro_bias)
    sensor.senTransBias = list(cfg.accel_bias)
    dt = ctx.config.simulation.dt.dynamics
    noisy = cfg.rng_seed is not None
    if cfg.gyro_walk is not None:
        sensor.setWalkBoundsGyro(list(cfg.gyro_walk))
        noisy = True
    if cfg.accel_walk is not None:
        sensor.setWalkBoundsAccel(list(cfg.accel_walk))
        noisy = True
    if cfg.gyro_noise_sigma is not None:
        phi, innovation = _markov_step(
            cfg.gyro_noise_sigma, cfg.gyro_correlation_time_s, dt
        )
        sensor.AMatrixGyro = np.eye(3) * phi
        sensor.PMatrixGyro = np.eye(3) * innovation
        noisy = True
    if cfg.accel_noise_sigma is not None:
        phi, innovation = _markov_step(
            cfg.accel_noise_sigma, cfg.accel_correlation_time_s, dt
        )
        sensor.AMatrixAccel = np.eye(3) * phi
        sensor.PMatrixAccel = np.eye(3) * innovation
        noisy = True
    if cfg.gyro_scale is not None:
        sensor.gyroScale = list(cfg.gyro_scale)
    if cfg.accel_scale is not None:
        sensor.accelScale = list(cfg.accel_scale)
    if cfg.gyro_limit is not None:
        sensor.senRotMax = cfg.gyro_limit
    if cfg.accel_limit is not None:
        sensor.senTransMax = cfg.accel_limit
    sensor.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    apply_params(sensor, cfg.params, f"sensor {sensor.ModelTag!r}")
    if noisy:
        _seed_rng(sensor, cfg.rng_seed)
    _finalize(ctx, bundle, sensor, cfg)


def _markov_step(
    sigma: float, correlation_time_s: float | None, dt: float
) -> tuple[float, float]:
    """Return the Gauss-Markov factor ``A`` and innovation sigma for one step.

    With correlation time ``tau``, ``A = exp(-dt/tau)`` and the innovation is
    ``sigma * sqrt(1 - A^2)`` so the stationary sigma is ``sigma``; without
    ``tau`` the error is white (``A = 0``).
    """
    if correlation_time_s is None:
        return 0.0, sigma
    phi = math.exp(-dt / correlation_time_s)
    return phi, sigma * math.sqrt(max(0.0, 1.0 - phi * phi))


@sensor_builder("magnetometer")
def _build_magnetometer(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: MagnetometerConfig
) -> None:
    """Instantiate a magnetometer measuring the environment field."""
    field_msg = ctx.env_msgs.get((bundle.config.name, MAGNETIC_FIELD))
    if field_msg is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: sensor {cfg.name!r} "
            "requires an [environment.magnetic_field] model to measure"
        )
    sensor = magnetometer.Magnetometer()
    sensor.ModelTag = f"{bundle.config.name}_{cfg.name}"
    sensor.dcm_SB = _sigma_to_dcm(cfg.sigma_SB)
    dt = ctx.config.simulation.dt.dynamics
    armed = cfg.fault_state != "nominal"
    if cfg.noise_sigma is not None:
        phi, innovation = _markov_step(cfg.noise_sigma, cfg.correlation_time_s, dt)
        sensor.senNoiseStd = [innovation] * 3
        if phi:
            sensor.setAMatrix(np.eye(3) * phi)
        armed = True
    if cfg.bias is not None:
        sensor.senBias = list(cfg.bias)
    if cfg.scale is not None:
        sensor.scaleFactor = cfg.scale
    if cfg.output_limit is not None:
        sensor.minOutput = -cfg.output_limit
        sensor.maxOutput = cfg.output_limit
    if cfg.stuck_value is not None:
        sensor.stuckValue = list(cfg.stuck_value)
    if cfg.spike_probability is not None:
        sensor.spikeProbability = [cfg.spike_probability] * 3
    if cfg.spike_amount is not None:
        sensor.spikeAmount = [cfg.spike_amount] * 3
    if cfg.fault_state != "nominal":
        axes = range(3) if cfg.axis is None else [cfg.axis]
        for axis in axes:
            sensor.setFaultState(axis, _MAGNETOMETER_FAULTS[cfg.fault_state])
    sensor.magInMsg.subscribeTo(field_msg)
    sensor.stateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    apply_params(sensor, cfg.params, f"sensor {sensor.ModelTag!r}")
    if armed:
        _seed_rng(sensor)
    _finalize(ctx, bundle, sensor, cfg)


_MAGNETOMETER_FAULTS: dict[str, int] = {
    "stuck_current": magnetometer.MAG_FAULT_STUCK_CURRENT,
    "stuck_value": magnetometer.MAG_FAULT_STUCK_VALUE,
    "spiking": magnetometer.MAG_FAULT_SPIKING,
}
"""``MagFaultState_t`` values addressed by name in ``fault_state``."""


@sensor_builder("gpsReceiver")
def _build_gps_receiver(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: GpsReceiverConfig
) -> None:
    """Instantiate a GNSS receiver: ``SimpleNav`` with orbit errors only."""
    nav = simpleNav.SimpleNav()
    nav.ModelTag = f"{bundle.config.name}_{cfg.name}"
    sigma = [cfg.pos_sigma_m] * 3 + [cfg.vel_sigma_m_s] * 3 + [0.0] * 12
    nav.PMatrix = np.diag(sigma)
    nav.walkBounds = [3.0 * s for s in sigma]
    nav.RNGSeed = int(cfg.rng_seed)
    nav.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    apply_params(nav, cfg.params, f"sensor {nav.ModelTag!r}")
    _finalize(ctx, bundle, nav, cfg)


@sensor_builder("relativeNav")
def _build_relative_nav(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: RelativeNavConfig
) -> None:
    """Build the navigator on the FSW task, ahead of the guidance that reads it."""
    sensor = RelativeNavigator(
        bundle.sc.scStateOutMsg,
        ctx.bundles[cfg.target].sc.scStateOutMsg,
        cfg,
        ctx.config.simulation.dt.fsw,
    )
    sensor.ModelTag = f"{bundle.config.name}_{cfg.name}"
    ctx.add_fsw(sensor, priority=RELATIVE_NAV_PRIORITY)
    ctx.register_tag(sensor.ModelTag, sensor)
    bundle.held.append(sensor)
    bundle.sensor_msgs[cfg.name] = (sensor.relOutMsg, cfg.recorder)


@sensor_builder("camera")
def _build_camera(ctx: SimContext, bundle: SpacecraftBundle, cfg: CameraConfig) -> None:
    """Instantiate a pinhole landmark camera pointed at a world body."""
    try:
        from Basilisk.simulation import pinholeCamera
    except ImportError as err:  # pragma: no cover - depends on install extras
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: camera {cfg.name!r} needs the "
            "optional opNav Basilisk feature; install with pip install 'bsk[all]'"
        ) from err
    camera = pinholeCamera.PinholeCamera()
    camera.ModelTag = f"{bundle.config.name}_{cfg.name}"
    camera.dcm_CB = _sigma_to_dcm(cfg.sigma_CB)
    camera.f = cfg.focal_length
    camera.wPixel = cfg.pixel_size
    camera.nxPixel = int(cfg.resolution[0])
    camera.nyPixel = int(cfg.resolution[1])
    if cfg.sun_mask_angle is not None:
        camera.maskSun = cfg.sun_mask_angle
    planet_msg = _target_state_msg(ctx, cfg)
    converter = ephemerisConverter.EphemerisConverter()
    converter.ModelTag = f"{camera.ModelTag}_ephemConverter"
    converter.addSpiceInputMsg(planet_msg)
    camera.ephemerisInMsg.subscribeTo(converter.ephemOutMsgs[0])
    camera.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    for landmark in cfg.landmarks:
        camera.addLandmark(list(landmark.position), list(landmark.normal))
    apply_params(camera, cfg.params, f"sensor {camera.ModelTag!r}")
    if not camera.landmarkOutMsgs:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: camera {cfg.name!r} needs at "
            "least one landmark (landmarks = [{{position = [...], ...}}])"
        )
    ctx.add_dyn(converter)
    ctx.register_tag(converter.ModelTag, converter)
    ctx.add_dyn(camera)
    ctx.register_tag(camera.ModelTag, camera)
    for index, msg in enumerate(camera.landmarkOutMsgs):
        key = cfg.name if index == 0 else f"{cfg.name}_{index + 1}"
        bundle.sensor_msgs[key] = (msg, cfg.recorder)


def _target_state_msg(ctx: SimContext, cfg: CameraConfig) -> Any:
    """Return the camera target's SPICE ephemeris; needs ``[world.spice]``."""
    target = (cfg.target or ctx.config.world.central_body).lower()
    msg = ctx.planet_state_msgs.get(target)
    if msg is None:
        raise BuildError(
            f"camera target {target!r} has no SPICE ephemeris: enable "
            "[world.spice] and list the target under [[world.gravities]]"
        )
    return msg


def _finalize(ctx: SimContext, bundle: SpacecraftBundle, sensor: Any, cfg: Any) -> None:
    """Add the sensor to the dynamics task and register its output message."""
    ctx.add_dyn(sensor)
    ctx.register_tag(sensor.ModelTag, sensor)
    out_msg = _sensor_output_message(sensor, cfg.type)
    bundle.sensor_msgs[cfg.name] = (out_msg, cfg.recorder)


def build_css_constellations(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """Group configured CSS sensors into aggregated sunline constellations."""
    for cluster_cfg in bundle.config.css_constellations:
        constellation = coarseSunSensor.CSSConstellation()
        constellation.ModelTag = f"{bundle.config.name}_cssConst_{cluster_cfg.name}"
        units = []
        for member in cluster_cfg.members:
            sensor = ctx.modules_by_tag.get(f"{bundle.config.name}_{member}")
            if sensor is None or not hasattr(sensor, "cssDataOutMsg"):
                raise BuildError(
                    f"spacecraft {bundle.config.name!r}: css_constellation "
                    f"{cluster_cfg.name!r} member {member!r} is not a built "
                    "coarse sun sensor"
                )
            constellation.appendCSS(sensor)
            n_hat = np.asarray(list(sensor.nHat_B), dtype=float).reshape(-1)
            n_hat = n_hat / np.linalg.norm(n_hat)
            units.append(
                messaging.CSSUnitConfigMsgPayload(
                    nHat_B=[float(component) for component in n_hat],
                    CBias=1.0,
                )
            )
        const_msg = messaging.CSSConfigMsg()
        const_msg.write(messaging.CSSConfigMsgPayload(nCSS=len(units), cssVals=units))
        ctx.add_dyn(constellation)
        ctx.register_tag(constellation.ModelTag, constellation)
        bundle.css_clusters[cluster_cfg.name] = (constellation, const_msg)


def _seed_rng(sensor: Any, seed: int | None = None) -> None:
    """Set the sensor's ``RNGSeed`` when one is declared."""
    if seed is not None:
        sensor.RNGSeed = int(seed)


def _sensor_output_message(sensor: Any, type_name: str) -> Any:
    """Return the primary output message to record for a sensor type."""
    if type_name == "coarseSunSensor":
        return sensor.cssDataOutMsg
    if type_name in ("starTracker", "imuSensor"):
        return sensor.sensorOutMsg
    if type_name == "magnetometer":
        return sensor.tamDataOutMsg
    if type_name == "gpsReceiver":
        return sensor.transOutMsg
    raise BuildError(f"no output message mapping for sensor type {type_name!r}")


def _sigma_to_dcm(sigma: list[float]) -> Any:
    """Convert an MRP orientation to a Basilisk Eigen 3x3 DCM."""
    from Basilisk.utilities import RigidBodyKinematics as rbk
    from Basilisk.utilities import simHelpers

    c = np.asarray(rbk.MRP2C(sigma), dtype=float).flatten()
    return simHelpers.np2EigenMatrix3d(c)
