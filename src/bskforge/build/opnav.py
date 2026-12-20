#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Optical navigation: image processing, measurements and filters on a camera.

The flight software is built before the cameras, so it reads the measurement and
the orbit estimate from C gateway messages that the modules here author. The
modules run after the rest of the flight software, which sees them a step late.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    centerRadiusCNN,
    faultDetection,
    horizonOpNav,
    houghCircles,
    limbFinding,
    pixelLineConverter,
    relativeODuKF,
)

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.forces import attitude_msg
from bskforge.errors import BuildError
from bskforge.schema.opnav import (
    FAULT_MODES,
    OPNAV_BODIES,
    ImageProcessingConfig,
    OpNavConfig,
)


def opnav_measurement_msg(bundle: SpacecraftBundle) -> Any:
    """The gateway ``OpNavMsg_C`` that carries the vehicle's measurement."""
    gateway = bundle.fsw.get("opnav_measurement")
    if gateway is None:
        gateway = messaging.OpNavMsg_C()
        gateway.write(messaging.OpNavMsgPayload())
        bundle.fsw["opnav_measurement"] = gateway
    return gateway


def opnav_nav_msg(bundle: SpacecraftBundle) -> Any:
    """The gateway ``NavTransMsg_C`` that carries the vehicle's orbit estimate.

    It starts at the initial orbit, where the filter starts.
    """
    gateway = bundle.fsw.get("opnav_nav")
    if gateway is None:
        gateway = messaging.NavTransMsg_C()
        payload = messaging.NavTransMsgPayload()
        payload.r_BN_N = _initial_state(bundle)[:3]
        payload.v_BN_N = _initial_state(bundle)[3:]
        gateway.write(payload)
        bundle.fsw["opnav_nav"] = gateway
    return gateway


def _initial_state(bundle: SpacecraftBundle) -> list[float]:
    hub = bundle.sc.hub
    r0 = np.asarray(hub.r_CN_NInit, dtype=float).ravel().tolist()
    v0 = np.asarray(hub.v_CN_NInit, dtype=float).ravel().tolist()
    return r0 + v0


def camera_config_msg(ctx: SimContext, camera_id: int) -> Any:
    """A ``CameraConfigMsg`` written once from the ``[[camera]]`` entry."""
    cache: dict[int, Any] = ctx.__dict__.setdefault("_camera_configs", {})
    if camera_id in cache:
        return cache[camera_id]
    cam = next(c for c in ctx.config.camera if c.camera_id == camera_id)
    payload = messaging.CameraConfigMsgPayload()
    payload.cameraID = cam.camera_id
    payload.resolution = list(cam.resolution)
    payload.fieldOfView = cam.field_of_view
    payload.sigma_CB = list(cam.sigma_CB)
    payload.cameraPos_B = list(cam.camera_pos_B)
    payload.isOn = 1
    msg = messaging.CameraConfigMsg().write(payload)
    cache[camera_id] = msg
    return msg


def build_opnav(ctx: SimContext) -> None:
    """Build every vehicle's optical navigation on its camera."""
    for bundle in ctx.bundles.values():
        fsw = bundle.config.fsw
        if fsw is not None and fsw.opnav is not None:
            _build(ctx, bundle, fsw.opnav)


def _build(ctx: SimContext, bundle: SpacecraftBundle, cfg: OpNavConfig) -> None:
    name = bundle.config.name
    camera = ctx.cameras.get(cfg.camera)
    if camera is None:
        raise BuildError(
            f"spacecraft {name!r}: opnav camera {cfg.camera} was not built"
        )
    planet = OPNAV_BODIES[cfg.target.lower()]
    config_msg = camera_config_msg(ctx, cfg.camera)
    att_msg = attitude_msg(ctx, bundle)
    primary = _measure(
        ctx, bundle, cfg.processing, camera, config_msg, att_msg, planet, "primary"
    )
    measurement = opnav_measurement_msg(bundle)
    if cfg.fault_detection is None:
        messaging.OpNavMsg_C_addAuthor(primary, measurement)
    else:
        secondary = _measure(
            ctx,
            bundle,
            cfg.fault_detection.processing,
            camera,
            config_msg,
            att_msg,
            planet,
            "secondary",
        )
        fault = faultDetection.faultDetection()
        fault.ModelTag = f"{name}_faultDetection"
        fault.sigmaFault = cfg.fault_detection.sigma
        fault.faultMode = FAULT_MODES[cfg.fault_detection.mode]
        fault.navMeasPrimaryInMsg.subscribeTo(primary)
        fault.navMeasSecondaryInMsg.subscribeTo(secondary)
        fault.cameraConfigInMsg.subscribeTo(config_msg)
        fault.attInMsg.subscribeTo(att_msg)
        _add(ctx, fault)
        messaging.OpNavMsg_C_addAuthor(fault.opNavOutMsg, measurement)
    ctx.add_scenario_recorder(f"{name}.opnav", measurement, task=FSW_TASK)
    if cfg.filter is not None:
        _build_filter(ctx, bundle, cfg, measurement)


def _measure(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    processing: ImageProcessingConfig,
    camera: Any,
    config_msg: Any,
    att_msg: Any,
    planet: int,
    role: str,
) -> Any:
    """Image processing then its measurement; return the ``OpNavMsg_C``."""
    name = bundle.config.name
    tag = f"{name}_{role}"
    if processing.type == "limbFinding":
        finder = limbFinding.LimbFinding()
        finder.ModelTag = f"{tag}_limbFinding"
        finder.cannyThreshLow = processing.canny_low
        finder.cannyThreshHigh = processing.canny_high
        finder.blurrSize = processing.blur_px
        finder.limbNumThresh = processing.min_points
        finder.imageInMsg.subscribeTo(camera.imageOutMsg)
        _add(ctx, finder)
        relabel = _PlanetLabel(finder.opnavLimbOutMsg, planet, limb=True)
        relabel.ModelTag = f"{tag}_planetLabel"
        _add_python(ctx, bundle, relabel)
        ctx.add_scenario_recorder(
            f"{name}.opnav_limb_{role}", relabel.outMsg, task=FSW_TASK
        )
        horizon = horizonOpNav.horizonOpNav()
        horizon.ModelTag = f"{tag}_horizonOpNav"
        horizon.planetTarget = planet
        horizon.noiseSF = processing.noise_scale
        horizon.limbInMsg.subscribeTo(relabel.outMsg)
        horizon.cameraConfigInMsg.subscribeTo(config_msg)
        horizon.attInMsg.subscribeTo(att_msg)
        _add(ctx, horizon)
        return horizon.opNavOutMsg
    if processing.type == "houghCircles":
        finder = houghCircles.HoughCircles()
        finder.ModelTag = f"{tag}_houghCircles"
        finder.expectedCircles = 1
        finder.cannyThresh = processing.canny_threshold
        finder.voteThresh = processing.vote_threshold
        finder.houghMinDist = processing.min_distance_px
        finder.houghMinRadius = processing.min_radius_px
        finder.houghMaxRadius = processing.max_radius_px
        finder.blurrSize = processing.blur_px
        finder.noiseSF = processing.noise_scale
        finder.dpValue = 1
    else:
        finder = centerRadiusCNN.CenterRadiusCNN()
        finder.ModelTag = f"{tag}_centerRadiusCNN"
        finder.pathToNetwork = processing.network
        finder.pixelNoise = list(processing.pixel_noise)
    finder.imageInMsg.subscribeTo(camera.imageOutMsg)
    _add(ctx, finder)
    relabel = _PlanetLabel(finder.opnavCirclesOutMsg, planet, limb=False)
    relabel.ModelTag = f"{tag}_planetLabel"
    _add_python(ctx, bundle, relabel)
    ctx.add_scenario_recorder(
        f"{name}.opnav_circles_{role}", relabel.outMsg, task=FSW_TASK
    )
    converter = pixelLineConverter.pixelLineConverter()
    converter.ModelTag = f"{tag}_pixelLineConverter"
    converter.circlesInMsg.subscribeTo(relabel.outMsg)
    converter.cameraConfigInMsg.subscribeTo(config_msg)
    converter.attInMsg.subscribeTo(att_msg)
    _add(ctx, converter)
    return converter.opNavOutMsg


def _build_filter(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: OpNavConfig, measurement: Any
) -> None:
    """``relativeODuKF`` on the measurements, writing the orbit-estimate gateway."""
    assert cfg.filter is not None
    name = bundle.config.name
    state0 = _initial_state(bundle)
    state0[:3] = (np.asarray(state0[:3]) + cfg.filter.initial_error_m).tolist()
    position, velocity = cfg.filter.position_sigma_m, cfg.filter.velocity_sigma_mps
    od = relativeODuKF.relativeODuKF()
    od.ModelTag = f"{name}_relativeODuKF"
    od.opNavInMsg.subscribeTo(measurement)
    od.noiseSF = cfg.filter.noise_scale
    od.stateInit = state0
    od.planetIdInit = OPNAV_BODIES[cfg.target.lower()]
    od.alpha, od.beta, od.kappa = 0.02, 2.0, 0.0
    od.covarInit = np.diag([position**2] * 3 + [velocity**2] * 3).ravel().tolist()
    # Process noise in the filter's internal km and km/s.
    od.qNoise = np.diag([1e-6] * 3 + [1e-8] * 3).ravel().tolist()
    _add(ctx, od)
    messaging.NavTransMsg_C_addAuthor(od.navStateOutMsg, opnav_nav_msg(bundle))
    ctx.add_scenario_recorder(f"{name}.opnav_filter", od.filtDataOutMsg, task=FSW_TASK)


def _add(ctx: SimContext, module: Any) -> None:
    ctx.add_fsw(module)
    ctx.register_tag(module.ModelTag, module)


def _add_python(ctx: SimContext, bundle: SpacecraftBundle, module: Any) -> None:
    ctx.add_fsw(module)
    bundle.held.append(module)


class _PlanetLabel(sysModel.SysModel):
    """Re-publish circles or limb points labelled with the target body.

    Basilisk 2.12.2's image processing labels every finding as Mars (2); the
    measurement modules take the body's radius from that label.
    """

    def __init__(self, source: Any, planet: int, limb: bool) -> None:
        super().__init__()
        kind = "OpNavLimbMsg" if limb else "OpNavCirclesMsg"
        self.reader = getattr(messaging, f"{kind}Reader")()
        self.reader.subscribeTo(source)
        self.outMsg = getattr(messaging, kind)()
        self.planet = planet
        self.limb = limb

    def UpdateState(self, CurrentSimNanos: int) -> None:
        if not self.reader.isWritten():
            return
        payload = self.reader()
        if payload.valid:
            if self.limb:
                payload.planetIds = self.planet
            else:
                ids = list(payload.planetIds)
                ids[0] = self.planet
                payload.planetIds = ids
        self.outMsg.write(payload, CurrentSimNanos, self.moduleID)
