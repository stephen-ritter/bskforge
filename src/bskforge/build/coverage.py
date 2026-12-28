#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Coverage build phase: imaging strips, ground mapping and vehicle access.

Strips are built before flight software, which can point at them.
"""

from __future__ import annotations

from math import cos, radians, sin

import numpy as np
from Basilisk.simulation import groundMapping, spacecraftLocation, stripLocation

from bskforge.build.context import SimContext
from bskforge.build.environment import ensure_eclipse_msg
from bskforge.build.registry import apply_params
from bskforge.schema.coverage import SurfacePoint


def build_strips(ctx: SimContext) -> None:
    """One ``stripLocation`` per ``[[strip]]``, with access for each listing vehicle."""
    if not ctx.config.strip:
        return
    planet_msg = ctx.rotating_planet_msg()
    radius = float(ctx.central_body.radEquator)
    for strip in ctx.config.strip:
        module = stripLocation.StripLocation()
        module.ModelTag = f"strip_{strip.name}"
        module.planetRadius = radius
        module.specifyLocationStart(
            radians(strip.start.lat), radians(strip.start.long), strip.start.elevation
        )
        module.specifyLocationEnd(
            radians(strip.end.lat), radians(strip.end.long), strip.end.elevation
        )
        module.acquisitionSpeed = strip.speed * 1e-9  # [m/ns]
        module.preImagingTime = strip.lead_time * 1e9  # [ns]
        module.minimumElevation = radians(strip.min_elevation)
        if strip.max_range is not None:
            module.maximumRange = strip.max_range
        module.planetInMsg.subscribeTo(planet_msg)
        for vehicle, bundle in ctx.bundles.items():
            if strip.name not in bundle.config.strips:
                continue
            module.addSpacecraftToModel(bundle.sc.scStateOutMsg)
            msg = module.accessOutMsgs[len(module.accessOutMsgs) - 1]
            ctx.add_scenario_recorder(f"strip_{strip.name}.{vehicle}.access", msg)
        apply_params(module, strip.params, f"strip {module.ModelTag!r}")
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.add_scenario_recorder(
            f"strip_{strip.name}.state", module.currentStripStateOutMsg
        )
        ctx.strip_mods[strip.name] = module


def build_ground_mapping(ctx: SimContext) -> None:
    """A ``groundMapping`` per vehicle with ``[spacecraft.ground_mapping]``."""
    radius = float(ctx.central_body.radEquator) if ctx.config.spacecraft else 0.0
    for vehicle, bundle in ctx.bundles.items():
        cfg = bundle.config.ground_mapping
        if cfg is None:
            continue
        module = groundMapping.GroundMapping()
        module.ModelTag = f"{vehicle}_groundMapping"
        module.minimumElevation = radians(cfg.min_elevation)
        if cfg.max_range is not None:
            module.maximumRange = cfg.max_range
        module.cameraPos_B = list(cfg.position_B)
        module.nHat_B = list(_unit(cfg.boresight_B))
        module.halfFieldOfView = radians(cfg.half_angle_deg)
        module.planetInMsg.subscribeTo(ctx.rotating_planet_msg())
        module.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        for point in cfg.surface_points():
            module.addPointToModel(_planet_fixed(point, radius))
        apply_params(module, cfg.params, f"ground_mapping {module.ModelTag!r}")
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        for index, msg in enumerate(module.accessOutMsgs):
            ctx.add_scenario_recorder(f"{vehicle}.mapping.{index}", msg)


def build_vehicle_access(ctx: SimContext) -> None:
    """A ``spacecraftLocation`` per ``[[spacecraft.vehicle_access]]`` entry."""
    for vehicle, bundle in ctx.bundles.items():
        for cfg in bundle.config.vehicle_access:
            module = spacecraftLocation.SpacecraftLocation()
            module.ModelTag = f"{vehicle}_{cfg.name}"
            # The central body is a sphere of its equatorial radius.
            module.rEquator = module.rPolar = float(ctx.central_body.radEquator)
            module.r_LB_B = list(cfg.position_B)
            if cfg.boresight_B is not None and cfg.half_angle_deg is not None:
                module.aHat_B = list(_unit(cfg.boresight_B))
                module.theta = radians(cfg.half_angle_deg)
            if cfg.max_range is not None:
                module.maximumRange = cfg.max_range
            module.primaryScStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
            module.planetInMsg.subscribeTo(ctx.rotating_planet_msg())
            if cfg.sun_half_angle_deg is not None:
                module.theta_solar = radians(cfg.sun_half_angle_deg)
                module.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
            if cfg.min_illumination is not None:
                module.min_illumination_factor = cfg.min_illumination
                module.eclipseInMsg.subscribeTo(ensure_eclipse_msg(ctx, bundle))
            if cfg.max_view_angle_deg is not None:
                module.theta_view = radians(cfg.max_view_angle_deg)
            if cfg.avoid_glare:
                module.useGlareConstraint = True
                module.glareThreshold = cfg.glare_threshold
                module.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
            for other in cfg.vehicles:
                module.addSpacecraftToModel(ctx.bundles[other].sc.scStateOutMsg)
            apply_params(module, cfg.params, f"vehicle_access {module.ModelTag!r}")
            ctx.add_dyn(module)
            ctx.register_tag(module.ModelTag, module)
            for other, msg in zip(cfg.vehicles, module.accessOutMsgs, strict=True):
                ctx.add_scenario_recorder(f"{vehicle}.{cfg.name}.{other}", msg)


def _unit(vector: list[float]) -> np.ndarray:
    array = np.asarray(vector, dtype=float)
    return array / np.linalg.norm(array)


def _planet_fixed(point: SurfacePoint, radius: float) -> list[float]:
    """``point``'s planet-fixed position on a sphere of ``radius`` [m]."""
    lat, lon = radians(point.lat), radians(point.long)
    distance = radius + point.elevation
    return [
        distance * cos(lat) * cos(lon),
        distance * cos(lat) * sin(lon),
        distance * sin(lat),
    ]
