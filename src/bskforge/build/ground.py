#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Ground-station build phase: one ``GroundLocation`` per ``[[ground_station]]``.

Each referencing vehicle is added to the station's access list, exposed as
``ctx.ground_access_msgs[(station, vehicle)]``. Stations use
``ctx.rotating_planet_msg()`` so ground tracks rotate without SPICE. A station
with optics adds one ``groundOpticalVisibility`` per vehicle, and its telescope
one ``groundTelescope``.
"""

from __future__ import annotations

from math import radians
from typing import Any

from Basilisk.simulation import (
    groundLocation,
    groundOpticalVisibility,
    groundTelescope,
)

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import ensure_eclipse_msg
from bskforge.schema.ground import OpticalConfig, TelescopeConfig

#: Input age the optical check accepts [s]: a fixed Sun is written once.
ANY_AGE_S = 1.0e9


def build_ground_stations(ctx: SimContext) -> None:
    """Build every ``[[ground_station]]`` entry and its per-vehicle access."""
    if not ctx.config.ground_station:
        return
    planet_msg = ctx.rotating_planet_msg()
    access = ctx.ground_access_msgs
    for station in ctx.config.ground_station:
        module = groundLocation.GroundLocation()
        module.ModelTag = f"gs_{station.name}"
        module.planetRadius = float(ctx.central_body.radEquator)
        module.specifyLocation(
            radians(station.lat), radians(station.long), station.elevation
        )
        module.minimumElevation = radians(station.min_elevation)
        module.planetInMsg.subscribeTo(planet_msg)
        for vehicle, bundle in ctx.bundles.items():
            if station.name not in bundle.config.ground_stations:
                continue
            module.addSpacecraftToModel(bundle.sc.scStateOutMsg)
            msg = module.accessOutMsgs[len(module.accessOutMsgs) - 1]
            access[(station.name, vehicle)] = msg
            ctx.add_scenario_recorder(f"gs_{station.name}.{vehicle}.access", msg)
        if len(module.accessOutMsgs) > 0:
            # Basilisk refuses to run a location that tracks nothing.
            ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.ground_station_mods[station.name] = module
        if station.optical is None:
            continue
        for vehicle, bundle in ctx.bundles.items():
            if (station.name, vehicle) not in access:
                continue
            visible = _optical_visibility(
                ctx, station.name, station.optical, module, bundle
            )
            mount = station.telescope
            if mount is not None and mount.target == vehicle:
                _telescope(
                    ctx, station.name, mount, access[(station.name, vehicle)], visible
                )


def _optical_visibility(
    ctx: SimContext,
    station: str,
    cfg: OpticalConfig,
    location: Any,
    bundle: SpacecraftBundle,
) -> Any:
    """The message that says the station can see this vehicle in sunlight."""
    vehicle = bundle.config.name
    module = groundOpticalVisibility.GroundOpticalVisibility()
    module.ModelTag = f"gs_{station}_{vehicle}_optical"
    module.setMaxSunElevation(radians(cfg.max_sun_elevation_deg))
    module.setMinSunSeparation(radians(cfg.min_sun_separation_deg))
    module.setMinIlluminationFraction(cfg.min_illumination)
    module.setMaxInputAge(ANY_AGE_S)
    module.groundStateInMsg.subscribeTo(location.currentGroundStateOutMsg)
    module.targetStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    module.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    module.eclipseInMsg.subscribeTo(ensure_eclipse_msg(ctx, bundle))
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    ctx.add_scenario_recorder(
        f"gs_{station}.{vehicle}.optical", module.visibilityOutMsg
    )
    return module.visibilityOutMsg


def _telescope(
    ctx: SimContext, station: str, cfg: TelescopeConfig, access: Any, visible: Any
) -> None:
    """The mount that follows ``cfg.target``."""
    mount = groundTelescope.GroundTelescope()
    mount.ModelTag = f"gs_{station}_telescope"
    mount.setMaxRate([radians(rate) for rate in cfg.max_rate_deg_s])
    mount.setTrackingGain(list(cfg.gain))
    mount.setInitialAngles([radians(angle) for angle in cfg.initial_deg])
    mount.setAzimuthLimits([radians(angle) for angle in cfg.azimuth_limits_deg])
    mount.setElevationLimits([radians(angle) for angle in cfg.elevation_limits_deg])
    mount.setMaxInputAge(max(1.0, 2.0 * ctx.config.simulation.dt.dynamics))
    mount.accessInMsg.subscribeTo(access)
    mount.visibilityInMsg.subscribeTo(visible)
    ctx.add_dyn(mount)
    ctx.register_tag(mount.ModelTag, mount)
    ctx.add_scenario_recorder(f"gs_{station}.telescope_azimuth", mount.azimuthOutMsg)
    ctx.add_scenario_recorder(
        f"gs_{station}.telescope_elevation", mount.elevationOutMsg
    )
