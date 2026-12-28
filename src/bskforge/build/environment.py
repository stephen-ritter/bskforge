#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Environment build phase: field, atmosphere, wind, eclipse, flux and albedo models.

Vehicles with identical configuration share one module; solar flux, Earth radiation
and albedo are per vehicle. ``[spacecraft.environment]`` is deep-merged over the
global ``[environment]`` section.
"""

from __future__ import annotations

import json
import math
from typing import Any

import numpy as np
from Basilisk.simulation import (
    albedo,
    earthRadiationModel,
    eclipse,
    exponentialAtmosphere,
    magneticFieldCenteredDipole,
    magneticFieldWMM,
    msisAtmosphere,
    solarFlux,
    spaceWeatherData,
    tabularAtmosphere,
    zeroWindModel,
)
from Basilisk.utilities import (
    macros,
    orbitalMotion,
    simHelpers,
    simSetPlanetEnvironment,
)
from Basilisk.utilities.readAtmTable import readAtmTable
from Basilisk.utilities.supportDataTools.dataFetcher import (
    DataFile,
    get_path,
)

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.environment import (
    ATMOSPHERE_TABLES,
    AlbedoConfig,
    AtmosphereConfig,
    EarthRadiationConfig,
    EnvironmentSection,
    MagneticFieldConfig,
)

#: Planets with analytic dipole / exponential presets in Basilisk.
DIPOLE_PRESET_PLANETS = (
    "earth",
    "mercury",
    "jupiter",
    "saturn",
    "uranus",
    "neptune",
)
ATMO_PRESET_PLANETS = ("earth",)
POLAR_RADII_M = {
    "earth": orbitalMotion.RP_EARTH * 1e3,
    "mars": orbitalMotion.RP_MARS * 1e3,
}

#: Kinds whose modules are shared per-configuration and per-planet.
MAGNETIC_FIELD = "magnetic_field"
ATMOSPHERE = "atmosphere"
WIND = "wind"
ECLIPSE = "eclipse"

#: Dynamics-task order of a midpoint atmosphere: ahead of the vehicles (-1), whose
#: last states it advances half a step. Its drag effectors follow it directly.
MIDPOINT_PRIORITY = 5


def albedo_key(css: str) -> str:
    """The ``ctx.env_msgs`` kind of the albedo message for coarse sun sensor ``css``."""
    return f"albedo:{css}"


def resolve_environment(
    global_env: EnvironmentSection | None,
    vehicle_env: EnvironmentSection | None,
) -> EnvironmentSection | None:
    """Deep-merge a vehicle environment over the global one; ``None`` if empty."""
    if global_env is None and vehicle_env is None:
        return None
    base = _set_fields(global_env)
    override = _set_fields(vehicle_env)
    merged = {**base, **override}
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merged[key] = {**base[key], **value}
    section = EnvironmentSection.model_validate(merged)
    return None if section.is_empty() else section


def _set_fields(section: EnvironmentSection | None) -> dict[str, Any]:
    """The fields a section's TOML set, so validation restores every default."""
    if section is None:
        return {}
    return section.model_dump(mode="json", exclude_none=True, exclude_unset=True)


def build_environment(ctx: SimContext) -> None:
    """Create shared environment modules and fill ``ctx.env_msgs[(sc, kind)]``."""
    for bundle in ctx.bundles.values():
        env = resolve_environment(ctx.config.environment, bundle.config.environment)
        bundle.resolved_env = env
        if env is None:
            continue
        if env.magnetic_field is not None:
            _attach_magnetic_field(ctx, bundle, env.magnetic_field)
        if env.atmosphere is not None:
            _attach_atmosphere(ctx, bundle, env.atmosphere)
            if env.atmosphere.wind == "corotating":
                _attach_wind(ctx, bundle, env.atmosphere.midpoint)
        if env.eclipse is not None:
            _attach_eclipse(ctx, bundle, env.eclipse)
        if env.solar_flux is not None:
            _attach_solar_flux(ctx, bundle)
        if env.earth_radiation is not None:
            _attach_earth_radiation(ctx, bundle, env.earth_radiation)
        if env.albedo is not None:
            _attach_albedo(ctx, bundle, env.albedo)


# --- magnetic field ---------------------------------------------------------


def _attach_magnetic_field(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: MagneticFieldConfig
) -> None:
    """Get-or-create the magnetic-field module and attach this vehicle."""
    planet = ctx.config.world.central_body.lower()
    key = (MAGNETIC_FIELD, _signature(cfg, planet))
    module = ctx.env_modules.get(key)
    if module is None:
        if cfg.type == "wmm":
            module = magneticFieldWMM.MagneticFieldWMM()
            module.ModelTag = f"{planet}_wmm"
            wmm_path = get_path(DataFile.MagneticFieldData.WMM)
            module.configureWMMFile(str(wmm_path))
            epoch = ctx.config.world.epoch
            if epoch:
                epoch_msg = simHelpers.timeStringToGregorianUTCMsg(epoch)
                module.epochInMsg.subscribeTo(epoch_msg)
        else:
            module = magneticFieldCenteredDipole.MagneticFieldCenteredDipole()
            module.ModelTag = f"{planet}_dipole"
            if planet in DIPOLE_PRESET_PLANETS:
                simSetPlanetEnvironment.centeredDipoleMagField(module, planet)
            elif not cfg.params:
                raise BuildError(
                    f"magnetic_field: no centered-dipole preset for "
                    f"{planet!r}; supply dipole coefficients in params "
                    "(g10, g11, h11, planetRadius)"
                )
        apply_params(module, cfg.params, f"magnetic_field {module.ModelTag!r}")
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.env_modules[key] = module
    index = len(module.scStateInMsgs)
    module.addSpacecraftToModel(bundle.sc.scStateOutMsg)
    ctx.env_msgs[(bundle.config.name, MAGNETIC_FIELD)] = module.envOutMsgs[index]


# --- atmosphere -------------------------------------------------------------


def _attach_atmosphere(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: AtmosphereConfig
) -> None:
    """Get-or-create the atmosphere module and attach this vehicle."""
    ctx.env_msgs[(bundle.config.name, ATMOSPHERE)] = atmosphere_msg(
        ctx, cfg, bundle.sc.scStateOutMsg
    )


def atmosphere_msg(ctx: SimContext, cfg: AtmosphereConfig, state_msg: Any) -> Any:
    """The ``AtmoPropsMsg`` of the shared atmosphere at ``state_msg``'s position."""
    planet = ctx.config.world.central_body.lower()
    key = (ATMOSPHERE, _signature(cfg, planet))
    module = ctx.env_modules.get(key)
    if module is None:
        if cfg.type == "msis":
            module = msisAtmosphere.MsisAtmosphere()
            module.ModelTag = f"{planet}_msis"
            if cfg.space_weather_file is not None:
                weather = _space_weather(ctx, cfg.space_weather_file)
                for index, msg in enumerate(weather.swDataOutMsgs):
                    module.swDataInMsgs[index].subscribeTo(msg)
            else:
                for index, value in enumerate(_sw_values(cfg)):
                    module.swDataInMsgs[index].subscribeTo(_sw_payload(ctx, value))
            epoch = ctx.config.world.epoch
            if epoch:
                module.epochInMsg.subscribeTo(_epoch_msg(ctx, epoch))
            elif cfg.solar_time == "apparent":
                raise BuildError(
                    'atmosphere: solar_time = "apparent" depends on the date; set '
                    "[world].epoch"
                )
            module.setUseApparentSolarTime(cfg.solar_time == "apparent")
            module.setUseApHistory(cfg.ap_history)
        elif cfg.type == "tabular":
            module = _tabular_atmosphere(ctx, cfg, planet)
        else:
            module = exponentialAtmosphere.ExponentialAtmosphere()
            module.ModelTag = f"{planet}_expoAtmo"
            if planet in ATMO_PRESET_PLANETS:
                simSetPlanetEnvironment.exponentialAtmosphere(module, planet)
            elif not cfg.params:
                raise BuildError(
                    f"atmosphere: no exponential preset for {planet!r}; "
                    "set profile parameters in params (baseDensity, "
                    "scaleHeight, planetRadius)"
                )
        if cfg.oblate:
            module.setPlanetPolarRadius(_polar_radius(planet))
            module.planetPosInMsg.subscribeTo(ctx.rotating_planet_msg())
        apply_params(module, cfg.params, f"atmosphere {module.ModelTag!r}")
        _add_air(ctx, module, cfg.midpoint)
        ctx.register_tag(module.ModelTag, module)
        ctx.env_modules[key] = module
    index = len(module.scStateInMsgs)
    module.addSpacecraftToModel(state_msg)
    return module.envOutMsgs[index]


def _add_air(ctx: SimContext, module: Any, midpoint: bool) -> None:
    """Schedule a density or wind module after the vehicles, or midpoint ahead."""
    if midpoint:
        module.setExtrapolateScStateToStepMidpoint(True)
        ctx.add_dyn(module, priority=MIDPOINT_PRIORITY)
    else:
        ctx.add_dyn(module)


def _polar_radius(planet: str) -> float:
    """The planet's polar radius [m]; Basilisk's presets are spheres."""
    polar = POLAR_RADII_M.get(planet)
    if polar is None:
        raise BuildError(
            f"atmosphere: no polar radius for {planet!r}; oblate works for "
            + ", ".join(sorted(POLAR_RADII_M))
        )
    return polar


def _tabular_atmosphere(ctx: SimContext, cfg: AtmosphereConfig, planet: str) -> Any:
    """A ``TabularAtmosphere`` from a support-data table or the inline profile."""
    module = tabularAtmosphere.TabularAtmosphere()
    module.ModelTag = f"{planet}_tabularAtmo"
    if cfg.table is not None:
        path = str(get_path(DataFile.AtmosphereData[cfg.table]))
        altitudes, densities, temperatures = readAtmTable(
            path, ATMOSPHERE_TABLES[cfg.table]
        )
    else:
        altitudes, densities = cfg.altitude_m or [], cfg.density or []
        temperatures = cfg.temperature_K or []
    module.altList = tabularAtmosphere.DoubleVector([float(a) for a in altitudes])
    module.rhoList = tabularAtmosphere.DoubleVector([float(r) for r in densities])
    module.tempList = tabularAtmosphere.DoubleVector([float(t) for t in temperatures])
    radius = float(ctx.central_body.radEquator) if ctx.central_body is not None else 0.0
    if radius <= 0.0:
        raise BuildError(
            f"a tabular atmosphere measures altitude from {planet!r}'s radius, "
            "which is unset; give the central body a radius"
        )
    module.planetRadius = radius
    return module


def _space_weather(ctx: SimContext, path_str: str) -> Any:
    """The ``spaceWeatherData`` module reading the CSV at the scenario epoch."""
    epoch = ctx.config.world.epoch
    if not epoch:
        raise BuildError(
            "space_weather_file is read by date: set [world].epoch, e.g. "
            '"2026-01-01 00:00:00.0 TDB"'
        )
    key = ("space_weather", path_str)
    module = ctx.env_modules.get(key)
    if module is None:
        module = spaceWeatherData.SpaceWeatherData()
        module.ModelTag = "spaceWeather"
        module.loadSpaceWeatherFile(str(ctx.scenario_path(path_str)))
        module.epochInMsg.subscribeTo(_epoch_msg(ctx, epoch))
        ctx.add_dyn(module, priority=10)
        ctx.register_tag(module.ModelTag, module)
        ctx.env_modules[key] = module
    return module


# --- wind --------------------------------------------------------------------


def _attach_wind(ctx: SimContext, bundle: SpacecraftBundle, midpoint: bool) -> None:
    """Attach this vehicle to the central body's co-rotating air model."""
    planet = ctx.config.world.central_body.lower()
    key = (WIND, f"{planet}:{midpoint}")
    module = ctx.env_modules.get(key)
    if module is None:
        module = zeroWindModel.ZeroWindModel()
        module.ModelTag = f"{planet}_wind"
        module.planetPosInMsg.subscribeTo(ctx.central_state_msg())
        if ctx.config.world.spice.enabled:
            module.setUseSpiceOmegaFlag(True)
        else:
            module.setPlanetOmega_N(list(_spin_N(ctx, planet)))
        _add_air(ctx, module, midpoint)
        ctx.register_tag(module.ModelTag, module)
        ctx.env_modules[key] = module
    index = len(module.scStateInMsgs)
    module.addSpacecraftToModel(bundle.sc.scStateOutMsg)
    ctx.env_msgs[(bundle.config.name, WIND)] = module.envOutMsgs[index]


#: Earth's sidereal spin about its pole [rad/s].
EARTH_SPIN_RAD_S = 7.2921159e-5


def _spin_N(ctx: SimContext, planet: str) -> np.ndarray:
    """The central body's spin vector in the inertial frame [rad/s], without SPICE."""
    body = next(
        (b for b in ctx.config.world.gravities if b.name.lower() == planet), None
    )
    if body is not None and body.rotation is not None:
        ra = math.radians(body.rotation.ra_deg)
        dec = math.radians(body.rotation.dec_deg)
        pole = np.array(
            [math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)]
        )
        return pole * (2.0 * math.pi / body.rotation.period_s)
    if planet == "earth":
        return np.array([0.0, 0.0, EARTH_SPIN_RAD_S])
    raise BuildError(
        f'wind = "corotating" needs {planet!r} to spin: give it a rotation in '
        "[world.gravities], or enable [world.spice]"
    )


#: MSIS space-weather inputs: 21 Ap values (daily, then 3-hourly back 57 h), then
#: the 81-day mean and the previous day's F10.7.
MSIS_AP_INPUTS = 21
MSIS_F107_INPUTS = 2


def _sw_values(cfg: AtmosphereConfig) -> list[float]:
    """Every MSIS space-weather input, held constant at the configured Ap and F10.7."""
    return [cfg.ap] * MSIS_AP_INPUTS + [cfg.f107] * MSIS_F107_INPUTS


def _sw_payload(ctx: SimContext, value: float) -> Any:
    """Create a static solar-weather data message, held on the context."""
    from Basilisk.architecture import messaging

    payload = messaging.SwDataMsgPayload()
    payload.dataValue = float(value)
    msg = messaging.SwDataMsg()
    msg.write(payload)
    ctx.hold(payload, msg)
    return msg


def _epoch_msg(ctx: SimContext, epoch: str) -> Any:
    """Create the scenario epoch as a static UTC message, held on the context."""
    msg = simHelpers.timeStringToGregorianUTCMsg(epoch)
    ctx.hold(msg)
    return msg


# --- eclipse -----------------------------------------------------------------


def ensure_eclipse_msg(
    ctx: SimContext, bundle: SpacecraftBundle, params: dict[str, Any] | None = None
) -> Any:
    """Return this vehicle's eclipse message, creating the shared module once.

    ``params`` apply only when this call creates the module.
    """
    key = (bundle.config.name, ECLIPSE)
    existing = ctx.env_msgs.get(key)
    if existing is not None:
        return existing
    if ctx.eclipse is None:
        module = eclipse.Eclipse()
        module.ModelTag = "eclipse"
        module.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
        if ctx.central_body is not None:
            module.rEqCustom = float(ctx.central_body.radEquator)
        apply_params(module, params or {}, f"eclipse {module.ModelTag!r}")
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.eclipse = module
    index = len(ctx.eclipse.positionInMsgs)
    ctx.eclipse.addSpacecraftToModel(bundle.sc.scStateOutMsg)
    ctx.eclipse.addPlanetToModel(ctx.central_state_msg())
    msg = ctx.eclipse.eclipseOutMsgs[index]
    ctx.env_msgs[key] = msg
    return msg


def _attach_eclipse(ctx: SimContext, bundle: SpacecraftBundle, cfg: Any) -> None:
    """Create (once) the shared eclipse module and attach this vehicle."""
    ensure_eclipse_msg(ctx, bundle, cfg.params)


# --- radiation at the vehicle -------------------------------------------------


def _attach_solar_flux(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """A ``solarFlux`` module for this vehicle, recorded as ``<vehicle>.solar_flux``."""
    name = bundle.config.name
    module = solarFlux.SolarFlux()
    module.ModelTag = f"{name}_solarFlux"
    module.sunPositionInMsg.subscribeTo(ctx.ensure_sun_msg())
    module.spacecraftStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    eclipse_msg = ctx.env_msgs.get((name, ECLIPSE))
    if eclipse_msg is not None:
        module.eclipseInMsg.subscribeTo(eclipse_msg)
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    ctx.add_scenario_recorder(f"{name}.solar_flux", module.solarFluxOutMsg)


def _attach_earth_radiation(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: EarthRadiationConfig
) -> None:
    """An ``earthRadiationModel`` for this vehicle, as ``<vehicle>.earth_radiation``."""
    name = bundle.config.name
    module = earthRadiationModel.EarthRadiationModel()
    module.ModelTag = f"{name}_earthRadiation"
    module.spacecraftStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    module.sunPositionInMsg.subscribeTo(ctx.ensure_sun_msg())
    module.planetInMsg.subscribeTo(
        earth_state_msg(ctx, "[environment.earth_radiation]")
    )
    if cfg.albedo is not None:
        module.albedoAvg = cfg.albedo
    if cfg.ir_flux is not None:
        module.irFluxMean = cfg.ir_flux
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    ctx.add_scenario_recorder(f"{name}.earth_radiation", module.earthRadiationOutMsg)


def earth_state_msg(ctx: SimContext, needed_by: str) -> Any:
    """Earth's state: SPICE's, or the central body's when Earth is central."""
    msg = ctx.planet_state_msgs.get("earth")
    if msg is not None:
        return msg
    if ctx.config.world.central_body.lower() == "earth":
        return ctx.central_state_msg()
    raise BuildError(
        f"{needed_by} needs Earth: make it the central body or list it in "
        "[world.gravities] with [world.spice]"
    )


def _attach_albedo(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: AlbedoConfig
) -> None:
    """One ``albedo`` module feeding each coarse sun sensor of this vehicle."""
    name = bundle.config.name
    sensors = [s for s in bundle.config.sensors if s.type == "coarseSunSensor"]
    if not sensors:
        raise BuildError(
            f"spacecraft {name!r}: [environment.albedo] feeds coarse sun sensors, "
            "and it has none"
        )
    module = albedo.Albedo()
    module.ModelTag = f"{name}_albedo"
    module.spacecraftStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    module.sunPositionInMsg.subscribeTo(ctx.ensure_sun_msg())
    planet_msg = ctx.central_state_msg()
    if cfg.type == "map":
        path = get_path(DataFile.AlbedoData[str(cfg.map)])
        module.addPlanetandAlbedoDataModel(planet_msg, str(path.parent), path.name)
    elif cfg.average is not None:
        module.addPlanetandAlbedoAverageModel(planet_msg, cfg.average, -1, -1)
    else:
        module.addPlanetandAlbedoAverageModel(planet_msg)
    for sensor in sensors:
        module.addInstrumentConfig(
            sensor.fov_deg * macros.D2R, list(sensor.boresight_B), [0.0, 0.0, 0.0]
        )
    apply_params(module, cfg.params, f"albedo {module.ModelTag!r}")
    ctx.add_dyn(module)
    ctx.register_tag(module.ModelTag, module)
    for index, sensor in enumerate(sensors):
        ctx.env_msgs[(name, albedo_key(sensor.name))] = module.albOutMsgs[index]


def _signature(cfg: Any, planet: str) -> str:
    """Stable key for one environment model configuration."""
    return json.dumps(
        {
            "planet": planet,
            "type": cfg.type,
            "params": cfg.params,
            **{
                k: v
                for k, v in cfg.model_dump(mode="json").items()
                if k not in ("type", "params")
            },
        },
        sort_keys=True,
        default=str,
    )
