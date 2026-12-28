#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Environment models: ``[environment]`` and per-vehicle overrides."""

from __future__ import annotations

from itertools import pairwise
from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel


class MagneticFieldConfig(PassthroughModel):
    """Planetary magnetic field: ``[environment.magnetic_field]``.

    Attributes:
        type: ``"centered_dipole"`` (analytic, preset coefficients for
            Earth/Jupiter) or ``"wmm"`` (World Magnetic Model file, epoch
            taken from ``[world].epoch`` when set).
    """

    type: Literal["centered_dipole", "wmm"] = "centered_dipole"


#: Basilisk support-data atmosphere tables and the reader each needs.
ATMOSPHERE_TABLES = {
    "USStandardAtmosphere1976": "StdAtm76",
    "EarthGRAMNominal": "EarthGRAM",
    "NRLMSISE00Nominal": "MSIS",
    "MarsGRAMNominal": "MarsGRAM",
    "VenusGRAMNominal": "VenusGRAM",
    "JupiterGRAMNominal": "JupiterGRAM",
    "UranusGRAMNominal": "UranusGRAM",
    "TitanGRAMNominal": "TitanGRAM",
}


class AtmosphereConfig(PassthroughModel):
    """Planetary atmosphere: ``[environment.atmosphere]``.

    Attributes:
        type: ``"exponential"`` (preset profile), ``"msis"`` (NRLMSISE-00) or
            ``"tabular"`` (density and temperature interpolated by altitude).
        ap: Geomagnetic Ap index used by MSIS, for the daily and every
            3-hourly input.
        f107: F10.7 cm solar radio flux used by MSIS, for the 81-day mean and
            the previous day. MSIS also reads ``[world].epoch`` when set.
        space_weather_file: CelesTrak space-weather CSV (``SW-All.csv``
            columns) MSIS reads by date from ``[world].epoch``, in place of
            ``ap`` and ``f107``; a relative path is from the scenario file.
        table: Basilisk support-data table for ``"tabular"``.
        altitude_m: Altitudes of an inline ``"tabular"`` profile [m], rising.
        density: Density at each altitude [kg/m^3].
        temperature_K: Temperature at each altitude [K].
        wind: ``"corotating"`` gives drag the air velocity of an atmosphere
            turning with the central body; ``"none"`` leaves the air still.
        midpoint: Give drag the density and wind halfway through each dynamics
            step instead of at its start, for steps up to about 2 s. The position
            is advanced in a straight line, so longer steps lose accuracy.
        oblate: Measure altitude, and MSIS's latitude, from the central body's
            ellipsoid instead of a sphere of its equatorial radius (Earth, Mars).
        solar_time: Local solar time MSIS uses; ``"apparent"`` adds the equation
            of time and needs ``[world].epoch``.
        ap_history: Give MSIS the 3-hourly Ap history of ``space_weather_file``
            instead of the daily mean.
    """

    type: Literal["exponential", "msis", "tabular"] = "exponential"
    ap: float = Field(4.0, ge=0, description="Ap index, every MSIS Ap input")
    f107: float = Field(
        150.0, ge=0, description="F10.7 flux, mean and previous day (MSIS)"
    )
    space_weather_file: str | None = None
    table: str | None = None
    altitude_m: list[float] | None = None
    density: list[float] | None = None
    temperature_K: list[float] | None = None
    wind: Literal["none", "corotating"] = "none"
    midpoint: bool = False
    oblate: bool = False
    solar_time: Literal["mean", "apparent"] = "mean"
    ap_history: bool = False

    @model_validator(mode="after")
    def _check(self) -> AtmosphereConfig:
        inline = [self.altitude_m, self.density, self.temperature_K]
        if self.type != "tabular" and (
            self.table or any(v is not None for v in inline)
        ):
            raise ValueError("table and the inline profile belong to type tabular")
        if self.type == "tabular":
            given = sum(v is not None for v in inline)
            if (self.table is not None) == (given == 3) or given not in (0, 3):
                raise ValueError(
                    "a tabular atmosphere names a table, or gives altitude_m, "
                    "density and temperature_K together"
                )
            if self.table is not None and self.table not in ATMOSPHERE_TABLES:
                raise ValueError(
                    f"unknown atmosphere table {self.table!r}; one of "
                    + ", ".join(ATMOSPHERE_TABLES)
                )
            if given == 3:
                lengths = {len(v) for v in inline if v is not None}
                altitudes = self.altitude_m or []
                if len(lengths) != 1 or len(altitudes) < 2:
                    raise ValueError(
                        "altitude_m, density and temperature_K need the same "
                        "length, two points at least"
                    )
                if any(b <= a for a, b in pairwise(altitudes)):
                    raise ValueError("altitude_m must rise")
        if self.solar_time != "mean" and self.type != "msis":
            raise ValueError("solar_time belongs to type msis")
        if self.ap_history and self.space_weather_file is None:
            raise ValueError(
                "ap_history reads the 3-hourly Ap of a space_weather_file; name one"
            )
        if self.space_weather_file is not None:
            if self.type != "msis":
                raise ValueError("space_weather_file feeds type msis")
            fixed = {"ap", "f107"} & self.model_fields_set
            if fixed:
                raise ValueError(
                    f"{', '.join(sorted(fixed))} and space_weather_file both set "
                    "MSIS's space weather; keep one"
                )
        return self


class EclipseConfig(PassthroughModel):
    """Planet shadow model: ``[environment.eclipse]``.

    Feeds ``sunEclipseInMsg`` on sun-facing sensors and SRP effectors.
    """

    type: Literal["penumbra"] = "penumbra"


class SolarFluxConfig(ScenarioModel):
    """Solar flux at the vehicle: ``[environment.solar_flux]``.

    ``solarFlux`` scales 1 AU flux by the vehicle's distance from the Sun and
    by the eclipse factor when an ``[environment.eclipse]`` model is set. The
    ``<vehicle>.solar_flux`` stream records it [W/m^2].
    """


class EarthRadiationConfig(ScenarioModel):
    """Earth albedo and infrared at the vehicle: ``[environment.earth_radiation]``.

    ``earthRadiationModel`` integrates reflected sunlight and emitted infrared
    over the visible Earth. The ``<vehicle>.earth_radiation`` stream records
    both fluxes [W/m^2] and the inertial directions they arrive from.

    Attributes:
        albedo: Mean Earth albedo [-]; unset keeps Basilisk's.
        ir_flux: Mean emitted infrared at the surface [W/m^2]; unset keeps
            Basilisk's.
    """

    albedo: float | None = Field(None, ge=0, le=1)
    ir_flux: float | None = Field(None, ge=0)


#: Basilisk support-data albedo maps by planet.
ALBEDO_MAPS = (
    "Earth_ALB_2018_CERES_All_1x1",
    "Earth_ALB_2018_CERES_All_5x5",
    "Earth_ALB_2018_CERES_All_10x10",
    "Earth_ALB_2018_CERES_Clear_1x1",
    "Earth_ALB_2018_CERES_Clear_5x5",
    "Earth_ALB_2018_CERES_Clear_10x10",
    "Mars_ALB_TES_1x1",
    "Mars_ALB_TES_5x5",
    "Mars_ALB_TES_10x10",
)


class AlbedoConfig(PassthroughModel):
    """Planet albedo seen by the coarse sun sensors: ``[environment.albedo]``.

    One ``albedo`` module per vehicle adds the central body's reflected light
    to each ``coarseSunSensor`` through its ``albedoInMsg``.

    Attributes:
        type: ``"average"`` (one albedo over the planet) or ``"map"`` (a
            support-data albedo map).
        average: Albedo for ``"average"``; unset keeps Basilisk's planet value.
        map: Support-data map for ``"map"``. Albedo adds up the map cells
            whose centres the sensor sees, so from low orbit a 5x5 or 10x10
            map can read zero; use a 1x1 map there.
    """

    type: Literal["average", "map"] = "average"
    average: float | None = Field(None, ge=0, le=1)
    map: str | None = None

    @model_validator(mode="after")
    def _check(self) -> AlbedoConfig:
        if (self.type == "map") != (self.map is not None):
            raise ValueError('an albedo map goes with type = "map", and only with it')
        if self.map is not None and self.map not in ALBEDO_MAPS:
            raise ValueError(
                f"unknown albedo map {self.map!r}; one of " + ", ".join(ALBEDO_MAPS)
            )
        if self.average is not None and self.type != "average":
            raise ValueError('average goes with type = "average"')
        return self


class EnvironmentSection(ScenarioModel):
    """``[environment]``: environment models applied to every vehicle.

    A vehicle-level ``[spacecraft.environment]`` table is deep-merged over it.

    Attributes:
        magnetic_field: Field model consumed by magnetometers (and MTBs).
        atmosphere: Density model consumed by drag effectors.
        eclipse: Umbra/penumbra shadow model.
        solar_flux: Solar flux at the vehicle, as a stream.
        earth_radiation: Earth albedo and infrared at the vehicle, as a stream.
        albedo: Planet albedo added to the coarse sun sensors.
    """

    magnetic_field: MagneticFieldConfig | None = None
    atmosphere: AtmosphereConfig | None = None
    eclipse: EclipseConfig | None = None
    solar_flux: SolarFluxConfig | None = None
    earth_radiation: EarthRadiationConfig | None = None
    albedo: AlbedoConfig | None = None

    def is_empty(self) -> bool:
        """Return whether no model is configured."""
        return (
            self.magnetic_field is None
            and self.atmosphere is None
            and self.eclipse is None
            and self.solar_flux is None
            and self.earth_radiation is None
            and self.albedo is None
        )
