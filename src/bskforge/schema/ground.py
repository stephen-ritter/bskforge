#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Ground stations: ``[[ground_station]]``.

Stations are declared once and referenced by name from ``[[spacecraft]]``. Each
referenced station becomes one Basilisk ``GroundLocation`` that tracks access
for every vehicle referencing it.
"""

from __future__ import annotations

from typing import Annotated

from pydantic import Field, model_validator

from bskforge.schema.base import ScenarioModel
from bskforge.schema.comm import AntennaConfig

AxisPair = Annotated[list[float], Field(min_length=2, max_length=2)]
"""Azimuth then elevation, or a lower then an upper bound."""


class OpticalConfig(ScenarioModel):
    """When a station can see a vehicle in sunlight: ``[ground_station.optical]``.

    ``groundOpticalVisibility`` writes ``gs_<station>.<vehicle>.optical``:
    ``deviceStatus`` is 1 while the station is dark, the vehicle sunlit and the
    line of sight clear of the Sun. It does not look at the horizon; access does.

    Attributes:
        max_sun_elevation_deg: Highest Sun at the station that leaves it dark.
        min_sun_separation_deg: Least angle between the vehicle and the Sun.
        min_illumination: Least sunlit fraction at the vehicle, 0 to 1.
    """

    max_sun_elevation_deg: float = Field(-12.0, ge=-90, le=90)
    min_sun_separation_deg: float = Field(30.0, ge=0, le=180)
    min_illumination: float = Field(0.99, ge=0, le=1)


class TelescopeConfig(ScenarioModel):
    """A mount that tracks one vehicle: ``[ground_station.telescope]``.

    ``groundTelescope`` slews to ``target`` and follows it while the station has
    access and optical visibility, and holds otherwise. It writes
    ``gs_<station>.telescope_azimuth`` and ``gs_<station>.telescope_elevation``.
    Azimuth is from north toward east. Pairs give azimuth, then elevation.

    Attributes:
        target: Vehicle to track; it lists this station.
        max_rate_deg_s: Speed limit of each axis [deg/s].
        gain: Tracking gain of each axis [1/s].
        initial_deg: Mount angles at the start [deg].
        azimuth_limits_deg: Azimuth travel [deg].
        elevation_limits_deg: Elevation travel [deg].
    """

    target: str
    max_rate_deg_s: AxisPair = [5.0, 5.0]
    gain: AxisPair = [0.5, 0.5]
    initial_deg: AxisPair = [0.0, 0.0]
    azimuth_limits_deg: AxisPair = [-180.0, 180.0]
    elevation_limits_deg: AxisPair = [0.0, 90.0]

    @model_validator(mode="after")
    def _check(self) -> TelescopeConfig:
        if min(self.max_rate_deg_s) <= 0 or min(self.gain) <= 0:
            raise ValueError("max_rate_deg_s and gain are above zero on both axes")
        limits = (self.azimuth_limits_deg, self.elevation_limits_deg)
        for axis, start, (low, high) in zip(
            ("azimuth", "elevation"), self.initial_deg, limits, strict=True
        ):
            if not low <= start <= high or low >= high:
                raise ValueError(
                    f"telescope {axis} starts at {start:g} deg, outside its "
                    f"limits {low:g} to {high:g} deg"
                )
        return self


class GroundStationEntry(ScenarioModel):
    """One ground station: ``[[ground_station]]``.

    Attributes:
        lat: Geodetic latitude [deg].
        elevation: Height above the reference sphere [m].
        min_elevation: Minimum access elevation, shared by every vehicle.
        antenna: Station antenna; required for any ``[[spacecraft.link]]`` to
            this station.
        optical: Optical visibility of every vehicle that lists the station.
        telescope: Mount that tracks one of them; needs ``optical``.
    """

    name: str = Field(description="Unique station name")
    lat: float = Field(ge=-90, le=90, description="Latitude [deg]")
    long: float = Field(ge=-180, le=180, description="East longitude [deg]")
    elevation: float = Field(0.0, description="Elevation [m]")
    min_elevation: float = Field(
        0.0, ge=-90, le=90, description="Min access elevation [deg]"
    )
    antenna: AntennaConfig | None = None
    optical: OpticalConfig | None = None
    telescope: TelescopeConfig | None = None

    @model_validator(mode="after")
    def _telescope_needs_optics(self) -> GroundStationEntry:
        if self.telescope is not None and self.optical is None:
            raise ValueError(
                f"ground station {self.name!r}: a telescope follows its target by "
                "optical visibility; add [ground_station.optical]"
            )
        return self
