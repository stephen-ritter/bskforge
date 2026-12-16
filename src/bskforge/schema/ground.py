#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Ground stations: ``[[ground_station]]``.

Stations are declared once and referenced by name from ``[[spacecraft]]``. Each
referenced station becomes one Basilisk ``GroundLocation`` that tracks access
for every vehicle referencing it.
"""

from __future__ import annotations

from pydantic import Field

from bskforge.schema.base import ScenarioModel
from bskforge.schema.comm import AntennaConfig


class GroundStationEntry(ScenarioModel):
    """One ground station: ``[[ground_station]]``.

    Attributes:
        lat: Geodetic latitude [deg].
        elevation: Height above the reference sphere [m].
        min_elevation: Minimum access elevation, shared by every vehicle.
        antenna: Station antenna; required for any ``[[spacecraft.link]]`` to
            this station.
    """

    name: str = Field(description="Unique station name")
    lat: float = Field(ge=-90, le=90, description="Latitude [deg]")
    long: float = Field(ge=-180, le=180, description="East longitude [deg]")
    elevation: float = Field(0.0, description="Elevation [m]")
    min_elevation: float = Field(
        0.0, ge=-90, le=90, description="Min access elevation [deg]"
    )
    antenna: AntennaConfig | None = None
