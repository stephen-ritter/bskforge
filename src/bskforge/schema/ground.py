#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Ground segment: the ``[[ground_station]]`` registry.

A ground station is a place on the central body, not a part of a craft:
it is declared once at scenario level and vehicles REFERENCE it by name
(``ground_stations = [...]`` in ``[[spacecraft]]``). Two vehicles naming
one site share it; a "vehicle-tied" site is simply one a single vehicle
references. Each referenced station gets one Basilisk ``GroundLocation``
whose multi-spacecraft access list carries every referencing vehicle -
one station, one verdict per craft.

The site also owns the ground end of the antenna when a craft ties to it
radio-wise (``[ground_station.antenna]``), so a link cannot describe a
different ground than the one it lands on: the horizon and the phase
centre come from the same declaration, and in the graph from the same
``GroundLocation``.
"""

from __future__ import annotations

from pydantic import Field

from bskforge.schema.base import ScenarioModel
from bskforge.schema.comm import AntennaConfig


class GroundStationEntry(ScenarioModel):
    """One ``[[ground_station]]`` registry row.

    Attributes:
        name: Unique station name; vehicles reference it verbatim.
        lat: Geodetic latitude [deg].
        long: East longitude [deg].
        elevation: Height above the reference sphere [m].
        min_elevation: Minimum elevation above the local horizon for the
            site to claim access [deg]. THE horizon, and the only place a
            horizon is written: it is a fact about the terrain and clutter
            at the site, so every craft referencing this site shares it.
            What differs per craft is the fade, declared on the tie.
        antenna: The site's transceive RF end. Absent means the site has
            no RF end in the graph: access is still computed, and a tie to
            it is a load error rather than a budget built on defaults that
            nobody chose.
    """

    name: str = Field(description="Unique station name")
    lat: float = Field(ge=-90, le=90, description="Latitude [deg]")
    long: float = Field(ge=-180, le=180, description="East longitude [deg]")
    elevation: float = Field(0.0, description="Elevation [m]")
    min_elevation: float = Field(
        0.0, ge=-90, le=90, description="Min access elevation [deg]"
    )
    antenna: AntennaConfig | None = None
