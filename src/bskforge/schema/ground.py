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
whose multi-spacecraft access list carries every referencing vehicle —
one station, one verdict per craft.
"""

from __future__ import annotations

from pydantic import Field

from bskforge.schema.comm import GroundStationConfig


class GroundStationEntry(GroundStationConfig):
    """One ``[[ground_station]]`` registry row.

    Attributes:
        name: Unique station name; vehicles reference it verbatim.
        lat: Geodetic latitude [deg] (inherited).
        long: East longitude [deg] (inherited).
        elevation: Height above the reference sphere [m] (inherited).
        min_elevation: Access threshold above the local horizon [deg]
            (inherited).
    """

    name: str = Field(description="Unique station name")
