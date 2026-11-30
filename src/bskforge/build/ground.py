#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Ground-segment build phase: stations, access verdicts, the planet feed.

``[[ground_station]]`` entries become one Basilisk ``GroundLocation`` per
site; every vehicle referencing a site is added to that module's
multi-spacecraft access list, so one station computes one verdict per
craft. ``ctx.ground_access_msgs[(station, vehicle)]`` exposes each
``AccessMsg`` for samplers.

A non-rotating planet makes every ground track repeat a single inertial
line, so an analytic world gives its stations a real spin: the planet
state comes from ``ctx.rotating_planet_msg()``, which rides SPICE when the
world has it and the world's sidereal feed when it does not. Absent the
registry this phase adds NOTHING - no modules, no messages, no graph
change, and no planet feed either.
"""

from __future__ import annotations

from math import radians

from Basilisk.simulation import groundLocation

from bskforge.build.context import SimContext


def build_ground_stations(ctx: SimContext) -> None:
    """Build every ``[[ground_station]]`` entry and its per-vehicle access.

    Every referencing vehicle must already be built (the phase runs after
    the spacecraft phase), adding it to the site's access list.
    """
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
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.ground_station_mods[station.name] = module
