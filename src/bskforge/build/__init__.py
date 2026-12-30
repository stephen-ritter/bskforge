#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Scenario build pipeline: run all builder phases in Basilisk-valid order."""

from __future__ import annotations

from dataclasses import dataclass

from bskforge.build import camera, environment, power, recorders, thermal, viz
from bskforge.build.bodies import build_bodies
from bskforge.build.charging import build_charging
from bskforge.build.collisions import build_collisions
from bskforge.build.comm import build_comm_links, build_station_links
from bskforge.build.constraints import build_constraints
from bskforge.build.context import SimContext
from bskforge.build.coverage import (
    build_ground_mapping,
    build_strips,
    build_vehicle_access,
)
from bskforge.build.data import build_data
from bskforge.build.disturbances import build_disturbances
from bskforge.build.docking_pulses import connect_dock_sensors
from bskforge.build.downlink import build_downlinks
from bskforge.build.effectors import EFFECTOR_BUILDERS
from bskforge.build.formation import build_formations
from bskforge.build.fsw import build_fsw
from bskforge.build.ground import build_ground_stations
from bskforge.build.headings import build_headings
from bskforge.build.maneuvers import build_maneuvers
from bskforge.build.modules import build_modules, check_modules
from bskforge.build.mujoco import build_mujoco
from bskforge.build.opnav import build_opnav
from bskforge.build.outputs import build_merged_states, build_outputs
from bskforge.build.platform import build_thruster_platform
from bskforge.build.registry import builder_for
from bskforge.build.sensors import SENSOR_BUILDERS, build_css_constellations
from bskforge.build.spacecraft import build_vehicle
from bskforge.build.structure import build_structure
from bskforge.build.surface import build_surface
from bskforge.build.translation import build_translations
from bskforge.build.world import build_world
from bskforge.errors import ModeError
from bskforge.modes import FswModes
from bskforge.schema.fsw import did_you_mean
from bskforge.schema.root import ScenarioConfig


@dataclass
class BuiltScenario:
    """A fully assembled, not-yet-initialized Basilisk scenario."""

    context: SimContext

    def modes(self, vehicle: str) -> FswModes:
        """Return the pointing modes of ``vehicle``.

        Raises:
            ModeError: The vehicle is unknown or declares no modes.
        """
        bundle = self.context.bundles.get(vehicle)
        if bundle is None:
            names = sorted(self.context.bundles)
            raise ModeError(
                f"no spacecraft {vehicle!r}{did_you_mean(vehicle, names)}; "
                f"spacecraft: {names}"
            )
        if bundle.modes is None:
            raise ModeError(
                f"spacecraft {vehicle!r} declares no [[spacecraft.fsw.modes]]"
            )
        return bundle.modes


def build_scenario(config: ScenarioConfig) -> BuiltScenario:
    """Assemble the complete Basilisk graph for one scenario.

    Ground stations precede station links; power and thermal follow every
    module they read and precede the recorders that sample them. Modules named
    by class are checked first and built after every domain block.

    Raises:
        UnsupportedError: A configured feature is scheduled for a later phase.
        BuildError: The graph is internally inconsistent.
    """
    check_modules(config)
    ctx = SimContext(config)

    build_world(ctx)

    for sc_cfg in config.spacecraft:
        build_vehicle(ctx, sc_cfg)
    build_constraints(ctx)

    environment.build_environment(ctx)

    build_strips(ctx)

    for bundle in ctx.bundles.values():
        build_disturbances(ctx, bundle)
        build_structure(ctx, bundle)
        build_bodies(ctx, bundle)
        build_surface(ctx, bundle)
        for effector_cfg in bundle.config.effectors:
            builder_for(EFFECTOR_BUILDERS, effector_cfg.type, "effector")(
                ctx, bundle, effector_cfg
            )
        for sensor_cfg in bundle.config.sensors:
            builder_for(SENSOR_BUILDERS, sensor_cfg.type, "sensor")(
                ctx, bundle, sensor_cfg
            )
        build_css_constellations(ctx, bundle)
        build_fsw(ctx, bundle)
        build_thruster_platform(ctx, bundle)
        build_headings(ctx, bundle)
        build_outputs(ctx, bundle)

    # After the vehicles' surfaces, which dynamic potentials read.
    build_charging(ctx)
    build_merged_states(ctx)
    build_formations(ctx)
    build_translations(ctx)
    build_maneuvers(ctx)
    build_comm_links(ctx)
    build_ground_stations(ctx)
    build_ground_mapping(ctx)
    build_vehicle_access(ctx)
    build_collisions(ctx)
    build_data(ctx)
    build_station_links(ctx)
    build_downlinks(ctx)
    power.build_power(ctx)
    thermal.build_thermal(ctx)
    build_mujoco(ctx)
    build_modules(ctx)
    connect_dock_sensors(ctx)
    power.connect_module_loads(ctx)
    recorders.build_recorders(ctx)
    viz.build_viz(ctx)
    camera.build_cameras(ctx)
    build_opnav(ctx)

    return BuiltScenario(context=ctx)


__all__ = ["BuiltScenario", "build_scenario"]
