#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Spacecraft models: ``[[spacecraft]]`` and the hub rigid body."""

from __future__ import annotations

from typing import Any

from pydantic import Field, field_validator, model_validator

from bskforge.schema.attitude import AttitudeConfig
from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3, duplicates
from bskforge.schema.bodies import BodyConfig
from bskforge.schema.charging import ChargingConfig
from bskforge.schema.collisions import HullConfig
from bskforge.schema.comm import StationLinkConfig
from bskforge.schema.coverage import GroundMappingConfig, VehicleAccessConfig
from bskforge.schema.data import DataSection
from bskforge.schema.effectors import (
    DisturbanceConfig,
    EffectorConfig,
    ReactionWheelsConfig,
)
from bskforge.schema.environment import EnvironmentSection
from bskforge.schema.fsw import FswSection
from bskforge.schema.maneuvers import ManeuverConfig
from bskforge.schema.modules import ModuleConfig
from bskforge.schema.orbit import OrbitConfig
from bskforge.schema.power import PowerSection
from bskforge.schema.recorder import RecorderConfig
from bskforge.schema.sensors import CssConstellationConfig, SensorConfig
from bskforge.schema.structure import HingeConfig
from bskforge.schema.surface import SurfaceConfig
from bskforge.schema.thermal import ThermalSection
from bskforge.schema.visualization import SpacecraftViz


class HubConfig(PassthroughModel):
    """Rigid-body hub properties: ``[spacecraft.hub]``.

    Attributes:
        mass: Hub mass ``mHub``.
        inertia: Inertia tensor about the hub center of mass, either as a
            symmetric table ``{ixx, iyy, izz, ixy, ixz, iyz}`` or a flat
            row-major list of 9 values.
        r_BcB_B: Body-fixed point offset from the hub center of mass.
    """

    mass: float = Field(1.0, gt=0, description="mHub [kg]")
    inertia: Any = Field(
        default_factory=lambda: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        description="IHubPntBc_B [kg*m^2]",
    )
    r_BcB_B: Vec3 = [0.0, 0.0, 0.0]

    @field_validator("inertia", mode="before")
    @classmethod
    def _normalize_inertia(cls, value: Any) -> Any:
        """Accept a symmetric table or a flat 9-vector; store the flat form."""
        if value is None:
            return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        if isinstance(value, dict):
            diag = {
                k: float(value.get(k, 0.0))
                for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
            }
            ixx, iyy, izz = diag["ixx"], diag["iyy"], diag["izz"]
            ixy, ixz, iyz = diag["ixy"], diag["ixz"], diag["iyz"]
            return [ixx, ixy, ixz, ixy, iyy, iyz, ixz, iyz, izz]
        if isinstance(value, (list, tuple)) and len(value) == 9:
            return [float(v) for v in value]
        raise ValueError(
            "inertia must be a table {ixx, iyy, izz, ixy, ixz, iyz} "
            "or a flat list of 9 values"
        )


class SpacecraftLogging(ScenarioModel):
    """Per-message recorder switches: ``[spacecraft.logging]``.

    Attributes:
        state: Recorder for ``scStateOutMsg``.
        control_torque: Recorder for the control-law commanded torque.
        rw_speeds: Overrides the reaction-wheel effector's own recorder.
    """

    state: RecorderConfig = Field(default_factory=RecorderConfig)
    control_torque: RecorderConfig = Field(default_factory=RecorderConfig)
    rw_speeds: RecorderConfig | None = None


class BoresightConfig(ScenarioModel):
    """Where a body-fixed axis points: ``[[spacecraft.boresights]]``.

    ``boreAngCalc`` streams the angle from the axis to a ``body`` or to an
    inertial ``heading_N``, with its azimuth, as ``<vehicle>.boresight_<name>``.

    Attributes:
        name: Stream suffix; unique within the vehicle.
        boresight_B: The axis in the body frame.
        body: A body with an ephemeris, such as ``"sun"``.
        heading_N: An inertial direction, in place of ``body``.
    """

    name: str
    boresight_B: Vec3
    body: str | None = None
    heading_N: Vec3 | None = None

    @model_validator(mode="after")
    def _check(self) -> BoresightConfig:
        if (self.body is None) == (self.heading_N is None):
            raise ValueError(f"boresight {self.name!r} takes a body or a heading_N")
        return self


class SpacecraftSection(ScenarioModel):
    """``[[spacecraft]]``: one complete space vehicle.

    Attributes:
        name: Unique vehicle name (used as Basilisk ModelTag prefix).
        hub: Rigid-body hub.
        orbit: Translational initial state.
        attitude: Rotational initial state.
        sensors: Sensor payload list.
        css_constellations: CSS groups feeding sunline estimators.
        effectors: Control effector list.
        hinge: Hinged appendages, each a flexible structure element.
        bodies: Articulated bodies: spinning, translating, hinged chains and
            prescribed motion.
        disturbances: Environmental disturbance effectors.
        fsw: Flight-software stack.
        environment: Per-vehicle override of the global ``[environment]``.
        logging: Recorder switches for this vehicle.
        viz: Per-vehicle scene appearance hints.
        ground_stations: ``[[ground_station]]`` names to compute access for.
        strips: ``[[strip]]`` names to compute access for.
        ground_mapping: Ground points an instrument sees.
        data: Onboard storage, instruments and transmitters.
        maneuvers: Lambert transfers and impulses applied to the hub.
        hull: Spheres bounding the vehicle, checked for contact with other hulls.
        vehicle_access: Line of sight to other vehicles.
        link: RF links to ground stations, one per station.
        power: Electrical system; absent builds no power modules.
        thermal: Thermal nodes and gauges; absent builds no thermal modules.
        modules: Basilisk modules named by class, owned by this vehicle.
    """

    name: str
    hub: HubConfig = Field(default_factory=HubConfig)
    orbit: OrbitConfig | None = None
    attitude: AttitudeConfig | None = None
    sensors: list[SensorConfig] = Field(default_factory=list)
    css_constellations: list[CssConstellationConfig] = Field(default_factory=list)
    effectors: list[EffectorConfig] = Field(default_factory=list)
    hinge: list[HingeConfig] = Field(default_factory=list)
    bodies: list[BodyConfig] = Field(default_factory=list)
    disturbances: list[DisturbanceConfig] = Field(default_factory=list)
    fsw: FswSection | None = None
    environment: EnvironmentSection | None = None
    charging: ChargingConfig | None = None
    surface: SurfaceConfig | None = None
    elements: bool = Field(
        False, description="Stream the osculating elements as <vehicle>.elements"
    )
    boresights: list[BoresightConfig] = Field(default_factory=list)
    headings: list[str] = Field(
        default_factory=list,
        description="Bodies whose direction streams on <vehicle>.heading_<body>",
    )
    hull: HullConfig | None = None
    data: DataSection | None = None
    maneuvers: list[ManeuverConfig] = Field(default_factory=list)
    power: PowerSection | None = None
    thermal: ThermalSection | None = None
    logging: SpacecraftLogging = Field(default_factory=SpacecraftLogging)
    viz: SpacecraftViz = Field(default_factory=SpacecraftViz)
    ground_stations: list[str] = Field(default_factory=list)
    strips: list[str] = Field(default_factory=list)
    ground_mapping: GroundMappingConfig | None = None
    vehicle_access: list[VehicleAccessConfig] = Field(default_factory=list)
    link: list[StationLinkConfig] = Field(default_factory=list)
    modules: list[ModuleConfig] = Field(default_factory=list)

    @model_validator(mode="after")
    def _unique_names(self) -> SpacecraftSection:
        if dupes := duplicates(m.name for m in self.maneuvers):
            raise ValueError(
                f"duplicate maneuver names in spacecraft {self.name!r}: "
                f"{', '.join(dupes)}"
            )
        for group in (self.sensors, self.effectors, self.modules):
            names = [
                getattr(item, "name", None) or getattr(item, "type", "")
                for item in group
            ]
            if dupes := duplicates(names):
                raise ValueError(
                    f"duplicate component names in spacecraft "
                    f"{self.name!r}: {', '.join(dupes)}"
                )
        joints = [h.name for h in self.hinge] + [b.name for b in self.bodies]
        if dupes := duplicates(joints):
            raise ValueError(
                f"duplicate component names in spacecraft "
                f"{self.name!r}: {', '.join(dupes)}"
            )
        css_names = {s.name for s in self.sensors if s.type == "coarseSunSensor"}
        if duplicates(c.name for c in self.css_constellations):
            raise ValueError(
                f"duplicate css_constellations names in spacecraft {self.name!r}"
            )
        for cluster in self.css_constellations:
            unknown = [m for m in cluster.members if m not in css_names]
            if unknown:
                raise ValueError(
                    f"spacecraft {self.name!r}: css_constellation "
                    f"{cluster.name!r} references unknown coarse sun "
                    f"sensors: {', '.join(unknown)}"
                )
        return self

    def reaction_wheels(self) -> ReactionWheelsConfig | None:
        """Return the RW effector config for this vehicle, if any."""
        for effector in self.effectors:
            if effector.type == "reactionWheels":
                return effector
        return None

    def has_effector(self, type_name: str) -> bool:
        """Return whether an effector of ``type_name`` is configured."""
        return any(effector.type == type_name for effector in self.effectors)
