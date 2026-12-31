#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Root scenario model: the parsed and validated scenario document."""

from __future__ import annotations

from pydantic import Field, PrivateAttr, model_validator

from bskforge.schema.base import ScenarioModel, duplicates
from bskforge.schema.charging import PlasmaSection
from bskforge.schema.comm import (
    ANTENNA_NAME_LIMIT,
    CommLinkConfig,
    CrosslinkConfig,
    crosslink_tag,
    site_antenna_tag,
    vehicle_antenna_tag,
)
from bskforge.schema.constraints import ConstraintConfig
from bskforge.schema.coverage import StripEntry
from bskforge.schema.downlink import DownlinkConfig
from bskforge.schema.effectors import ThrusterDevice
from bskforge.schema.environment import EnvironmentSection
from bskforge.schema.formation import FormationConfig
from bskforge.schema.fsw import (
    GUIDANCE_ERROR_TYPES,
    FswSection,
    GuidanceConfig,
    HillFrameRelativeTranslation,
    did_you_mean,
)
from bskforge.schema.ground import GroundStationEntry
from bskforge.schema.logging import LoggingSection
from bskforge.schema.modules import ModuleConfig
from bskforge.schema.monte_carlo import MonteCarloSection
from bskforge.schema.mujoco import MujocoScene
from bskforge.schema.simulation import SimulationSection
from bskforge.schema.spacecraft import SpacecraftSection
from bskforge.schema.store import StoreSection
from bskforge.schema.visualization import CameraSection, VisualizationSection
from bskforge.schema.world import WorldSection

#: Momentum management that commands the thrusters.
THRUSTER_DUMPS = ("thrMomentumDumping", "thrustRWDesat")


class MergedStateConfig(ScenarioModel):
    """One vehicle's attitude on another's orbit: ``[[merged_states]]``.

    ``stateMerge`` streams the combined state as ``<name>.state``.

    Attributes:
        name: Stream prefix.
        attitude: Vehicle whose attitude and rates the state takes.
        translation: Vehicle whose position and velocity the state takes.
    """

    name: str
    attitude: str
    translation: str


class ScenarioConfig(ScenarioModel):
    """Root of a ``bskforge`` scenario document.

    A scenario may inherit defaults from another file via
    ``extends = "base.toml"``.
    """

    simulation: SimulationSection = Field(default_factory=SimulationSection)
    world: WorldSection = Field(default_factory=WorldSection)
    environment: EnvironmentSection | None = None
    plasma: PlasmaSection | None = None
    spacecraft: list[SpacecraftSection] = Field(default_factory=list)
    ground_station: list[GroundStationEntry] = Field(default_factory=list)
    strip: list[StripEntry] = Field(default_factory=list)
    comm_links: list[CommLinkConfig] = Field(default_factory=list)
    formations: list[FormationConfig] = Field(default_factory=list)
    constraints: list[ConstraintConfig] = Field(default_factory=list)
    logging: LoggingSection = Field(default_factory=LoggingSection)
    visualization: VisualizationSection = Field(default_factory=VisualizationSection)
    camera: list[CameraSection] = Field(default_factory=list)
    store: list[StoreSection] = Field(default_factory=list)
    downlinks: list[DownlinkConfig] = Field(default_factory=list)
    monte_carlo: MonteCarloSection | None = None
    modules: list[ModuleConfig] = Field(default_factory=list)
    merged_states: list[MergedStateConfig] = Field(default_factory=list)
    mujoco: list[MujocoScene] = Field(default_factory=list)
    external_sections: list[str] = Field(
        default_factory=list,
        description="Top-level sections another tool owns; bskforge skips them",
    )

    #: sections named in ``external_sections``, as found in the document
    _external: dict[str, object] = PrivateAttr(default_factory=dict)
    #: scenario file the document was loaded from (``None`` for dicts)
    _source_path: str | None = PrivateAttr(default=None)

    @property
    def source_path(self) -> str | None:
        """Path of the scenario file this document was loaded from."""
        return self._source_path

    def set_source_path(self, path: str) -> None:
        """Record the scenario file path (called by :mod:`bskforge.loader`)."""
        self._source_path = path

    @property
    def external(self) -> dict[str, object]:
        """The sections named in ``external_sections``, unvalidated."""
        return self._external

    def set_external(self, sections: dict[str, object]) -> None:
        """Record the external sections (called by :mod:`bskforge.loader`)."""
        self._external = dict(sections)

    @model_validator(mode="after")
    def _external_names_are_free(self) -> ScenarioConfig:
        """Refuse an external name that bskforge defines, or a repeated one."""
        own = [
            name for name in self.external_sections if name in type(self).model_fields
        ]
        if own:
            raise ValueError(
                f"external_sections {own} name bskforge sections; only sections "
                "bskforge does not define can belong to another tool"
            )
        _refuse_duplicates("external sections", self.external_sections)
        return self

    @model_validator(mode="after")
    def _cross_check(self) -> ScenarioConfig:
        names = [sc.name for sc in self.spacecraft]
        self._check_spice_bodies()
        _refuse_duplicates("spacecraft names", names)
        _refuse_duplicates("module names", [mod.name for mod in self.modules])
        for sc in self.spacecraft:
            _check_thruster_mounts(sc)
            for sensor in sc.sensors:
                if sensor.type == "relativeNav":
                    _other_vehicle(sc, "relativeNav target", sensor.target, names)
            _check_module_loads(sc)
            self._check_fsw(sc, names)
        self._check_formations(names)
        self._check_constraints(names)
        self._check_ground_stations()
        self._check_comm_links(names)
        self._check_monte_carlo(names)
        self._check_stores(names)
        self._check_downlinks(names)
        self._check_cameras(names)
        self._check_charging()
        self._check_opnav()
        self._check_mujoco(names)
        self._check_merged_states()
        self._check_surfaces()
        self._check_ephemeris_nav()
        self._check_coverage(names)
        self._check_integrators()
        self._check_data()
        self._check_thruster_burns()
        return self

    def _check_data(self) -> None:
        """Data devices name the vehicle's stations, mapping and power they use."""
        for sc in self.spacecraft:
            data = sc.data
            if data is None:
                continue
            for inst in data.instrument:
                gate = inst.pointing
                if gate is None:
                    continue
                if gate.target not in sc.ground_stations:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: instrument {inst.name!r} points "
                        f"at {gate.target!r}, which is not in its ground_stations"
                    )
                if sc.fsw is None or (sc.fsw.guidance is None and not sc.fsw.modes):
                    raise ValueError(
                        f"spacecraft {sc.name!r}: instrument {inst.name!r} points "
                        "through the vehicle's attitude error; declare "
                        "[spacecraft.fsw.guidance] or modes"
                    )
            for tx in data.transmitter:
                missing = [s for s in tx.stations if s not in sc.ground_stations]
                if missing:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: transmitter {tx.name!r} sends to "
                        f"{missing}, which are not in its ground_stations"
                    )
            if sc.ground_mapping is None and any(
                i.type == "mapping" for i in data.instrument
            ):
                raise ValueError(
                    f"spacecraft {sc.name!r}: a mapping instrument reads the access "
                    "of [spacecraft.ground_mapping], and there is none"
                )
            powered = [
                d.name
                for d in [*data.instrument, *data.transmitter]
                if d.power_w is not None
            ]
            if powered and sc.power is None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: {powered} draw power_w from "
                    "[spacecraft.power], and there is none"
                )

    def _check_integrators(self) -> None:
        """Each vehicle gets one integrator: joined, noisy or the chosen one."""
        joined = {j.parent for j in self.constraints} | {
            j.child for j in self.constraints
        }
        noisy = [
            sc.name
            for sc in self.spacecraft
            if any(
                getattr(d, "density_noise", None) is not None for d in sc.disturbances
            )
        ]
        both = sorted(joined & set(noisy))
        if both:
            raise ValueError(
                f"spacecraft {both}: [[constraints]] integrate joined vehicles with "
                "RKF45, and density_noise needs a stochastic integrator"
            )
        chosen = self.simulation.integrator
        if chosen is not None and (joined or noisy):
            reason = (
                "[[constraints]] integrate joined vehicles with RKF45"
                if joined
                else f"density_noise gives {noisy} a stochastic integrator"
            )
            raise ValueError(
                f"[simulation].integrator = {chosen!r} cannot apply: {reason}; "
                "leave it unset"
            )

    def _check_coverage(self, names: list[str]) -> None:
        """Strips and vehicle-access targets name things that exist."""
        strips = [strip.name for strip in self.strip]
        _refuse_duplicates("strip names", strips)
        for sc in self.spacecraft:
            unknown = [s for s in sc.strips if s not in strips]
            if unknown:
                raise ValueError(
                    f"spacecraft {sc.name!r}: strips {unknown} are not [[strip]] names"
                )
            _refuse_duplicates(
                f"spacecraft {sc.name!r} vehicle_access names",
                [entry.name for entry in sc.vehicle_access],
            )
            for entry in sc.vehicle_access:
                others = [v for v in entry.vehicles if v not in names or v == sc.name]
                if others:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: vehicle_access {entry.name!r} "
                        f"lists {others}, which are not other [[spacecraft]] names"
                    )
            guid = sc.fsw.guidance if sc.fsw is not None else None
            target = getattr(guid, "target_strip", None)
            if target is not None and target not in strips:
                raise ValueError(
                    f"spacecraft {sc.name!r}: locationPointing target_strip "
                    f"{target!r} is not a [[strip]] name"
                )

    def _check_ephemeris_nav(self) -> None:
        """An uploaded ephemeris is an orbit about the central body at the origin."""
        origin = self.world.spice.zero_base
        if origin is None or origin.lower() == self.world.central_body.lower():
            return
        for sc in self.spacecraft:
            if sc.fsw is not None and sc.fsw.ephemeris_nav is not None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: ephemeris_nav fits the orbit about "
                    f"the central body, and [world.spice] zero_base puts {origin!r} "
                    "at the origin"
                )

    def _check_charging(self) -> None:
        """Charge two vehicles or more; equilibrium needs plasma and a pair."""
        charged = [sc for sc in self.spacecraft if sc.charging is not None]
        solved = [
            sc.name
            for sc in charged
            if sc.charging is not None and sc.charging.potential == "equilibrium"
        ]
        if solved and self.plasma is None:
            raise ValueError(
                f"spacecraft {solved}: an equilibrium potential is solved against "
                "the [plasma] section, and there is none"
            )
        if len(charged) == 1:
            raise ValueError(
                f"spacecraft {charged[0].name!r} is the only charged vehicle; the "
                "electrostatic force acts between at least two vehicles"
            )
        if solved and len(charged) != 2:
            raise ValueError(
                "spacecraftChargingEquilibrium solves one pair: an equilibrium "
                f"potential needs exactly two charged vehicles, saw {len(charged)}"
            )
        dynamic = [
            sc
            for sc in charged
            if sc.charging is not None and sc.charging.potential == "dynamic"
        ]
        if dynamic and (len(dynamic) != 2 or len(charged) != 2):
            raise ValueError(
                "spacecraftChargingDynamics integrates one pair: a dynamic potential "
                "needs exactly two charged vehicles, both dynamic"
            )
        beams = [sc.name for sc in dynamic if sc.charging and sc.charging.beam]
        if len(beams) > 1:
            raise ValueError(
                f"spacecraft {beams}: one vehicle of the pair fires a beam"
            )
        for sc in dynamic:
            assert sc.charging is not None
            if sc.charging.surface_area is None and sc.surface is None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: a dynamic potential takes "
                    "surface_area and sunlit_area, or a [spacecraft.surface]"
                )

    def _check_merged_states(self) -> None:
        """Each merged state reads two declared vehicles and takes its own name."""
        names = {sc.name for sc in self.spacecraft}
        for merged in self.merged_states:
            for role in ("attitude", "translation"):
                vehicle = getattr(merged, role)
                if vehicle not in names:
                    raise ValueError(
                        f"merged state {merged.name!r}: {role} {vehicle!r} is not "
                        "a [[spacecraft]] name"
                    )
            if merged.name in names:
                raise ValueError(
                    f"merged state {merged.name!r} shares a vehicle's name, and so "
                    "its stream"
                )

    def _check_mujoco(self, names: list[str]) -> None:
        """Scene names are free; drag needs an atmosphere."""
        scenes = [scene.name for scene in self.mujoco]
        _refuse_duplicates("mujoco scenes", scenes)
        taken = sorted(set(scenes) & set(names))
        if taken:
            raise ValueError(f"mujoco scenes {taken} share a [[spacecraft]] name")
        atmosphere = self.environment is not None and (
            self.environment.atmosphere is not None
        )
        for scene in self.mujoco:
            if scene.drag and not atmosphere:
                raise ValueError(
                    f"mujoco {scene.name!r}: drag reads [environment.atmosphere], "
                    "and there is none"
                )

    def _check_opnav(self) -> None:
        """Optical navigation sees the central body through the vehicle's camera."""
        central = self.world.central_body.lower()
        for sc in self.spacecraft:
            fsw = sc.fsw
            opnav = fsw.opnav if fsw is not None else None
            pointing = fsw is not None and any(
                g.type == "opNavPoint" for g in fsw.guidances()
            )
            if opnav is None:
                if pointing:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: opNavPoint points at what "
                        "[spacecraft.fsw.opnav] sees, and there is none"
                    )
                continue
            assert fsw is not None
            cams = [c for c in self.camera if c.camera_id == opnav.camera]
            if not cams or cams[0].parent != sc.name:
                raise ValueError(
                    f"spacecraft {sc.name!r}: opnav camera {opnav.camera} is not a "
                    "[[camera]] on this vehicle"
                )
            if opnav.target.lower() != central:
                raise ValueError(
                    f"spacecraft {sc.name!r}: opnav target {opnav.target!r} is not "
                    f"the central body {self.world.central_body!r}; the "
                    "measurements are positions relative to it"
                )
            if opnav.filter is not None and fsw.ephemeris_nav is not None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: an opnav filter and ephemeris_nav "
                    "both give the translation estimate"
                )

    def _check_surfaces(self) -> None:
        """Facets turn with one-axis bodies; surface solar pressure needs a surface."""
        for sc in self.spacecraft:
            hinges = {b.name for b in sc.bodies if b.type == "spinningBodyOneDOF"}
            for facet in sc.surface.facets if sc.surface else []:
                if facet.body is not None and facet.body not in hinges:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: facet body {facet.body!r} is not "
                        "one of its spinningBodyOneDOF bodies"
                    )
            surface_srp = any(
                d.type == "solarRadiationPressure" and d.model == "surface"
                for d in sc.disturbances
            )
            if surface_srp and sc.surface is None:
                raise ValueError(
                    f'spacecraft {sc.name!r}: solar pressure model "surface" '
                    "reads [spacecraft.surface], and there is none"
                )

    def _check_spice_bodies(self) -> None:
        """Refuse a body nothing places, and element orbits that disagree on origin."""
        world = self.world
        flown = [b for b in world.gravities if b.orbit or b.rotation]
        if world.spice.enabled:
            if flown:
                raise ValueError(
                    f"world.gravities {[b.name for b in flown]}: orbit and "
                    "rotation come from planetEphemeris, which runs without "
                    "[world.spice]; SPICE places every body here"
                )
            return
        central = world.central_body.lower()
        orbiting = [b.name for b in world.gravities if b.orbit]
        central_body = next(
            (b for b in world.gravities if b.name.lower() == central), None
        )
        heliocentric = central == "sun" or (
            central_body is not None and central_body.orbit is not None
        )
        if orbiting and not heliocentric:
            raise ValueError(
                f"world.gravities {orbiting}: orbits are heliocentric, so the "
                f"central body {central!r} needs an orbit too, or the sun must "
                "be central"
            )
        spinning = [
            b.name
            for b in world.gravities
            if b.rotation and not b.orbit and b.name.lower() != central
        ]
        if spinning:
            raise ValueError(
                f"world.gravities {spinning}: a body other than the central one "
                "needs an orbit to be placed"
            )
        riders = [
            body.name
            for body in world.gravities
            if not body.central and body.name.lower() != central and not body.orbit
        ]
        if riders:
            raise ValueError(
                f"world.gravities {riders}: a non-central body is placed by "
                "SPICE ephemerides; without [world.spice] its position is "
                "NaN. Enable [world.spice] or remove the body ([world.sun] "
                "gives a fixed sun vector without SPICE)."
            )

    def _check_fsw(self, sc: SpacecraftSection, names: list[str]) -> None:
        """Check one vehicle's FSW against its effectors and the scenario."""
        fsw = sc.fsw
        if fsw is None:
            return
        if fsw.allocation is not None:
            effector_type = {
                "rwMotorTorque": "reactionWheels",
                "thrusterTorque": "thrusters",
                "dipoleMapping": "mtb",
                "cmgSteering": "cmgs",
            }[fsw.allocation.type]
            if not sc.has_effector(effector_type):
                raise ValueError(
                    f"spacecraft {sc.name!r} declares an fsw allocation "
                    f"but has no {effector_type} effector to allocate to"
                )
        if fsw.momentum_management is not None:
            kind = fsw.momentum_management.type
            needed = (
                ("reactionWheels", "thrusters")
                if kind in THRUSTER_DUMPS
                else ("reactionWheels", "mtb")
            )
            if not all(sc.has_effector(name) for name in needed):
                raise ValueError(
                    f"spacecraft {sc.name!r}: {kind} requires "
                    f"{' and '.join(needed)} effectors"
                )
            on_wheels = (
                fsw.allocation is not None and fsw.allocation.type == "rwMotorTorque"
            )
            feeds = kind == "mtbMomentumManagement" or getattr(
                fsw.momentum_management, "feedforward", False
            )
            if feeds and not on_wheels:
                raise ValueError(
                    f"spacecraft {sc.name!r}: {kind} adjusts the wheel torques; "
                    'declare allocation type "rwMotorTorque"'
                )
        if (
            fsw.allocation is not None
            and fsw.allocation.type == "thrusterTorque"
            and fsw.allocation.carry_force
        ):
            translation = fsw.translation
            if (
                translation is None
                or translation.type == "spacecraftReconfig"
                or (
                    (
                        translation.type == "hillFrameRelative"
                        or translation.type == "dock"
                    )
                    and translation.authority == "pulses"
                )
            ):
                raise ValueError(
                    f"spacecraft {sc.name!r}: carry_force maps a translation "
                    "law's ideal force onto the thrusters; declare one in "
                    "[spacecraft.fsw.translation]"
                )
        for guid in fsw.guidances():
            self._check_guidance(sc, fsw, guid, names)
        if fsw.thruster_platform is not None:
            _check_platform(sc, fsw)
        if fsw.translation is not None and fsw.translation.type == "dock":
            self._check_dock(sc, fsw, fsw.translation.constraint)
        elif fsw.translation is not None and fsw.translation.type == "meanOEFeedback":
            target = fsw.translation.target
            if target == sc.name or target not in names:
                raise ValueError(
                    f"spacecraft {sc.name!r}: meanOEFeedback target {target!r} "
                    "is not another [[spacecraft]] name"
                )
        elif fsw.translation is not None and fsw.translation.type in (
            "inertialCartFeedback",
            "etSphericalControl",
            "spacecraftReconfig",
        ):
            self._check_formation_control(sc, fsw, names)
        elif (
            fsw.translation is not None and fsw.translation.type == "hillFrameRelative"
        ):
            self._check_hold(sc, fsw, fsw.translation, names)

    def _check_formation_control(
        self, sc: SpacecraftSection, fsw: FswSection, names: list[str]
    ) -> None:
        """The other vehicle exists; the tractor and reconfiguration get theirs."""
        cfg = fsw.translation
        if cfg is None:
            return
        if cfg.type == "inertialCartFeedback":
            _other_vehicle(sc, "inertialCartFeedback target", cfg.target, names)
        elif cfg.type == "etSphericalControl":
            _other_vehicle(sc, "etSphericalControl debris", cfg.debris, names)
            debris = next(s for s in self.spacecraft if s.name == cfg.debris)
            if sc.charging is None or debris.charging is None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: etSphericalControl needs "
                    "[spacecraft.charging] on it and on its debris"
                )
        elif cfg.type == "spacecraftReconfig":
            _other_vehicle(sc, "spacecraftReconfig chief", cfg.chief, names)
            if not sc.has_effector("thrusters") or fsw.control is None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: spacecraftReconfig fires thrusters "
                    "along each burn; declare a thrusters effector and "
                    "[spacecraft.fsw.control]"
                )
            if fsw.guidance is None or fsw.guidance.type in GUIDANCE_ERROR_TYPES:
                raise ValueError(
                    f"spacecraft {sc.name!r}: spacecraftReconfig turns the vehicle "
                    "through one reference guidance; declare "
                    "[spacecraft.fsw.guidance] (not sunSafePoint or modes)"
                )

    def _docking_joint(
        self, sc: SpacecraftSection, name: str, kind: str
    ) -> ConstraintConfig:
        """Return the joint ``kind`` on ``sc`` docks through; ``sc`` is its child."""
        joint = next((j for j in self.constraints if j.name == name), None)
        if joint is None:
            known = [j.name for j in self.constraints]
            raise ValueError(
                f"spacecraft {sc.name!r}: {kind} constraint {name!r} is not a "
                f"[[constraints]] name{did_you_mean(name, known)}"
            )
        if joint.child != sc.name:
            raise ValueError(
                f"spacecraft {sc.name!r}: {kind} docks the child of constraint "
                f"{name!r}, which is {joint.child!r}"
            )
        return joint

    def _check_dock(self, sc: SpacecraftSection, fsw: FswSection, name: str) -> None:
        """Validate a ``dock`` approach against its joint and formation."""
        joint = self._docking_joint(sc, name, "dock")
        framed = any(
            (form.relative_to or form.members[0]) == joint.parent
            and sc.name in form.members
            for form in self.formations
        )
        if not framed:
            raise ValueError(
                f"spacecraft {sc.name!r}: dock needs a [[formations]] entry with this "
                f"vehicle as a member, relative to {joint.parent!r}"
            )
        if fsw.estimator is None:
            raise ValueError(
                f"spacecraft {sc.name!r}: dock flies against navigation; declare "
                "[spacecraft.fsw.estimator]"
            )
        if joint.capture is None:
            raise ValueError(
                f"spacecraft {sc.name!r}: dock needs constraint {name!r} to have "
                "[constraints.capture]"
            )
        dock = fsw.translation
        if dock is None or dock.type != "dock":
            return
        if dock.sensor is not None:
            _check_dock_sensor(sc, dock.sensor, dock.authority, joint.parent)
        if dock.sensor_attitude and dock.sensor not in [m.name for m in sc.modules]:
            raise ValueError(
                f"spacecraft {sc.name!r}: dock sensor_attitude needs one of its "
                f"[[spacecraft.modules]] as sensor; {dock.sensor!r} has no attitude"
            )
        if dock.authority != "pulses":
            return
        devices = [
            device
            for effector in sc.effectors
            if effector.type == "thrusters"
            for device in effector.thrusters
        ]
        if not devices:
            raise ValueError(
                f"spacecraft {sc.name!r}: dock fires pulses; declare a thrusters "
                "effector"
            )
        _check_pulses(sc, fsw, "dock", devices)
        steps = dock.period / self.simulation.dt.fsw
        if round(steps) < 1 or abs(steps - round(steps)) > 1e-9:
            raise ValueError(
                f"spacecraft {sc.name!r}: dock period {dock.period:g} s is not a "
                f"whole number of FSW steps ({self.simulation.dt.fsw:g} s)"
            )

    def _check_guidance(
        self,
        sc: SpacecraftSection,
        fsw: FswSection,
        guid: GuidanceConfig,
        names: list[str],
    ) -> None:
        """Check a guidance block's target and ephemeris needs."""
        if guid.type == "dockAlign":
            self._docking_joint(sc, guid.constraint, "dockAlign")
        if guid.type == "spacecraftPointing":
            _other_vehicle(sc, "spacecraftPointing target", guid.target, names)
        if guid.type == "hillToAttRef":
            _other_vehicle(sc, "hillToAttRef chief", guid.chief, names)
        if guid.type == "vehiclePoint":
            if guid.target == sc.name:
                raise ValueError(
                    f"spacecraft {sc.name!r}: vehiclePoint target is itself"
                )
            if guid.target not in names:
                raise ValueError(
                    f"spacecraft {sc.name!r}: vehiclePoint target "
                    f"{guid.target!r} is not a [[spacecraft]] name"
                )
            if fsw.control is None:
                raise ValueError(
                    f"spacecraft {sc.name!r}: vehiclePoint needs a "
                    "controller to track it; declare [spacecraft.fsw.control]"
                )
        needs_spice = guid.type == "celestialTwoBodyPoint" or (
            guid.type == "locationPointing" and guid.target_latlon is not None
        )
        if needs_spice and not self.world.spice.enabled:
            raise ValueError(
                f"spacecraft {sc.name!r}: guidance "
                f"{guid.type!r} needs SPICE ephemerides; add a "
                "[world.spice] section"
            )

    def _check_formations(self, names: list[str]) -> None:
        _refuse_duplicates("formation names", [form.name for form in self.formations])
        for form in self.formations:
            missing = [m for m in form.members if m not in names]
            if missing:
                raise ValueError(
                    f"formation {form.name!r}: members {missing} are not "
                    "[[spacecraft]] names"
                )

    def _check_constraints(self, names: list[str]) -> None:
        _refuse_duplicates("constraint names", [c.name for c in self.constraints])
        _refuse_duplicates(
            "constraint children (a vehicle is placed by one joint)",
            [c.child for c in self.constraints],
        )
        by_name = {sc.name: sc for sc in self.spacecraft}
        for joint in self.constraints:
            missing = [n for n in (joint.parent, joint.child) if n not in names]
            if missing:
                raise ValueError(
                    f"constraint {joint.name!r}: {missing} are not [[spacecraft]] names"
                )
            if names.index(joint.parent) > names.index(joint.child):
                raise ValueError(
                    f"constraint {joint.name!r}: list parent {joint.parent!r} before "
                    f"child {joint.child!r} in [[spacecraft]]; Basilisk solves the "
                    "parent first"
                )
            child = by_name[joint.child]
            placed = child.attitude is not None and child.attitude.initial is not None
            if joint.docked and (child.orbit is not None or placed):
                raise ValueError(
                    f"constraint {joint.name!r}: the docked joint places "
                    f"{joint.child!r}; remove its orbit and attitude.initial"
                )
            if not joint.docked and child.orbit is None:
                raise ValueError(
                    f"constraint {joint.name!r}: the joint starts open, so "
                    f"{joint.child!r} needs its own orbit"
                )

    def _check_ground_stations(self) -> None:
        station_by_name = {station.name: station for station in self.ground_station}
        _refuse_duplicates(
            "ground station names", [station.name for station in self.ground_station]
        )
        for sc in self.spacecraft:
            unknown = [s for s in sc.ground_stations if s not in station_by_name]
            if unknown:
                raise ValueError(
                    f"spacecraft {sc.name!r}: ground_stations {unknown} are "
                    "not [[ground_station]] names"
                )
            self._check_station_links(sc, station_by_name)
        for station in self.ground_station:
            target = station.telescope.target if station.telescope else None
            if target is not None and not any(
                sc.name == target and station.name in sc.ground_stations
                for sc in self.spacecraft
            ):
                raise ValueError(
                    f"ground station {station.name!r}: telescope target {target!r} "
                    "is not a spacecraft that lists the station in ground_stations"
                )

    def _check_comm_links(self, names: list[str]) -> None:
        # Parsing rejects the removed "downlink" type, so every link is a crosslink.
        crosslinks = [
            link for link in self.comm_links if isinstance(link, CrosslinkConfig)
        ]
        _refuse_duplicates("comm link names", [link.name for link in crosslinks])
        for link in crosslinks:
            if link.transmitter not in names:
                raise ValueError(
                    f"comm link {link.name!r}: transmitter {link.transmitter!r} "
                    "is not a [[spacecraft]] name"
                )
            if link.receiver not in names:
                raise ValueError(
                    f"comm link {link.name!r}: receiver {link.receiver!r} "
                    "is not a [[spacecraft]] name"
                )
            if link.transmitter == link.receiver:
                raise ValueError(
                    f"comm link {link.name!r}: transmitter and receiver must differ"
                )
            # Antenna names must fit SimpleAntenna's char[20] name buffer.
            tag = crosslink_tag(link.name, "tx")
            if len(tag) >= ANTENNA_NAME_LIMIT:
                raise ValueError(
                    f"comm link {link.name!r}: its antenna names "
                    f"({tag!r} and its _rx pair) are {len(tag)} characters; "
                    f"SimpleAntenna requires fewer than {ANTENNA_NAME_LIMIT}. "
                    "Shorten the link name"
                )

    def _check_monte_carlo(self, names: list[str]) -> None:
        if self.monte_carlo is None:
            return
        for disp in self.monte_carlo.dispersions:
            if disp.spacecraft not in names:
                raise ValueError(
                    f"monte_carlo dispersion on {disp.spacecraft!r}: "
                    "not a [[spacecraft]] name"
                )

    def _check_stores(self, names: list[str]) -> None:
        dupes = duplicates((store.parent, store.payload) for store in self.store)
        if dupes:
            raise ValueError(
                "duplicate [[store]] rows (one per vehicle and payload): "
                + ", ".join(f"{parent}/{payload}" for parent, payload in dupes)
            )
        for store in self.store:
            if store.parent not in names:
                raise ValueError(
                    f"store {store.payload!r}: parent {store.parent!r} "
                    "is not a [[spacecraft]] name"
                )

    def _check_downlinks(self, names: list[str]) -> None:
        _refuse_duplicates(
            "[[downlinks]] names", [downlink.name for downlink in self.downlinks]
        )
        station_links = {
            (link.station, sc.name) for sc in self.spacecraft for link in sc.link
        }
        for downlink in self.downlinks:
            if downlink.parent not in names:
                raise ValueError(
                    f"downlink {downlink.name!r}: parent {downlink.parent!r} "
                    "is not a [[spacecraft]] name"
                )
            if (downlink.station, downlink.parent) not in station_links:
                raise ValueError(
                    f"downlink {downlink.name!r}: {downlink.parent!r} has no "
                    f"[[spacecraft.link]] to station {downlink.station!r}"
                )

    def _check_cameras(self, names: list[str]) -> None:
        if not self.camera:
            return
        rendered = [cam for cam in self.camera if cam.synthetic_body is None]
        if rendered and not self.visualization.enabled:
            raise ValueError(
                "[[camera]] frames come from the renderer; add a "
                "[visualization] section with enabled = true, or set "
                "synthetic_body"
            )
        if duplicates(cam.camera_id for cam in self.camera):
            raise ValueError("camera_id must be unique across [[camera]] entries")
        store_parents = {store.parent for store in self.store}
        scenes = {scene.name for scene in self.mujoco}
        for cam in self.camera:
            on_scene = cam.parent.partition(".")[0] in scenes and "." in cam.parent
            if cam.parent not in names and not on_scene:
                raise ValueError(
                    f"camera {cam.camera_id}: parent {cam.parent!r} "
                    "is not a [[spacecraft]] name or a <scene>.<body> of a "
                    "[[mujoco]] scene"
                )
            if on_scene and (cam.record_rate > 0 or cam.record_mode == "snap"):
                raise ValueError(
                    f"camera {cam.camera_id}: frames are stored on a spacecraft's "
                    f"[[store]], and {cam.parent!r} is a MuJoCo body "
                    "(record_rate = 0)"
                )
            if cam.record_mode == "snap" and cam.record_rate:
                raise ValueError(
                    f"camera {cam.camera_id}: record_mode = 'snap' stores only "
                    "triggered captures; record_rate must be 0, got "
                    f"{cam.record_rate}"
                )
            stores_frames = cam.record_rate > 0 or cam.record_mode == "snap"
            if stores_frames and cam.synthetic_body is not None:
                raise ValueError(
                    f"camera {cam.camera_id}: frames are stored from the "
                    "renderer; a synthetic camera stores none (record_rate = 0)"
                )
            if cam.downlink and not stores_frames:
                raise ValueError(
                    f"camera {cam.camera_id}: downlink = true but the camera "
                    "stores no frames (record_rate = 0, cadence mode)"
                )
            if stores_frames and cam.parent not in store_parents:
                raise ValueError(
                    f"camera {cam.camera_id}: stored frames need a recorder; "
                    f"add a [[store]] row with parent = {cam.parent!r}"
                )

    def _check_thruster_burns(self) -> None:
        """A thruster burn needs thrusters, one guidance and a controller."""
        for sc in self.spacecraft:
            burns = [m for m in sc.maneuvers if m.execution == "thrusters"]
            if not burns:
                continue
            sets = [e for e in sc.effectors if e.type == "thrusters"]
            if not sets:
                raise ValueError(
                    f"spacecraft {sc.name!r}: maneuver {burns[0].name!r} flies on "
                    "thrusters; declare a thrusters effector"
                )
            known = [d.name or str(i) for i, d in enumerate(sets[0].thrusters)]
            for burn in burns:
                unknown = sorted(set(burn.thrusters) - set(known))
                if unknown:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: maneuver {burn.name!r} names "
                        f"thrusters {unknown}; the set has {known}"
                    )
            fsw = sc.fsw
            if (
                fsw is None
                or fsw.control is None
                or fsw.guidance is None
                or fsw.guidance.type in GUIDANCE_ERROR_TYPES
            ):
                raise ValueError(
                    f"spacecraft {sc.name!r}: a thruster burn turns the vehicle "
                    "through one reference guidance and a controller; declare "
                    "[spacecraft.fsw.guidance] (not sunSafePoint or modes) and "
                    "[spacecraft.fsw.control]"
                )
            translation = fsw.translation
            driven = (
                (fsw.allocation is not None and fsw.allocation.type == "thrusterTorque")
                or (
                    fsw.momentum_management is not None
                    and fsw.momentum_management.type in THRUSTER_DUMPS
                )
                or (
                    translation is not None
                    and (
                        translation.type == "hillFrameRelative"
                        or translation.type == "dock"
                    )
                    and translation.authority == "pulses"
                )
            )
            if driven:
                raise ValueError(
                    f"spacecraft {sc.name!r}: a thruster burn needs a thruster set "
                    "that nothing else commands"
                )

    def _check_hold(
        self,
        sc: SpacecraftSection,
        fsw: FswSection,
        hold: HillFrameRelativeTranslation,
        names: list[str],
    ) -> None:
        """Validate a ``hillFrameRelative`` hold against the rest of the scenario."""
        if hold.target == sc.name:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative target is itself"
            )
        if hold.target not in names:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative target "
                f"{hold.target!r} is not a [[spacecraft]] name"
            )
        framed = any(
            (form.relative_to or form.members[0]) == hold.target
            and sc.name in form.members
            for form in self.formations
        )
        if not framed:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative needs a [[formations]] "
                f"entry with this vehicle as a member, relative to {hold.target!r}"
            )
        if fsw.estimator is None:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative holds against "
                "navigation; declare [spacecraft.fsw.estimator]"
            )
        steps = hold.period / self.simulation.dt.fsw
        if round(steps) < 1 or abs(steps - round(steps)) > 1e-9:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative period "
                f"{hold.period:g} s is not a whole number of FSW steps "
                f"({self.simulation.dt.fsw:g} s)"
            )
        tanked = next(
            (
                cfg
                for cfg in sc.effectors
                if cfg.type == "thrusters"
                and getattr(cfg, "fuel_tank", None) is not None
            ),
            None,
        )
        if tanked is None:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative consumes propellant; "
                "declare the set's [spacecraft.effectors.fuel_tank]"
            )
        if hold.authority == "pulses":
            _check_pulses(sc, fsw, "hillFrameRelative", tanked.thrusters)

    def _check_station_links(
        self, sc: SpacecraftSection, station_by_name: dict[str, GroundStationEntry]
    ) -> None:
        """Validate one vehicle's ``[[spacecraft.link]]`` entries.

        Each link names one of the vehicle's ``ground_stations`` at most once, and
        that station must declare an antenna.

        Raises:
            ValueError: A link names an unknown or repeated station, or one
                without an antenna.
        """
        linked = [link.station for link in sc.link]
        dangling = sorted({s for s in linked if s not in sc.ground_stations})
        if dangling:
            raise ValueError(
                f"spacecraft {sc.name!r}: [[spacecraft.link]] station(s) "
                f"{dangling} are not in its ground_stations list"
            )
        repeated = sorted({s for s in linked if linked.count(s) > 1})
        if repeated:
            raise ValueError(
                f"spacecraft {sc.name!r}: one [[spacecraft.link]] per station, "
                f"but {repeated} is declared more than once"
            )
        no_antenna = [s for s in linked if station_by_name[s].antenna is None]
        if no_antenna:
            raise ValueError(
                f"spacecraft {sc.name!r}: the link to {no_antenna[0]!r} needs "
                f"[ground_station.antenna] declared for {no_antenna[0]!r}"
            )
        # Antenna names must fit SimpleAntenna's char[20] name buffer.
        for station in sorted(set(linked)):
            for role, tag in (
                ("site", site_antenna_tag(station)),
                ("spacecraft", vehicle_antenna_tag(sc.name, station)),
            ):
                if len(tag) >= ANTENNA_NAME_LIMIT:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: the link to {station!r} "
                        f"would name its {role} antenna {tag!r} "
                        f"({len(tag)} characters); SimpleAntenna requires fewer "
                        f"than {ANTENNA_NAME_LIMIT}. Shorten the station or "
                        "vehicle name"
                    )

    def primary_vehicle(self) -> SpacecraftSection:
        """Return the first configured vehicle.

        Raises:
            ValueError: If the scenario has no spacecraft.
        """
        if not self.spacecraft:
            raise ValueError("scenario defines no [[spacecraft]]")
        return self.spacecraft[0]


def _refuse_duplicates(label: str, values: list[str]) -> None:
    """Raise if any of ``values`` repeats, naming the repeats under ``label``."""
    if dupes := duplicates(values):
        raise ValueError(f"duplicate {label}: {', '.join(dupes)}")


def _other_vehicle(
    sc: SpacecraftSection, role: str, name: str, names: list[str]
) -> None:
    """Refuse ``name`` unless it is another vehicle."""
    if name == sc.name or name not in names:
        raise ValueError(
            f"spacecraft {sc.name!r}: {role} {name!r} is not another "
            "[[spacecraft]] name"
        )


def _check_thruster_mounts(sc: SpacecraftSection) -> None:
    """A mounted thruster names one of the vehicle's spinningBodyTwoDOF bodies."""
    two_axis = {b.name for b in sc.bodies if b.type == "spinningBodyTwoDOF"}
    for effector in sc.effectors:
        if effector.type != "thrusters":
            continue
        for device in effector.thrusters:
            if device.mount is not None and device.mount not in two_axis:
                raise ValueError(
                    f"spacecraft {sc.name!r}: thruster {device.name!r} mount "
                    f"{device.mount!r} is not one of its spinningBodyTwoDOF bodies "
                    f"{sorted(two_axis)}"
                )


def _check_platform(sc: SpacecraftSection, fsw: FswSection) -> None:
    """The platform's body, thruster, wheels, controller and CM source exist."""
    cfg = fsw.thruster_platform
    assert cfg is not None
    prefix = f"spacecraft {sc.name!r}: thruster_platform"
    body = next((b for b in sc.bodies if b.name == cfg.body), None)
    if body is None or body.type != "spinningBodyTwoDOF":
        raise ValueError(f"{prefix} body {cfg.body!r} is not a spinningBodyTwoDOF")
    if any(axis.angle_ref_deg is not None for axis in body.axes):
        raise ValueError(
            f"{prefix} sets the angles of {cfg.body!r}; drop its angle_ref_deg"
        )
    mounted = [
        device.name
        for effector in sc.effectors
        if effector.type == "thrusters"
        for device in effector.thrusters
        if device.mount == cfg.body
    ]
    if cfg.thruster not in mounted:
        raise ValueError(
            f"{prefix} thruster {cfg.thruster!r} is not mounted on {cfg.body!r}; "
            f"mounted: {mounted}"
        )
    if (cfg.k > 0.0 or cfg.ki > 0.0) and not sc.has_effector("reactionWheels"):
        raise ValueError(
            f"{prefix} momentum dumping (k, ki) reads reaction wheels; declare a "
            "reactionWheels effector"
        )
    if cfg.cm_estimation is None:
        if fsw.mass_properties != "live":
            raise ValueError(
                f"{prefix} aims through the centre of mass; set "
                'mass_properties = "live" or declare cm_estimation'
            )
        return
    control = fsw.control
    if control is None or control.type != "mrpFeedback" or control.ki <= 0.0:
        raise ValueError(
            f"{prefix} cm_estimation reads the integral feedback torque; declare "
            "control type mrpFeedback with ki > 0"
        )
    if fsw.guidance is None or fsw.guidance.type in GUIDANCE_ERROR_TYPES:
        raise ValueError(
            f"{prefix} cm_estimation reads the attitude error of a single "
            "reference guidance; declare [spacecraft.fsw.guidance]"
        )


def _check_pulses(
    sc: SpacecraftSection, fsw: FswSection, kind: str, thrusters: list[ThrusterDevice]
) -> None:
    """Refuse a set ``kind`` cannot fly on: shared, unsized or one-sided."""
    if fsw.allocation is not None and fsw.allocation.type == "thrusterTorque":
        raise ValueError(
            f"spacecraft {sc.name!r}: a thrusterTorque allocation and "
            f"{kind} both command the same pulse set; allocate "
            "attitude to the wheels"
        )
    dumping = fsw.momentum_management
    if dumping is not None and dumping.type in THRUSTER_DUMPS:
        raise ValueError(
            f"spacecraft {sc.name!r}: {dumping.type} owns the pulse "
            f"commands that {kind} needs"
        )
    unsized = [
        device.name or f"THR{index}"
        for index, device in enumerate(thrusters)
        if device.max_thrust is None or device.min_on_time is None
    ]
    if unsized:
        raise ValueError(
            f"spacecraft {sc.name!r}: thrusters {unsized} need max_thrust and "
            "min_on_time under pulses authority"
        )
    for axis, label in enumerate("XYZ"):
        components = [device.direction_B[axis] for device in thrusters]
        if max(components) <= 0.0 or min(components) >= 0.0:
            side = "+" if max(components) <= 0.0 else "-"
            raise ValueError(
                f"spacecraft {sc.name!r}: the thruster set cannot push "
                f"along {side}{label}_B, so no combination of its pulses "
                "holds the vehicle on that axis"
            )


def _check_module_loads(sc: SpacecraftSection) -> None:
    """Refuse a power load that names no module of the vehicle."""
    known = [module.name for module in sc.modules]
    for name in sc.power.loads.modules if sc.power is not None else []:
        if name not in known:
            raise ValueError(
                f"spacecraft {sc.name!r}: power load {name!r} is not one of its "
                f"[[spacecraft.modules]]{did_you_mean(name, known)}"
            )


def _check_dock_sensor(
    sc: SpacecraftSection, sensor: str, authority: str, parent: str
) -> None:
    """Refuse a dock sensor that is no module and not ``relativeNav`` on ``parent``."""
    if authority != "pulses":
        raise ValueError(
            f"spacecraft {sc.name!r}: dock steers on a sensor under "
            'authority = "pulses" only'
        )
    known = {s.name: s.target for s in sc.sensors if s.type == "relativeNav"}
    modules = [module.name for module in sc.modules]
    if sensor not in modules and known.get(sensor) != parent:
        raise ValueError(
            f"spacecraft {sc.name!r}: dock sensor {sensor!r} is not a relativeNav "
            f"sensor on {parent!r} or one of its [[spacecraft.modules]]"
            f"{did_you_mean(sensor, [*known, *modules])}"
        )
