#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Root scenario model: the parsed and validated scenario document."""

from __future__ import annotations

from pydantic import Field, PrivateAttr, model_validator

from bskforge.schema.base import ScenarioModel
from bskforge.schema.comm import (
    ANTENNA_NAME_LIMIT,
    CommLinkConfig,
    CrosslinkConfig,
    craft_antenna_tag,
    crosslink_tag,
    site_antenna_tag,
)
from bskforge.schema.custom import CustomSection
from bskforge.schema.downlink import DownlinkConfig
from bskforge.schema.environment import EnvironmentSection
from bskforge.schema.formation import FormationConfig
from bskforge.schema.fsw import FswSection, HillFrameRelativeTranslation
from bskforge.schema.ground import GroundStationEntry
from bskforge.schema.logging import LoggingSection
from bskforge.schema.monte_carlo import MonteCarloSection
from bskforge.schema.simulation import SimulationSection
from bskforge.schema.spacecraft import SpacecraftSection
from bskforge.schema.store import StoreSection
from bskforge.schema.visualization import CameraSection, VisualizationSection
from bskforge.schema.world import WorldSection


class ScenarioConfig(ScenarioModel):
    """Root of a ``bskforge`` scenario document.

    Top-level tables: ``[simulation]``, ``[world]``, ``[environment]``,
    ``[[spacecraft]]`` (repeatable), ``[[ground_station]]`` (repeatable),
    ``[logging]``, ``[visualization]``, ``[[camera]]`` (repeatable),
    ``[[store]]`` (repeatable), ``[[downlinks]]`` (repeatable). A scenario
    may inherit defaults from
    another file via ``extends = "base.toml"`` (resolved by
    :mod:`bskforge.loader`).
    """

    simulation: SimulationSection = Field(default_factory=SimulationSection)
    world: WorldSection = Field(default_factory=WorldSection)
    environment: EnvironmentSection | None = None
    spacecraft: list[SpacecraftSection] = Field(default_factory=list)
    ground_station: list[GroundStationEntry] = Field(default_factory=list)
    comm_links: list[CommLinkConfig] = Field(default_factory=list)
    formations: list[FormationConfig] = Field(default_factory=list)
    logging: LoggingSection = Field(default_factory=LoggingSection)
    visualization: VisualizationSection = Field(default_factory=VisualizationSection)
    camera: list[CameraSection] = Field(default_factory=list)
    store: list[StoreSection] = Field(default_factory=list)
    downlinks: list[DownlinkConfig] = Field(default_factory=list)
    custom: CustomSection = Field(default_factory=CustomSection)
    monte_carlo: MonteCarloSection | None = None

    #: scenario file the document was loaded from (``None`` for dicts)
    _source_path: str | None = PrivateAttr(default=None)

    @property
    def source_path(self) -> str | None:
        """Path of the scenario file this document was loaded from."""
        return self._source_path

    def set_source_path(self, path: str) -> None:
        """Record the scenario file path (called by :mod:`bskforge.loader`)."""
        self._source_path = path

    @model_validator(mode="after")
    def _cross_check(self) -> ScenarioConfig:
        if not self.world.spice.enabled:
            riders = [body.name for body in self.world.gravities if not body.central]
            if riders:
                raise ValueError(
                    f"world.gravities {riders}: a body that is not the centre is "
                    "placed by ephemerides, so with no [world.spice] its "
                    "position is NaN and every vehicle it pulls inherits that. "
                    "``[world.sun]`` is a different sun: it hands pointing and "
                    "RF a fixed vector and needs no kernels. Enable SPICE or "
                    "drop the gravity row."
                )
        names = [sc.name for sc in self.spacecraft]
        if len(names) != len(set(names)):
            dupes = sorted({n for n in names if names.count(n) > 1})
            raise ValueError(f"duplicate spacecraft names: {', '.join(dupes)}")
        for sc in self.spacecraft:
            if sc.fsw is not None and sc.fsw.allocation is not None:
                effector_type = {
                    "rwMotorTorque": "reactionWheels",
                    "thrusterTorque": "thrusters",
                    "dipoleMapping": "mtb",
                }[sc.fsw.allocation.type]
                if not sc.has_effector(effector_type):
                    raise ValueError(
                        f"spacecraft {sc.name!r} declares an fsw allocation "
                        f"but has no {effector_type} effector to allocate to"
                    )
            if sc.fsw is not None and sc.fsw.momentum_management is not None:
                kind = sc.fsw.momentum_management.type
                needed = (
                    ("reactionWheels", "thrusters")
                    if kind == "thrMomentumDumping"
                    else ("reactionWheels", "mtb")
                )
                if not all(sc.has_effector(name) for name in needed):
                    raise ValueError(
                        f"spacecraft {sc.name!r}: {kind} requires "
                        f"{' and '.join(needed)} effectors"
                    )
            if sc.fsw is not None and sc.fsw.guidance is not None:
                guid = sc.fsw.guidance
                if guid.type == "vehiclePoint":
                    if guid.target == sc.name:
                        raise ValueError(
                            f"spacecraft {sc.name!r}: vehiclePoint target is itself; "
                            "the sightline of a vehicle on itself has no direction"
                        )
                    if guid.target not in names:
                        raise ValueError(
                            f"spacecraft {sc.name!r}: vehiclePoint target "
                            f"{guid.target!r} is not a [[spacecraft]] name"
                        )
                    if sc.fsw.control is None:
                        raise ValueError(
                            f"spacecraft {sc.name!r}: vehiclePoint writes a reference "
                            "that nothing tracks; declare [spacecraft.fsw.control]"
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
            fsw = sc.fsw
            if fsw is not None and fsw.translation is not None:
                self._check_hold(sc, fsw, fsw.translation, names)
        formation_names = [form.name for form in self.formations]
        if len(formation_names) != len(set(formation_names)):
            dupes = sorted({n for n in formation_names if formation_names.count(n) > 1})
            raise ValueError(f"duplicate formation names: {', '.join(dupes)}")
        station_names = [station.name for station in self.ground_station]
        if len(station_names) != len(set(station_names)):
            dupes = sorted({n for n in station_names if station_names.count(n) > 1})
            raise ValueError(f"duplicate ground station names: {', '.join(dupes)}")
        station_by_name = {station.name: station for station in self.ground_station}
        for sc in self.spacecraft:
            unknown = [s for s in sc.ground_stations if s not in station_names]
            if unknown:
                raise ValueError(
                    f"spacecraft {sc.name!r}: ground_stations {unknown} are "
                    "not [[ground_station]] names"
                )
            self._check_ties(sc, station_by_name)
        for form in self.formations:
            missing = [m for m in form.members if m not in names]
            if missing:
                raise ValueError(
                    f"formation {form.name!r}: members {missing} are not "
                    "[[spacecraft]] names"
                )
        # The "downlink" tombstone raises while parsing, so every link that
        # reaches here is a crosslink; the narrowing says so.
        crosslinks = [
            link for link in self.comm_links if isinstance(link, CrosslinkConfig)
        ]
        link_names = [link.name for link in crosslinks]
        if len(link_names) != len(set(link_names)):
            dupes = sorted({n for n in link_names if link_names.count(n) > 1})
            raise ValueError(f"duplicate comm link names: {', '.join(dupes)}")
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
            # The module's char[20] antenna-name buffer legislated at load
            # (see schema/comm.py for the arithmetic; both ends share it).
            tag = crosslink_tag(link.name, "tx")
            if len(tag) >= ANTENNA_NAME_LIMIT:
                raise ValueError(
                    f"comm link {link.name!r}: its antenna names "
                    f"({tag!r} and its _rx twin) run {len(tag)} characters, "
                    f"but SimpleAntenna refuses {ANTENNA_NAME_LIMIT} or more "
                    "- antenna names ride fixed char[20] message payloads. "
                    "Shorten the link name"
                )
        if self.monte_carlo is not None:
            for disp in self.monte_carlo.dispersions:
                if disp.spacecraft not in names:
                    raise ValueError(
                        f"monte_carlo dispersion on {disp.spacecraft!r}: "
                        "not a [[spacecraft]] name"
                    )
        store_keys = [(store.parent, store.payload) for store in self.store]
        if len(store_keys) != len(set(store_keys)):
            dupes = sorted(
                f"{parent}/{payload}"
                for parent, payload in set(store_keys)
                if store_keys.count((parent, payload)) > 1
            )
            raise ValueError(
                "duplicate [[store]] rows (one per vehicle and payload): "
                + ", ".join(dupes)
            )
        for store in self.store:
            if store.parent not in names:
                raise ValueError(
                    f"store {store.payload!r}: parent {store.parent!r} "
                    "is not a [[spacecraft]] name"
                )
        ties = {
            (link.station, craft.name)
            for craft in self.spacecraft
            for link in craft.link
        }
        downlink_names = [downlink.name for downlink in self.downlinks]
        if len(downlink_names) != len(set(downlink_names)):
            dupes = {n for n in downlink_names if downlink_names.count(n) > 1}
            raise ValueError(
                "duplicate [[downlinks]] names: " + ", ".join(sorted(dupes))
            )
        for downlink in self.downlinks:
            if downlink.parent not in names:
                raise ValueError(
                    f"downlink {downlink.name!r}: parent {downlink.parent!r} "
                    "is not a [[spacecraft]] name"
                )
            if (downlink.station, downlink.parent) not in ties:
                raise ValueError(
                    f"downlink {downlink.name!r}: {downlink.parent!r} ties to "
                    f"no site named {downlink.station!r}; a downlink is "
                    "traffic on a radio path, so add [[spacecraft.link]]"
                )
        store_parents = {store.parent for store in self.store}
        if self.camera:
            if not self.visualization.enabled:
                raise ValueError(
                    "[[camera]] frames come from the renderer; add a "
                    "[visualization] section with enabled = true"
                )
            cam_ids = [cam.camera_id for cam in self.camera]
            if len(cam_ids) != len(set(cam_ids)):
                raise ValueError("camera_id must be unique across [[camera]] entries")
            for cam in self.camera:
                if cam.parent not in names:
                    raise ValueError(
                        f"camera {cam.camera_id}: parent {cam.parent!r} "
                        "is not a [[spacecraft]] name"
                    )
                if cam.record_mode == "snap" and cam.record_rate:
                    raise ValueError(
                        f"camera {cam.camera_id}: record_mode = 'snap' files only "
                        "pulse deliveries, but record_rate = "
                        f"{cam.record_rate} opens a cadence door beside it - "
                        "one outlet, one door"
                    )
                outlet_open = cam.record_rate > 0 or cam.record_mode == "snap"
                if cam.downlink and not outlet_open:
                    raise ValueError(
                        f"camera {cam.camera_id}: downlink = true with a closed outlet "
                        "(record_rate = 0, cadence mode) stores nothing, so nothing is "
                        "eligible to downlink"
                    )
                if outlet_open and cam.parent not in store_parents:
                    raise ValueError(
                        f"camera {cam.camera_id}: an open outlet writes bytes with no "
                        f"recorder sized for it - add a [[store]] row with "
                        f"parent = {cam.parent!r}"
                    )
        return self

    def _check_hold(
        self,
        sc: SpacecraftSection,
        fsw: FswSection,
        hold: HillFrameRelativeTranslation,
        names: list[str],
    ) -> None:
        """Refuse a hold that has no frame, no plant, or no declared floor."""
        if hold.target == sc.name:
            raise ValueError(
                f"spacecraft {sc.name!r}: hillFrameRelative target is itself; "
                "a vehicle has no Hill frame relative to itself"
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
                f"spacecraft {sc.name!r}: hillFrameRelative reads the relative "
                f"state that [[formations]] records, and no row holds it in "
                f"{hold.target!r}'s Hill frame (the frame is a row's "
                "`relative_to`)"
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
                f"({self.simulation.dt.fsw:g} s), so a decision would not land "
                "on a tick"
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
                f"spacecraft {sc.name!r}: holding a position costs propellant "
                "under either authority; declare the set's "
                "[spacecraft.effectors.fuel_tank] so the bill is finite and the "
                "`fuel` row exists to be read"
            )
        if hold.authority != "pulses":
            return
        if fsw.allocation is not None and fsw.allocation.type == "thrusterTorque":
            raise ValueError(
                f"spacecraft {sc.name!r}: a thrusterTorque allocation and "
                "hillFrameRelative both command the same pulse set; the "
                "attitude loop keeps the wheels"
            )
        dumping = fsw.momentum_management
        if dumping is not None and dumping.type == "thrMomentumDumping":
            raise ValueError(
                f"spacecraft {sc.name!r}: thrMomentumDumping owns the pulse "
                "commands that hillFrameRelative needs"
            )
        blind = [
            device.name or f"THR{index}"
            for index, device in enumerate(tanked.thrusters)
            if device.max_thrust is None or device.min_on_time is None
        ]
        if blind:
            raise ValueError(
                f"spacecraft {sc.name!r}: thrusters {blind} declare no "
                "max_thrust or min_on_time; the pulse floor sets the accuracy a "
                "hold can reach, so it cannot be left unstated"
            )
        for axis, label in enumerate("XYZ"):
            components = [device.direction_B[axis] for device in tanked.thrusters]
            if max(components) <= 0.0 or min(components) >= 0.0:
                side = "+" if max(components) <= 0.0 else "-"
                raise ValueError(
                    f"spacecraft {sc.name!r}: the thruster set cannot push "
                    f"along {side}{label}_B, so no combination of its pulses "
                    "reaches the hold point on that axis"
                )

    def _check_ties(
        self, sc: SpacecraftSection, station_by_name: dict[str, GroundStationEntry]
    ) -> None:
        """Legislate one vehicle's ``[[spacecraft.link]]`` ties against its references.

        A tie names a site the vehicle already references, one tie per
        site, and that site must have an RF end to budget against. The
        last rule is not pedantry: an antenna is precisely what decides
        when a link goes quiet, so inheriting a default one would let the
        schema schedule a blackout nobody wrote.

        Args:
            sc: The vehicle whose ties are being checked.
            station_by_name: The registry, keyed by station name.

        Raises:
            ValueError: A tie dangles, repeats a site, or lands on a site
                with no declared antenna.
        """
        tied = [tie.station for tie in sc.link]
        dangling = sorted({s for s in tied if s not in sc.ground_stations})
        if dangling:
            raise ValueError(
                f"spacecraft {sc.name!r}: [[spacecraft.link]] station(s) "
                f"{dangling} are not in its ground_stations list - a tie "
                "radios a site the vehicle already references"
            )
        again = sorted({s for s in tied if tied.count(s) > 1})
        if again:
            raise ValueError(
                f"spacecraft {sc.name!r}: one [[spacecraft.link]] per site, "
                f"but {again} is declared more than once"
            )
        deaf = [s for s in tied if station_by_name[s].antenna is None]
        if deaf:
            raise ValueError(
                f"spacecraft {sc.name!r}: a tie to {deaf[0]!r} needs the site's "
                f"RF end - declare [ground_station.antenna] for {deaf[0]!r}. "
                "Its gain, power and noise temperature decide when the link "
                "goes quiet, so no default may decide that here"
            )
        # Derived antenna names must fit the module's char[20] name buffer
        # (schema/comm.py formats them; refusing here is refusing at second
        # zero - a world that cannot name its radios must not start).
        for station in sorted(set(tied)):
            for role, tag in (
                ("site", site_antenna_tag(station)),
                ("craft", craft_antenna_tag(sc.name, station)),
            ):
                if len(tag) >= ANTENNA_NAME_LIMIT:
                    raise ValueError(
                        f"spacecraft {sc.name!r}: the tie to {station!r} "
                        f"would name its {role} antenna {tag!r} "
                        f"({len(tag)} characters), but SimpleAntenna refuses "
                        f"{ANTENNA_NAME_LIMIT} or more - antenna names ride "
                        "fixed char[20] message payloads. Shorten the "
                        "station or vehicle name"
                    )

    def primary_vehicle(self) -> SpacecraftSection:
        """Return the first configured vehicle.

        Raises:
            ValueError: If the scenario has no spacecraft.
        """
        if not self.spacecraft:
            raise ValueError("scenario defines no [[spacecraft]]")
        return self.spacecraft[0]
