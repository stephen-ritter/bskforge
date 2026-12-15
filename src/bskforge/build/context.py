#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Build-time context shared by all builder phases."""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from typing import Any

from Basilisk.architecture import messaging
from Basilisk.utilities import SimulationBaseClass, macros

from bskforge.errors import BuildError
from bskforge.schema.root import ScenarioConfig
from bskforge.schema.spacecraft import SpacecraftSection

DYN_PROCESS = "dynamicsProcess"
DYN_TASK = "dynamicsTask"
FSW_PROCESS = "fswProcess"
FSW_TASK = "fswTask"


@dataclass
class RecorderSpec:
    """A registered recorder: output name and Basilisk recorder module."""

    key: str
    recorder: Any


@dataclass
class RwBundle:
    """Reaction-wheel effector handles needed by later phases."""

    effector: Any
    factory: Any
    cfg_msg: Any
    recorder_cfg: Any = None


@dataclass
class ThrusterBundle:
    """Thruster effector handles needed by later phases."""

    effector: Any
    factory: Any
    cfg_msg: Any
    cmd_src_msg: Any = None  # message driving ``effector.cmdsInMsg``
    tank: Any = None  # FuelTank effector when the set declares a tank
    tank_model: Any = None  # the tank's mass model, kept referenced alive


@dataclass
class MtbBundle:
    """Magnetic torque-bar effector handles needed by later phases."""

    effector: Any
    params_msg: Any
    cmd_src_msg: Any = None  # message driving ``effector.mtbCmdInMsg``


@dataclass
class SpacecraftBundle:
    """Per-vehicle state assembled across builder phases."""

    config: SpacecraftSection
    sc: Any
    ext_ft: Any
    veh_config_msg: Any
    rw: RwBundle | None = None
    thruster: ThrusterBundle | None = None
    mtb: MtbBundle | None = None
    resolved_env: Any = None
    fsw: dict[str, Any] = field(default_factory=dict)
    sensor_msgs: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    css_clusters: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    hinge_msgs: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    estimator_msg: Any = None
    recorders: list[RecorderSpec] = field(default_factory=list)


class SimContext:
    """Owns the Basilisk ``SimBaseClass`` and everything assembled onto it.

    Attributes:
        config: Validated scenario configuration.
        sim: The Basilisk simulation object under construction.
        bundles: Per-vehicle bundles keyed by vehicle name.
        grav_factory: The shared ``gravBodyFactory``.
        central_body: ``BodyData`` of the central gravitating body.
        ground_access_msgs: ``AccessMsg`` per ``(station, vehicle)`` pair,
            filled by the ground-station phase; empty without a registry.
    """

    def __init__(self, config: ScenarioConfig) -> None:
        """Create the context and the standard dynamics/FSW processes."""
        self.config = config
        self.sim = SimulationBaseClass.SimBaseClass()
        self.bundles: dict[str, SpacecraftBundle] = {}
        self.grav_factory: Any = None
        self.central_body: Any = None
        self.central_mu: float = 0.0
        self._sun_msg: Any = None
        self.modules_by_tag: dict[str, Any] = {}
        self.processes: dict[str, Any] = {}
        self._tasks: dict[str, str] = {}
        self.spice: Any = None
        self.planet_state_msgs: dict[str, Any] = {}
        self.env_modules: dict[tuple[str, str], Any] = {}
        self.env_msgs: dict[tuple[str, str], Any] = {}
        self.eclipse: Any = None
        self.scenario_recorders: list[RecorderSpec] = []
        self.ground_access_msgs: dict[tuple[str, str], Any] = {}
        self.ground_station_mods: dict[str, Any] = {}
        self.link_budgets: dict[tuple[str, str], Any] = {}
        self._planet_feed_msg: Any = None
        self.viz: Any = None
        # Basilisk ``write()`` copies a payload's FIELD POINTERS, not its
        # strings: a payload holding a ``PlanetName`` whose owner dies
        # leaves the message reading freed memory (measured: "\udcf7x"
        # where "earth" was written). Every payload we write into a static
        # message is parked here so the message always outlives its author.
        self._static_payloads: list[Any] = []
        # And the static messages themselves: a Python-built message
        # whose proxy is collected has its BUFFER freed under subscribers.
        self._central_state_msg: dict[str, Any] = {}

        self._create_processes()
        self._tasks[DYN_TASK] = DYN_TASK
        self._tasks[FSW_TASK] = FSW_TASK

    def _create_processes(self) -> None:
        """Create the dynamics and FSW processes.

        Basilisk steps processes in descending priority, so the dynamics
        process (priority 3) runs *before* the FSW process (priority 2)
        and any custom process (default priority 1) last: every FSW tick
        then reads ephemerides and sensor messages written in the same
        time step.
        """
        sim = self.sim
        dyn_process = sim.CreateNewProcess(DYN_PROCESS, priority=3)
        self.processes[DYN_PROCESS] = dyn_process
        dyn_process.addTask(
            sim.CreateNewTask(
                DYN_TASK, macros.sec2nano(self.config.simulation.dt.dynamics)
            )
        )
        fsw_process = sim.CreateNewProcess(FSW_PROCESS, priority=2)
        self.processes[FSW_PROCESS] = fsw_process
        fsw_process.addTask(
            sim.CreateNewTask(FSW_TASK, macros.sec2nano(self.config.simulation.dt.fsw))
        )

    # -- task helpers ------------------------------------------------------

    def add_dyn(self, model: Any, priority: int = -1) -> None:
        """Add ``model`` to the dynamics task."""
        self.sim.AddModelToTask(DYN_TASK, model, ModelPriority=priority)

    def add_fsw(self, model: Any, priority: int = -1) -> None:
        """Add ``model`` to the FSW task."""
        self.sim.AddModelToTask(FSW_TASK, model, ModelPriority=priority)

    def add_to_task(self, task_name: str, model: Any, priority: int = -1) -> None:
        """Add ``model`` to a named task (``dynamicsTask``/``fswTask``/custom).

        Raises:
            BuildError: The named task was never created.
        """
        if task_name not in self.tasks:
            known = ", ".join(sorted(self.tasks))
            raise BuildError(f"unknown task {task_name!r}; defined tasks: {known}")
        self.sim.AddModelToTask(task_name, model, ModelPriority=priority)

    def ensure_process(self, name: str, priority: int) -> Any:
        """Return the named process, creating it if it does not exist yet.

        Args:
            name: Process name.
            priority: Priority used if the process must be created.

        Returns:
            The Basilisk process object.
        """
        if name not in self.processes:
            self.processes[name] = self.sim.CreateNewProcess(name, priority=priority)
        return self.processes[name]

    def register_tag(self, tag: str, module: Any) -> None:
        """Register a module under ``tag`` so ``[custom]`` can address it.

        Args:
            tag: ModelTag-style handle used in ``[custom.connections]``.
            module: The Basilisk module instance.

        Raises:
            BuildError: The tag is already registered.
        """
        if tag in self.modules_by_tag:
            raise BuildError(f"duplicate module tag {tag!r}")
        self.modules_by_tag[tag] = module

    @property
    def tasks(self) -> dict[str, str]:
        """Map of logical task name to Basilisk task name (identity today)."""
        return self._tasks

    @property
    def central_grav_bodies(self) -> list[Any]:
        """All gravity bodies created by the world phase (for addBodiesTo)."""
        return list(self.grav_factory.gravBodies) if self.grav_factory else []

    def stop_time_ns(self) -> int:
        """Return the configured scenario duration in nanoseconds."""
        return macros.sec2nano(self.config.simulation.duration)

    def dyn_rate_ns(self) -> int:
        """Return the dynamics task rate in nanoseconds."""
        return macros.sec2nano(self.config.simulation.dt.dynamics)

    # -- shared messages -----------------------------------------------------

    def ensure_sun_msg(self) -> Any:
        """Return the shared sun ephemeris message, creating it on demand.

        With SPICE enabled and the sun among the gravity bodies, the live
        ``SpicePlanetStateMsg`` is used; otherwise the sun is the fixed
        inertial vector from ``[world.sun]``.
        """
        if self._sun_msg is None:
            spice_msg = self.planet_state_msgs.get("sun")
            if spice_msg is not None:
                self._sun_msg = spice_msg
                return self._sun_msg
            payload = messaging.SpicePlanetStateMsgPayload(  # ty: ignore
                PositionVector=list(self.config.world.sun.position)
            )
            msg = messaging.SpicePlanetStateMsg()
            self._static_payloads.append(payload)
            msg.write(payload)
            self._sun_msg = msg
        return self._sun_msg

    def add_scenario_recorder(
        self,
        key: str,
        msg: Any,
        sample_time: float | None = None,
        task: str = DYN_TASK,
    ) -> None:
        """Record a scenario-level message (no spacecraft bundle)."""
        from Basilisk.utilities import simHelpers

        if sample_time is None:
            sample_time = simHelpers.samplingTime(
                self.stop_time_ns(),
                self.dyn_rate_ns(),
                self.config.logging.default_num_points,
            )
        recorder = msg.recorder(int(sample_time))
        if task == DYN_TASK:
            self.add_dyn(recorder, priority=100)
        else:
            self.add_to_task(task, recorder)
        self.scenario_recorders.append(RecorderSpec(key=key, recorder=recorder))

    def central_state_msg(self) -> Any:
        """Return the central body's ``SpicePlanetStateMsg``.

        SPICE-driven when available; otherwise a static message with the
        central body at the (fixed) inertial origin.
        """
        key = self.config.world.central_body.lower()
        msg = self.planet_state_msgs.get(key)
        if msg is not None:
            return msg
        cached = self._central_state_msg.get(key)
        if cached is not None:
            return cached
        # The name is not decoration: Basilisk modules that resolve a
        # body by SPICE name (eclipse refuses "unrecognized planetSpiceName"
        # outright) read it, and an analytic Earth is still Earth.
        name = sys.intern(key)
        payload = messaging.SpicePlanetStateMsgPayload(  # ty: ignore
            PositionVector=[0.0, 0.0, 0.0], PlanetName=name
        )
        static = messaging.SpicePlanetStateMsg()
        # Both objects are parked on ctx, and this is the field law of
        # Basilisk messaging, not belt-and-braces: a message built in
        # Python whose proxy dies has its buffer FREED (eclipse then reads
        # the freed name - measured as "\x0b|" where "earth" was written),
        # and ``write()`` likewise hands out the payload's field memory.
        # The message lives as long as the world that subscribes to it.
        self._static_payloads.append((payload, name))
        static.write(payload)
        self._central_state_msg[key] = static
        return static

    def rotating_planet_msg(self) -> Any:
        """Return a planet-state message that SPINS.

        For readers that need a ground track: stations, and the RF ends
        mounted on them.

        SPICE-driven worlds hand over their ephemeris message. An analytic
        world publishes the sidereal feed on first request, once per
        scenario, so every station in the graph stands on the same rotating
        planet.

        Deliberately NOT :meth:`central_state_msg`. That one hands a parked
        placeholder to consumers that never asked for a rotating world, and
        switching it would move worlds nobody declared. A site fed by the
        placeholder does not drift: its antenna's phase centre collapses to
        the planet's centre and its horizon reads ``NaN``, while the link
        budget still reports a self-consistent, constant, wrong number.

        Returns:
            The ``SpicePlanetStateMsg`` readers subscribe to for access and
            RF geometry.
        """
        key = self.config.world.central_body.lower()
        msg = self.planet_state_msgs.get(key)
        if msg is not None:
            return msg
        if self._planet_feed_msg is None:
            from bskforge.build.world import publish_planet_feed

            self._planet_feed_msg = publish_planet_feed(self)
        return self._planet_feed_msg
