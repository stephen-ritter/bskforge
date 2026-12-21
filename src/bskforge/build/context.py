#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Build-time context shared by all builder phases."""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from Basilisk.architecture import messaging
from Basilisk.utilities import SimulationBaseClass, macros

from bskforge.errors import BuildError
from bskforge.modes import FswModes
from bskforge.schema.root import ScenarioConfig
from bskforge.schema.spacecraft import SpacecraftSection

#: Why a scenario that reads the Sun without placing it does not build.
SUN_NEEDED = (
    "the scenario needs the Sun (sun sensors, SRP, eclipse, power, thermal or a "
    'module reading "ephemeris.sun") but does not place it: enable [world.spice] '
    'with an epoch and "sun" in [[world.gravities]], or set [world.sun] position '
    "for a fixed Sun"
)

DYN_PROCESS = "dynamicsProcess"
DYN_TASK = "dynamicsTask"
FSW_PROCESS = "fswProcess"
FSW_TASK = "fswTask"
#: Dynamics recorders run last in each step, so a sample holds that step's state.
RECORDER_PRIORITY = -1000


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
    speed_msg: Any = None  # wheel speeds the flight software reads
    torque_in: Any = None  # input the flight software's motor torques drive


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
class CmgBundle:
    """Control moment gyro handles needed by later phases."""

    effector: Any
    cfg_msg: Any  # FSW ``VSCMGArrayConfigMsg``
    recorder_cfg: Any = None
    cmd_src_msg: Any = None  # message driving ``effector.cmdsInMsg``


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
    cmg: CmgBundle | None = None
    resolved_env: Any = None
    fsw: dict[str, Any] = field(default_factory=dict)
    sensor_msgs: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    css_clusters: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    hinge_msgs: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    body_msgs: dict[str, tuple[Any, Any]] = field(default_factory=dict)
    held: list[Any] = field(default_factory=list)
    viz_parts: list[tuple[str, Any, Any]] = field(default_factory=list)
    estimator_msg: Any = None
    modes: FswModes | None = None
    recorders: list[RecorderSpec] = field(default_factory=list)
    data: Any = None  # DataBundle when [spacecraft.data] is declared
    power_nodes: list[Any] = field(default_factory=list)  # loads built elsewhere
    antennas: list[Any] = field(default_factory=list)
    bodies: dict[str, Any] = field(default_factory=dict)  # name -> state effector
    electrostatic_force: Any = None  # CmdForceInertialMsg under [spacecraft.charging]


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
        self.strip_mods: dict[str, Any] = {}
        self.link_budgets: dict[tuple[str, str], Any] = {}
        self._planet_feed_msg: Any = None
        self.viz: Any = None
        self.cameras: dict[int, Any] = {}
        self.mujoco_scenes: dict[str, Any] = {}
        # ``write()`` keeps the payload's field pointers, so every payload
        # written to a static message is held here for the context's lifetime.
        self._static_payloads: list[Any] = []
        # A Python-built message frees its buffer when its proxy is collected.
        self._central_state_msg: dict[str, Any] = {}

        self._create_processes()
        self._tasks[DYN_TASK] = DYN_TASK
        self._tasks[FSW_TASK] = FSW_TASK

    def _create_processes(self) -> None:
        """Create the dynamics and FSW processes.

        Dynamics (priority 3) runs before FSW (priority 2), so each FSW tick
        reads messages written in the same time step.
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

    def scenario_path(self, path_str: str) -> Path:
        """Resolve ``path_str`` against the scenario file's directory when relative."""
        path = Path(path_str)
        if path.is_absolute() or path.exists():
            return path
        source = getattr(self.config, "source_path", None)
        if source is not None:
            candidate = Path(str(source)).parent / path
            if candidate.exists():
                return candidate
        raise BuildError(
            f"file {path_str!r} not found "
            "(relative paths resolve against the scenario file's directory)"
        )

    def add_dyn(self, model: Any, priority: int = -1) -> None:
        """Add ``model`` to the dynamics task."""
        self.sim.AddModelToTask(DYN_TASK, model, ModelPriority=priority)

    def add_fsw(self, model: Any, priority: int = -1) -> None:
        """Add ``model`` to the FSW task."""
        self.sim.AddModelToTask(FSW_TASK, model, ModelPriority=priority)

    def add_to_task(self, task_name: str, model: Any, priority: int = -1) -> None:
        """Add ``model`` to a named task: the dynamics, FSW or a registered task.

        Raises:
            BuildError: The named task was never created.
        """
        if task_name not in self.tasks:
            known = ", ".join(sorted(self.tasks))
            raise BuildError(f"unknown task {task_name!r}; defined tasks: {known}")
        self.sim.AddModelToTask(task_name, model, ModelPriority=priority)

    def register_task(self, name: str) -> None:
        """Make a task created on ``self.sim`` addressable by ``add_to_task``."""
        self._tasks[name] = name

    def ensure_process(self, name: str, priority: int) -> Any:
        """Return the named process, creating it with ``priority`` if missing."""
        if name not in self.processes:
            self.processes[name] = self.sim.CreateNewProcess(name, priority=priority)
        return self.processes[name]

    def register_tag(self, tag: str, module: Any) -> None:
        """Register a module under its unique ``tag``.

        Raises:
            BuildError: The tag is already registered.
        """
        if tag in self.modules_by_tag:
            raise BuildError(f"duplicate module tag {tag!r}")
        self.modules_by_tag[tag] = module

    @property
    def tasks(self) -> dict[str, str]:
        """Map of logical task name to Basilisk task name."""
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

    def hold(self, *objects: Any) -> None:
        """Keep static payloads and messages alive for the context's lifetime."""
        self._static_payloads.extend(objects)

    def ensure_sun_msg(self) -> Any:
        """Return the sun ephemeris: SPICE when it places the Sun, else ``[world.sun]``.

        Raises BuildError when neither does: no scenario gets a Sun it did not ask for.
        """
        msg = self.placed_sun_msg()
        if msg is None:
            raise BuildError(SUN_NEEDED)
        return msg

    def placed_sun_msg(self) -> Any:
        """Return the sun ephemeris the scenario places, or None when it places none."""
        if self._sun_msg is None:
            spice_msg = self.planet_state_msgs.get("sun")
            if spice_msg is not None:
                self._sun_msg = spice_msg
                return self._sun_msg
            fixed = self.config.world.sun
            if fixed is None:
                return None
            payload = messaging.SpicePlanetStateMsgPayload(  # ty: ignore
                PositionVector=list(fixed.position)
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
        recorder = self.attach_recorder(msg, sample_time, task)
        self.scenario_recorders.append(RecorderSpec(key=key, recorder=recorder))

    def attach_recorder(
        self, msg: Any, sample_time: float | None = None, task: str = DYN_TASK
    ) -> Any:
        """Schedule a recorder on ``msg``; the default rate spreads the run's points."""
        from Basilisk.utilities import simHelpers

        if sample_time is None:
            sample_time = simHelpers.samplingTime(
                self.stop_time_ns(),
                self.dyn_rate_ns(),
                self.config.logging.default_num_points,
            )
        recorder = msg.recorder(int(sample_time))
        if task == DYN_TASK:
            self.add_dyn(recorder, priority=RECORDER_PRIORITY)
        else:
            self.add_to_task(task, recorder)
        return recorder

    def central_state_msg(self) -> Any:
        """Return the central body state: SPICE when available, else static."""
        key = self.config.world.central_body.lower()
        msg = self.planet_state_msgs.get(key)
        if msg is not None:
            return msg
        cached = self._central_state_msg.get(key)
        if cached is not None:
            return cached
        # Modules such as eclipse resolve the body by its SPICE name.
        name = sys.intern(key)
        payload = messaging.SpicePlanetStateMsgPayload(  # ty: ignore
            PositionVector=[0.0, 0.0, 0.0],
            PlanetName=name,
            J20002Pfix=[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        )
        static = messaging.SpicePlanetStateMsg()
        # Payload, name and message are held on the context so subscribers
        # never read freed memory.
        self._static_payloads.append((payload, name))
        static.write(payload)
        self._central_state_msg[key] = static
        return static

    def rotating_planet_msg(self) -> Any:
        """Return a rotating planet-state message for ground stations and RF links.

        Uses the SPICE ephemeris when available, else one shared sidereal feed.
        Ground sites must not use :meth:`central_state_msg`: its static state
        does not rotate and yields ``NaN`` horizons.
        """
        key = self.config.world.central_body.lower()
        msg = self.planet_state_msgs.get(key)
        if msg is not None:
            return msg
        if self._planet_feed_msg is None:
            from bskforge.build.world import publish_planet_feed

            self._planet_feed_msg = publish_planet_feed(self)
        return self._planet_feed_msg
