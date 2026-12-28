#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``[[spacecraft.maneuvers]]``: Lambert transfers and impulses.

An impulsive burn changes the hub's ``hubVelocity`` state once. The executor
runs ahead of the spacecraft in the dynamics task, so in the first step after a
burn's time it changes the state the spacecraft integrates from. A thruster
burn's executor publishes the burn instead; ``dvGuidance`` turns the vehicle to
it and ``dvExecuteGuidance`` says when the thrusters fire.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    attRefCorrection,
    dvExecuteGuidance,
    dvGuidance,
    lambertPlanner,
    lambertSecondDV,
    lambertSolver,
    lambertSurfaceRelativeVelocity,
    lambertValidator,
)
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import FSW_PROCESS, FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.fsw import ensure_trans_msg, ephem_for
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.maneuvers import ImpulseManeuver, LambertManeuver

NANO = 1_000_000_000
#: Runs ahead of the spacecraft (priority -1) in the dynamics task.
EXECUTOR_PRIORITY = 50
#: Width of Basilisk's thruster command array.
MAX_THRUSTERS = 36


class _Burn:
    """One impulse: its time, where its command comes from and what was applied.

    A burn fed by ``command_msg`` keeps the last non-zero command written
    before its group's first burn fires, since a validator zeroes any step that
    fails its checks. A burn with a ``fixed`` impulse resolves it at its time.
    """

    def __init__(
        self,
        name: str,
        at_ns: int,
        group: str,
        execution: Any,
        command_msg: Any = None,
        fixed: ImpulseManeuver | None = None,
    ) -> None:
        self.name = name
        self.at_ns = at_ns
        self.group = group
        self.execution = execution
        self.command = command_msg.addSubscriber() if command_msg is not None else None
        self.fixed = fixed
        self.applied_msg = messaging.DvBurnCmdMsg()
        self.burn_msg = messaging.DvBurnCmdMsg()
        self.dv_N: np.ndarray | None = None
        self.done = False

    @property
    def on_thrusters(self) -> bool:
        """Whether thrusters fly this burn."""
        return self.execution.execution == "thrusters"


class BurnExecutor(sysModel.SysModel):
    """Add each burn to the hub velocity in the step that integrates from its time."""

    def __init__(self, sc: Any, burns: list[_Burn]) -> None:
        """Keep the vehicle and its burns."""
        super().__init__()
        self.sc = sc
        self.burns = burns
        self._velocity: Any = None
        self._frozen: set[str] = set()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Clear every burn."""
        self._frozen = set()
        for burn in self.burns:
            burn.done = False
            burn.dv_N = None
            burn.applied_msg.write(
                messaging.DvBurnCmdMsgPayload(), CurrentSimNanos, self.moduleID
            )
            # An empty burn at its own time, so dvExecuteGuidance waits for it.
            empty = messaging.DvBurnCmdMsgPayload()
            empty.burnStartTime = burn.at_ns
            burn.burn_msg.write(empty, CurrentSimNanos, self.moduleID)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Keep the latest commands, then fire the burns that are due."""
        for burn in self.burns:
            reader = burn.command
            if reader is None or burn.group in self._frozen:
                continue
            if reader.isWritten():
                dv_N = np.array(reader().dvInrtlCmd, dtype=float)
                if np.linalg.norm(dv_N) > 0.0:
                    burn.dv_N = dv_N
        for burn in self.burns:
            if burn.on_thrusters and not burn.done:
                if burn.fixed is not None:
                    burn.dv_N = self._resolve(burn.fixed)
                if burn.dv_N is not None:
                    burn.burn_msg.write(
                        _burn_payload(burn.dv_N, burn.at_ns),
                        CurrentSimNanos,
                        self.moduleID,
                    )
        for burn in self.burns:
            if burn.done or CurrentSimNanos <= burn.at_ns:
                continue
            if burn.fixed is not None:
                burn.dv_N = self._resolve(burn.fixed)
            if burn.dv_N is None:
                continue
            if burn.on_thrusters:
                # The thrusters fly it; the command stays as published.
                burn.done = True
                self._frozen.add(burn.group)
                burn.applied_msg.write(
                    _burn_payload(burn.dv_N, burn.at_ns), CurrentSimNanos, self.moduleID
                )
                continue
            if self._velocity is None:
                # The spacecraft registers its states in its own Reset, after this one.
                self._velocity = self.sc.dynManager.getStateObject(
                    self.sc.hub.nameOfHubVelocity
                )
            velocity = np.array(self._velocity.getState(), dtype=float).reshape(3)
            self._velocity.setState((velocity + burn.dv_N).reshape(3, 1).tolist())
            burn.done = True
            self._frozen.add(burn.group)
            burn.applied_msg.write(
                _burn_payload(burn.dv_N, burn.at_ns), CurrentSimNanos, self.moduleID
            )

    def _resolve(self, cfg: ImpulseManeuver) -> np.ndarray:
        """The impulse in the inertial frame at the current state."""
        dv = np.array(cfg.dv, dtype=float)
        state = self.sc.scStateOutMsg.read()
        if cfg.frame == "hill":
            r = np.array(state.r_BN_N, dtype=float)
            v = np.array(state.v_BN_N, dtype=float)
            radial = r / np.linalg.norm(r)
            normal = np.cross(r, v)
            normal /= np.linalg.norm(normal)
            along = np.cross(normal, radial)
            return np.column_stack((radial, along, normal)) @ dv
        if cfg.frame == "body":
            return rbk.MRP2C(np.array(state.sigma_BN, dtype=float)).T @ dv
        return dv


def _burn_payload(dv_N: np.ndarray, at_ns: int) -> Any:
    """A burn command; its rotation axis is any direction across the burn."""
    payload = messaging.DvBurnCmdMsgPayload()
    payload.dvInrtlCmd = [float(v) for v in dv_N]
    payload.burnStartTime = at_ns
    across = np.eye(3)[int(np.argmin(np.abs(dv_N)))]
    payload.dvRotVecUnit = [float(v) for v in across]
    payload.dvRotVecMag = 0.0
    return payload


class _StopBefore(sysModel.SysModel):
    """Disable a task after its last step before ``at_ns``.

    ``lambertPlanner`` refuses to run at or after its maneuver time.
    """

    def __init__(self, sim: Any, task: str, at_ns: int, period_ns: int) -> None:
        """Keep the task to stop and when."""
        super().__init__()
        self.sim = sim
        self.task = task
        self.at_ns = at_ns
        self.period_ns = period_ns

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Stop the task when its next step would reach ``at_ns``."""
        if CurrentSimNanos + self.period_ns >= self.at_ns:
            self.sim.disableTask(self.task)


def build_maneuvers(ctx: SimContext) -> None:
    """Build every vehicle's ``[[spacecraft.maneuvers]]`` and their executor."""
    for bundle in ctx.bundles.values():
        if not bundle.config.maneuvers:
            continue
        burns: list[_Burn] = []
        for cfg in bundle.config.maneuvers:
            if isinstance(cfg, LambertManeuver):
                burns.extend(_build_lambert(ctx, bundle, cfg))
            else:
                at_ns = round(cfg.at * NANO)
                burns.append(_Burn(cfg.name, at_ns, cfg.name, cfg, fixed=cfg))
        executor = BurnExecutor(bundle.sc, burns)
        executor.ModelTag = f"{bundle.config.name}_burns"
        ctx.add_dyn(executor, priority=EXECUTOR_PRIORITY)
        ctx.register_tag(executor.ModelTag, executor)
        bundle.held.append(executor)
        for burn in burns:
            bundle.held.append(burn)
            ctx.add_scenario_recorder(
                f"{bundle.config.name}.{burn.name}.burn", burn.applied_msg
            )
        thruster_burns = [burn for burn in burns if burn.on_thrusters]
        if thruster_burns:
            build_thruster_burns(ctx, bundle, thruster_burns)


def _build_lambert(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: LambertManeuver
) -> list[_Burn]:
    """Planner, solver and validator; a second-burn stage with an arrival velocity."""
    prefix = f"{bundle.config.name}_{cfg.name}"
    nav = ensure_trans_msg(ctx, bundle)
    task = f"{prefix}_lambert"
    period_ns = macros.sec2nano(ctx.config.simulation.dt.fsw)
    ctx.processes[FSW_PROCESS].addTask(ctx.sim.CreateNewTask(task, period_ns))
    ctx.register_task(task)
    mu = ctx.central_mu
    planner = lambertPlanner.LambertPlanner()
    planner.ModelTag = f"{prefix}_lambertPlanner"
    planner.setR_TN_N([float(v) for v in cfg.target_N])
    planner.setManeuverTime(cfg.at)
    planner.setFinalTime(cfg.arrive)
    planner.setMu(mu)
    planner.setNumRevolutions(cfg.revolutions)
    if cfg.solver == "gooding":
        planner.useSolverGoodingMethod()
    else:
        planner.useSolverIzzoMethod()
    planner.setTransferDirection(
        messaging.RETROGRADE if cfg.direction == "retrograde" else messaging.PROGRADE
    )
    planner.navTransInMsg.subscribeTo(nav)

    solver = lambertSolver.LambertSolver()
    solver.ModelTag = f"{prefix}_lambertSolver"
    solver.lambertProblemInMsg.subscribeTo(planner.lambertProblemOutMsg)

    validator = lambertValidator.LambertValidator()
    validator.ModelTag = f"{prefix}_lambertValidator"
    validator.setManeuverTime(cfg.at)
    validator.setFinalTime(cfg.arrive)
    validator.setMaxDistanceTarget(cfg.max_miss_m)
    validator.setMinOrbitRadius(
        cfg.min_radius_m
        if cfg.min_radius_m is not None
        else float(ctx.central_body.radEquator)
    )
    sigmas = [cfg.position_sigma_m] * 3 + [cfg.velocity_sigma] * 3
    validator.setUncertaintyStates(np.diag(sigmas).tolist())
    validator.setUncertaintyDV(cfg.dv_sigma)
    validator.setDvConvergenceTolerance(cfg.dv_tolerance)
    validator.navTransInMsg.subscribeTo(nav)
    validator.lambertProblemInMsg.subscribeTo(planner.lambertProblemOutMsg)
    validator.lambertPerformanceInMsg.subscribeTo(solver.lambertPerformanceOutMsg)
    validator.lambertSolutionInMsg.subscribeTo(solver.lambertSolutionOutMsg)
    apply_params(validator, cfg.params, f"maneuver {prefix!r}")

    for priority, module in enumerate((planner, solver, validator)):
        ctx.add_to_task(task, module, priority=10 - priority)
        ctx.register_tag(module.ModelTag, module)
    stop = _StopBefore(ctx.sim, task, round(cfg.at * NANO), period_ns)
    stop.ModelTag = f"{prefix}_stop"
    ctx.add_to_task(task, stop, priority=0)
    bundle.held.append(stop)
    ctx.add_scenario_recorder(
        f"{bundle.config.name}.{cfg.name}.validation",
        validator.lambertValidatorOutMsg,
        task=FSW_TASK,
    )
    burns = [
        _Burn(cfg.name, round(cfg.at * NANO), cfg.name, cfg, validator.dvBurnCmdOutMsg)
    ]
    if cfg.arrival_velocity_N is not None:
        desired = messaging.DesiredVelocityMsgPayload()
        desired.vDesired_N = [float(v) for v in cfg.arrival_velocity_N]
        desired.maneuverTime = cfg.arrive
        desired_msg = messaging.DesiredVelocityMsg().write(desired)
        bundle.held.append(desired_msg)
    elif cfg.arrival_velocity_S is not None:
        surface = lambertSurfaceRelativeVelocity.LambertSurfaceRelativeVelocity()
        surface.ModelTag = f"{prefix}_lambertSurfaceRelativeVelocity"
        surface.setVRelativeDesired_S([float(v) for v in cfg.arrival_velocity_S])
        surface.setTime(cfg.arrive)
        surface.lambertProblemInMsg.subscribeTo(planner.lambertProblemOutMsg)
        surface.ephemerisInMsg.subscribeTo(
            ephem_for(ctx, ctx.config.world.central_body, f"maneuver {prefix!r}")
        )
        ctx.add_to_task(task, surface, priority=6)
        ctx.register_tag(surface.ModelTag, surface)
        desired_msg = surface.desiredVelocityOutMsg
    else:
        return burns
    second = lambertSecondDV.LambertSecondDV()
    second.ModelTag = f"{prefix}_lambertSecondDV"
    second.lambertSolutionInMsg.subscribeTo(solver.lambertSolutionOutMsg)
    second.desiredVelocityInMsg.subscribeTo(desired_msg)
    ctx.add_to_task(task, second, priority=5)
    ctx.register_tag(second.ModelTag, second)
    burns.append(
        _Burn(
            f"{cfg.name}_arrival",
            round(cfg.arrive * NANO),
            cfg.name,
            cfg,
            second.dvBurnCmdOutMsg,
        )
    )
    return burns


class BurnPointing(sysModel.SysModel):
    """The guidance's reference, or a burn's from its slew start to completion."""

    def __init__(self, base_msg: Any, burns: list[tuple[int, Any, Any]]) -> None:
        """Keep the base reference and each burn's (slew start, reference, status)."""
        super().__init__()
        self.base = _reader(messaging.AttRefMsgReader, base_msg)
        self.burns = [
            (
                start_ns,
                _reader(messaging.AttRefMsgReader, ref),
                _reader(messaging.DvExecutionDataMsgReader, status),
            )
            for start_ns, ref, status in burns
        ]
        self.attRefOutMsg = messaging.AttRefMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Pass on the burn reference while a burn is near or under way."""
        payload = self.base()
        for start_ns, ref, status in self.burns:
            if CurrentSimNanos < start_ns or status().burnComplete:
                continue
            candidate = ref()
            if np.all(np.isfinite(candidate.sigma_RN)) and ref.isWritten():
                payload = candidate
                break
        self.attRefOutMsg.write(payload, CurrentSimNanos, self.moduleID)


class BurnFiring(sysModel.SysModel):
    """Fire each burn's thrusters while ``dvExecuteGuidance`` says it executes.

    Each step fires for one FSW period and a half, or for the time the selected
    thrust needs to deliver what remains plus one percent, whichever is shorter;
    ``dvExecuteGuidance`` completes a burn once its velocity change is exceeded.
    """

    def __init__(
        self,
        burns: list[tuple[Any, Any, np.ndarray, float]],
        nav_msg: Any,
        mass_msg: Any,
        period_s: float,
    ) -> None:
        """Keep each burn's status, command, thruster mask and thrust."""
        super().__init__()
        self.burns = [
            (
                _reader(messaging.DvExecutionDataMsgReader, status),
                _reader(messaging.DvBurnCmdMsgReader, command),
                mask,
                thrust,
            )
            for status, command, mask, thrust in burns
        ]
        self.nav = _reader(messaging.NavTransMsgReader, nav_msg)
        self.mass = _reader(messaging.SCMassPropsMsgReader, mass_msg)
        self.period_s = period_s
        self.start: dict[int, np.ndarray] = {}
        self.thrCmdOutMsg = messaging.THRArrayOnTimeCmdMsg()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Forget every burn's starting velocity change."""
        self.start = {}

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Command each executing burn's thrusters for the time it still needs."""
        on = np.zeros(MAX_THRUSTERS)
        accumulated = np.array(self.nav().vehAccumDV, dtype=float)
        mass = float(self.mass().massSC)
        for index, (status, command, mask, thrust) in enumerate(self.burns):
            if not (status.isWritten() and status().burnExecuting):
                continue
            start = self.start.setdefault(index, accumulated)
            owed = np.linalg.norm(command().dvInrtlCmd) - np.linalg.norm(
                accumulated - start
            )
            seconds = min(1.5 * self.period_s, max(owed, 0.0) * 1.01 * mass / thrust)
            on[: len(mask)] = np.maximum(on[: len(mask)], mask * seconds)
        payload = messaging.THRArrayOnTimeCmdMsgPayload()
        payload.OnTimeRequest = [float(v) for v in on]
        self.thrCmdOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def build_thruster_burns(
    ctx: SimContext, bundle: SpacecraftBundle, burns: list[_Burn]
) -> None:
    """Point and fire for each thruster burn; the controller follows the pointing."""
    name = bundle.config.name
    thruster = bundle.thruster
    tracking = bundle.fsw.get("tracking_error")
    reference = bundle.fsw.get("reference")
    if thruster is None or thruster.cmd_src_msg is not None:
        raise BuildError(
            f"spacecraft {name!r}: a thruster burn needs a thruster set that nothing "
            "else commands"
        )
    if tracking is None or reference is None:
        raise BuildError(
            f"spacecraft {name!r}: a thruster burn turns the vehicle through its "
            "guidance and control; declare a single guidance and a controller"
        )
    devices = _thruster_devices(bundle)
    forces = [float(t.MaxThrust) for t in thruster.factory.thrusterList.values()]
    nav = ensure_trans_msg(ctx, bundle)
    pointing_inputs = []
    firing_inputs = []
    for index, burn in enumerate(burns):
        prefix = f"{name}_{burn.name}"
        names = burn.execution.thrusters or [d.name or str(i) for i, d in devices]
        mask = np.array(
            [1.0 if (d.name or str(i)) in names else 0.0 for i, d in devices]
        )
        thrusts = [
            np.asarray(d.direction_B, dtype=float) * force * m
            for (_, d), force, m in zip(devices, forces, mask, strict=True)
        ]
        axis = np.sum(thrusts, axis=0)
        guidance = dvGuidance.dvGuidance()
        guidance.ModelTag = f"{prefix}_dvGuidance"
        guidance.burnDataInMsg.subscribeTo(burn.burn_msg)
        correction = attRefCorrection.attRefCorrection()
        correction.ModelTag = f"{prefix}_thrustAxis"
        correction.sigma_BcB = list(_axis_to_x(np.asarray(axis, dtype=float)))
        correction.attRefInMsg.subscribeTo(guidance.attRefOutMsg)
        execute = dvExecuteGuidance.dvExecuteGuidance()
        execute.ModelTag = f"{prefix}_dvExecute"
        execute.burnDataInMsg.subscribeTo(burn.burn_msg)
        execute.navDataInMsg.subscribeTo(nav)
        for offset, module in enumerate((guidance, correction)):
            ctx.add_fsw(module, priority=40 - 2 * index - offset)
            ctx.register_tag(module.ModelTag, module)
        # After the navigation it reads, which runs at the default priority.
        ctx.add_fsw(execute)
        ctx.register_tag(execute.ModelTag, execute)
        ctx.add_scenario_recorder(
            f"{name}.{burn.name}.execution", execute.burnExecOutMsg, task=FSW_TASK
        )
        slew_start = burn.at_ns - round(burn.execution.slew_s * NANO)
        pointing_inputs.append(
            (slew_start, correction.attRefOutMsg, execute.burnExecOutMsg)
        )
        firing_inputs.append(
            (execute.burnExecOutMsg, burn.burn_msg, mask, float(np.linalg.norm(axis)))
        )

    pointing = BurnPointing(reference, pointing_inputs)
    pointing.ModelTag = f"{name}_burnPointing"
    ctx.add_fsw(pointing, priority=10)
    ctx.register_tag(pointing.ModelTag, pointing)
    tracking.attRefInMsg.subscribeTo(pointing.attRefOutMsg)
    firing = BurnFiring(
        firing_inputs, nav, bundle.sc.scMassOutMsg, ctx.config.simulation.dt.fsw
    )
    firing.ModelTag = f"{name}_burnFiring"
    ctx.add_fsw(firing, priority=-2)
    ctx.register_tag(firing.ModelTag, firing)
    thruster.effector.cmdsInMsg.subscribeTo(firing.thrCmdOutMsg)
    thruster.cmd_src_msg = firing.thrCmdOutMsg
    bundle.held.extend([pointing, firing])


def _reader(kind: Any, message: Any) -> Any:
    """A reader of ``message``, which may come from a C or a C++ module."""
    reader = kind()
    reader.subscribeTo(message)
    return reader


def _thruster_devices(bundle: SpacecraftBundle) -> list[tuple[int, Any]]:
    """The vehicle's thruster devices, in effector order."""
    for effector in bundle.config.effectors:
        if effector.type == "thrusters":
            return list(enumerate(effector.thrusters))
    return []


def _axis_to_x(axis_B: np.ndarray) -> np.ndarray:
    """sigma_BcB of the frame whose first axis is ``axis_B``."""
    first = axis_B / np.linalg.norm(axis_B)
    helper = np.eye(3)[int(np.argmin(np.abs(first)))]
    second = np.cross(first, helper)
    second /= np.linalg.norm(second)
    third = np.cross(first, second)
    return rbk.C2MRP(np.vstack((first, second, third)))
