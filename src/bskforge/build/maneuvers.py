#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``[[spacecraft.maneuvers]]``: Lambert transfers and impulses applied to the hub.

Each burn changes the hub's ``hubVelocity`` state once. The executor runs ahead
of the spacecraft in the dynamics task, so in the first step after a burn's time
it changes the state the spacecraft integrates from.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    lambertPlanner,
    lambertSecondDV,
    lambertSolver,
    lambertValidator,
)
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import FSW_PROCESS, FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.fsw import ensure_trans_msg
from bskforge.build.registry import apply_params
from bskforge.schema.maneuvers import ImpulseManeuver, LambertManeuver

NANO = 1_000_000_000
#: Runs ahead of the spacecraft (priority -1) in the dynamics task.
EXECUTOR_PRIORITY = 50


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
        command_msg: Any = None,
        fixed: ImpulseManeuver | None = None,
    ) -> None:
        self.name = name
        self.at_ns = at_ns
        self.group = group
        self.command = command_msg.addSubscriber() if command_msg is not None else None
        self.fixed = fixed
        self.applied_msg = messaging.DvBurnCmdMsg()
        self.dv_N: np.ndarray | None = None
        self.done = False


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
            if burn.done or CurrentSimNanos <= burn.at_ns:
                continue
            if burn.fixed is not None:
                burn.dv_N = self._resolve(burn.fixed)
            if burn.dv_N is None:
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
            payload = messaging.DvBurnCmdMsgPayload()
            payload.dvInrtlCmd = [float(v) for v in burn.dv_N]
            payload.burnStartTime = burn.at_ns
            burn.applied_msg.write(payload, CurrentSimNanos, self.moduleID)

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
                burns.append(_Burn(cfg.name, at_ns, cfg.name, fixed=cfg))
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
    burns = [_Burn(cfg.name, round(cfg.at * NANO), cfg.name, validator.dvBurnCmdOutMsg)]
    if cfg.arrival_velocity_N is None:
        return burns

    desired = messaging.DesiredVelocityMsgPayload()
    desired.vDesired_N = [float(v) for v in cfg.arrival_velocity_N]
    desired.maneuverTime = cfg.arrive
    desired_msg = messaging.DesiredVelocityMsg().write(desired)
    bundle.held.append(desired_msg)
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
            second.dvBurnCmdOutMsg,
        )
    )
    return burns
