#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``[spacecraft.fsw.translation]``: hold a point in another vehicle's Hill frame.

Basilisk's ``hillFrameRelativeControl`` computes an inertial force from the
``[[formations]]`` relative state. Authority ``ideal`` applies it through
``extForceTorque``; ``pulses`` allocates it across the thruster set (non-negative,
body frame, limited by ``min_on_time``) and drives Basilisk's firing stage.
Thrusters carry force only; attitude stays with the wheels.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import hillFrameRelativeControl, meanOEFeedback
from Basilisk.utilities import orbitalMotion

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.docking import build_dock, joint_named
from bskforge.build.docking_pulses import build_dock_pulses
from bskforge.build.forces import apply_inertial_force
from bskforge.build.formation_control import (
    build_electrostatic_tractor,
    build_inertial_cart_feedback,
    build_reconfiguration,
)
from bskforge.build.fsw import _build_firing_logic, ensure_trans_msg
from bskforge.build.registry import apply_params
from bskforge.build.small_body import (
    build_small_body_nav,
    build_small_body_waypoints,
)
from bskforge.errors import BuildError
from bskforge.schema.fsw import MeanOeFeedbackTranslation, ThrusterTorqueAllocation

MAX_PULSES = 36  # Basilisk's fixed thruster-array width


def _nnls(matrix: np.ndarray, target: np.ndarray, iterations: int = 400) -> np.ndarray:
    """Least-squares solution of ``matrix @ x = target`` with ``x >= 0``.

    Uses multiplicative updates so thrusters are never commanded to pull.
    """
    gram = matrix.T @ matrix
    right = matrix.T @ target
    x = np.clip(right, 0.0, None)
    if not x.any():
        x = np.ones(matrix.shape[1]) / matrix.shape[1]
    scale = np.trace(gram) / matrix.shape[1]
    for _ in range(iterations):
        denominator = gram @ x + 1e-12 * max(scale, 1.0)
        x = x * np.clip(right, 0.0, None) / denominator
    return np.clip(x, 0.0, None)


def _to_body(att_msg: Any, vector_N: np.ndarray) -> np.ndarray:
    """Rotate an inertial vector into the body frame (``MRP2C`` is N-to-B)."""
    from Basilisk.utilities import RigidBodyKinematics as rbk

    return rbk.MRP2C(np.array(att_msg.read().sigma_BN, dtype=float)) @ vector_N


def _to_inertial(att_msg: Any, vector_B: np.ndarray) -> np.ndarray:
    """Rotate a body vector into the inertial frame."""
    from Basilisk.utilities import RigidBodyKinematics as rbk

    return rbk.MRP2C(np.array(att_msg.read().sigma_BN, dtype=float)).T @ vector_B


class HoldController(sysModel.SysModel):
    """Deadband, force limit and update period between controller and dynamics.

    The force is re-decided every ``period`` seconds and held in between; the
    deadband has inner and outer thresholds so a vehicle at the edge does not
    fire every tick.

    Attributes:
        commanded_msg: Inertial force passed to the dynamics.
        applied_msg: Inertial force the dynamics received.
        pulses_msg: Per-device on-times; all zero under ideal authority.
    """

    def __init__(
        self,
        demand_msg: Any,
        hill_msg: Any,
        att_msg: Any,
        *,
        hold_H: np.ndarray,
        period_s: float,
        dt_s: float,
        inner_m: float,
        outer_m: float,
        max_force: float | None,
        authority: str,
        directions: np.ndarray | None,
        moments: np.ndarray | None,
        thrusts: np.ndarray | None = None,
        min_floor: float = 0.0,
    ) -> None:
        """Store the inputs, the hold geometry and the pulse set."""
        super().__init__()
        self.demand_msg = demand_msg
        self.hill_msg = hill_msg
        self.att_msg = att_msg
        self.hold_H = hold_H
        self.steps = max(1, round(period_s / dt_s))
        self.inner_m = inner_m
        self.outer_m = outer_m
        self.max_force = max_force
        self.authority = authority
        self.directions = directions
        self.moments = moments
        self.thrusts = thrusts
        self.min_floor = min_floor
        self.commanded_msg = messaging.CmdForceInertialMsg()
        self.applied_msg = messaging.CmdForceInertialMsg()
        self.thrForceCmdOutMsg = messaging.THRArrayCmdForceMsg()
        # Written as zeros under ideal authority.
        self.pulses_msg = messaging.THRArrayOnTimeCmdMsg()
        self._tick = 0
        self._engaged = False
        self._force_N = np.zeros(3)
        self._applied = np.zeros(3)
        self._forces = np.zeros(MAX_PULSES)
        self.dt_s = dt_s

    def Reset(self, CurrentSimNanos: int) -> None:
        """Start parked: no command, no firing, deadband disengaged."""
        self._tick = 0
        self._engaged = False
        self._force_N = np.zeros(3)
        self._applied = np.zeros(3)
        self._forces = np.zeros(MAX_PULSES)
        self._write(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Decide on a period boundary, hold the decision in between."""
        if self._tick % self.steps == 0:
            self._decide()
        self._tick += 1
        self._write(CurrentSimNanos)

    def _decide(self) -> None:
        """Re-evaluate the deadband and re-allocate the commanded force."""
        state = self.hill_msg.read()
        error = np.array(state.r_DC_H, dtype=float) - self.hold_H
        offset = float(np.linalg.norm(error))
        if offset > self.outer_m:
            self._engaged = True
        elif offset < self.inner_m:
            self._engaged = False
        if not self._engaged:
            self._force_N = np.zeros(3)
            self._forces = np.zeros(MAX_PULSES)
            self._applied = np.zeros(3)
            return
        force = np.array(self.demand_msg.read().forceRequestInertial, dtype=float)
        magnitude = float(np.linalg.norm(force))
        if self.max_force is not None and magnitude > self.max_force:
            force = force * (self.max_force / magnitude)
        self._force_N = force
        if self.authority == "ideal":
            self._forces = np.zeros(MAX_PULSES)
            return
        self._allocate(force)

    def _allocate(self, force_N: np.ndarray) -> None:
        """Split the body-frame force across the set, unilaterally."""
        directions = self.directions
        moments = self.moments
        thrusts = self.thrusts
        if directions is None or moments is None or thrusts is None:
            return  # ideal authority: no thruster set is wired
        force_B = _to_body(self.att_msg, force_N)
        stack = np.vstack((directions.T, moments.T))
        target = np.concatenate((force_B, np.zeros(3)))
        magnitudes = _nnls(stack, target)
        # A demand below ``peak * min_on_time / dt`` would fire a full minimum
        # pulse, so those devices are dropped and the force re-split.
        quantum = thrusts * self.min_floor / self.dt_s
        keep = magnitudes >= quantum
        if not keep.any():
            # Any command now would overshoot; fire nothing this tick.
            self._forces = np.zeros(MAX_PULSES)
            self._applied = np.zeros(3)
            return
        if not np.array_equal(keep, np.ones_like(keep)):
            trimmed = np.zeros_like(magnitudes)
            trimmed[keep] = _nnls(stack[:, keep], target)
            magnitudes = np.where(keep, trimmed, 0.0)
        self._forces = np.zeros(MAX_PULSES)
        self._forces[: len(magnitudes)] = magnitudes
        self._applied = _to_inertial(self.att_msg, directions.T @ magnitudes)

    def _write(self, CurrentSimNanos: int) -> None:
        """Publish command, applied force and per-device forces for this tick."""
        if self.authority == "ideal":
            self._applied = self._force_N
        commanded = messaging.CmdForceInertialMsgPayload(
            forceRequestInertial=[float(v) for v in self._force_N]
        )
        applied = messaging.CmdForceInertialMsgPayload(
            forceRequestInertial=[float(v) for v in self._applied]
        )
        forces = messaging.THRArrayCmdForceMsgPayload()
        forces.thrForce = [float(v) for v in self._forces]
        on_times = messaging.THRArrayOnTimeCmdMsgPayload()
        on_times.OnTimeRequest = [0.0] * MAX_PULSES
        self.commanded_msg.write(commanded, CurrentSimNanos, self.moduleID)
        self.applied_msg.write(applied, CurrentSimNanos, self.moduleID)
        self.thrForceCmdOutMsg.write(forces, CurrentSimNanos, self.moduleID)
        if self.authority == "ideal":
            self.pulses_msg.write(on_times, CurrentSimNanos, self.moduleID)


def build_translations(ctx: SimContext) -> None:
    """Build every ``[spacecraft.fsw.translation]`` controller and force path.

    Must run after ``[[formations]]``, which creates the Hill-frame converters.
    """
    for bundle in ctx.bundles.values():
        fsw = bundle.config.fsw
        if fsw is not None and fsw.small_body_nav is not None:
            build_small_body_nav(ctx, bundle, fsw.small_body_nav)
        cfg = fsw.translation if fsw is not None else None
        if cfg is None:
            continue
        if cfg.type == "dock":
            joint = joint_named(ctx, cfg.constraint)
            converter = _hill_converter(ctx, bundle.config.name, joint.parent)
            if cfg.authority == "pulses":
                build_dock_pulses(ctx, bundle, cfg, *_set_geometry(bundle))
                continue
            build_dock(ctx, bundle, cfg, converter.hillStateOutMsg)
            continue
        if cfg.type == "meanOEFeedback":
            _build_mean_oe_feedback(ctx, bundle, cfg)
            continue
        if cfg.type == "smallBodyWaypoint":
            build_small_body_waypoints(ctx, bundle, cfg)
            continue
        if cfg.type == "inertialCartFeedback":
            build_inertial_cart_feedback(ctx, bundle, cfg)
            continue
        if cfg.type == "etSphericalControl":
            build_electrostatic_tractor(ctx, bundle, cfg)
            continue
        if cfg.type == "spacecraftReconfig":
            build_reconfiguration(ctx, bundle, cfg)
            continue
        _build_hold(ctx, bundle, cfg)


def _build_mean_oe_feedback(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: MeanOeFeedbackTranslation
) -> None:
    """``meanOEFeedback`` against the target vehicle, as an ideal inertial force."""
    name = bundle.config.name
    planet = ctx.config.world.central_body.upper()
    j2 = cfg.j2 if cfg.j2 is not None else getattr(orbitalMotion, f"J2_{planet}", None)
    radius = cfg.radius
    if radius is None:
        radius = getattr(orbitalMotion, f"REQ_{planet}", None)
        radius = radius * 1e3 if radius is not None else None
    if j2 is None or radius is None:
        raise BuildError(
            f"spacecraft {name!r}: meanOEFeedback has no J2 or radius for "
            f"{ctx.config.world.central_body!r}; set j2 and radius"
        )
    controller = meanOEFeedback.meanOEFeedback()
    controller.ModelTag = f"{name}_meanOEFeedback"
    controller.chiefTransInMsg.subscribeTo(
        ensure_trans_msg(ctx, ctx.bundles[cfg.target])
    )
    controller.deputyTransInMsg.subscribeTo(ensure_trans_msg(ctx, bundle))
    controller.K = (np.eye(6) * cfg.gain).reshape(-1).tolist()
    controller.targetDiffOeMean = [float(v) for v in cfg.target_difference]
    controller.oeType = 0 if cfg.elements == "classic" else 1
    controller.mu = cfg.mu if cfg.mu is not None else ctx.central_mu
    controller.req = float(radius)
    controller.J2 = float(j2)
    apply_params(controller, cfg.params, f"translation {controller.ModelTag!r}")
    ctx.add_fsw(controller)
    ctx.register_tag(controller.ModelTag, controller)
    bundle.fsw["translation"] = controller
    apply_inertial_force(ctx, bundle, controller.forceOutMsg)
    ctx.add_scenario_recorder(
        f"{name}.formation_force", controller.forceOutMsg, task=FSW_TASK
    )


def _build_hold(ctx: SimContext, bundle: SpacecraftBundle, cfg: Any) -> None:
    """Wire one hold: controller, deadband stage, authority and recorders."""
    name = bundle.config.name
    target = ctx.bundles[cfg.target]
    converter = _hill_converter(ctx, name, cfg.target)
    controller = hillFrameRelativeControl.HillFrameRelativeControl()
    controller.ModelTag = f"{name}_hillFrameRelative"
    controller.hillStateInMsg.subscribeTo(converter.hillStateOutMsg)
    controller.chiefTransInMsg.subscribeTo(ensure_trans_msg(ctx, target))
    controller.deputyVehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    controller.setMu(cfg.mu if cfg.mu is not None else ctx.central_mu)
    controller.setReferencePosition([float(v) for v in cfg.hold_H])
    controller.setReferenceVelocity([float(v) for v in cfg.hold_v_H])
    gain = np.eye(3) * float(cfg.k)
    damping = np.eye(3) * float(cfg.p)
    controller.setK([float(v) for v in gain.reshape(-1)])
    controller.setP([float(v) for v in damping.reshape(-1)])
    ctx.add_fsw(controller)
    ctx.register_tag(controller.ModelTag, controller)
    bundle.fsw["translation"] = controller

    directions = moments = thrusts = None
    floor = 0.0
    if cfg.authority == "pulses":
        directions, moments, thrusts = _set_geometry(bundle)
        floor = _declared_floor(bundle)

    estimator = bundle.fsw.get("estimator")
    if estimator is None:
        raise BuildError(
            f"spacecraft {name!r}: translation control needs navigation to hold "
            "against; declare [spacecraft.fsw.estimator]"
        )
    hold = HoldController(
        controller.forceOutMsg,
        converter.hillStateOutMsg,
        estimator.attOutMsg,
        hold_H=np.array(cfg.hold_H, dtype=float),
        period_s=cfg.period,
        dt_s=ctx.config.simulation.dt.fsw,
        inner_m=cfg.inner_m,
        outer_m=cfg.outer_m,
        max_force=cfg.max_force,
        authority=cfg.authority,
        directions=directions,
        moments=moments,
        thrusts=thrusts,
        min_floor=floor,
    )
    hold.ModelTag = f"{name}_holdController"
    ctx.add_fsw(hold)
    ctx.register_tag(hold.ModelTag, hold)

    if cfg.authority == "pulses":
        # Fire threshold is one minimum pulse as a fraction of peak, ``floor / dt``;
        # on and off levels match because hysteresis lives in the position deadband.
        threshold = floor / ctx.config.simulation.dt.fsw
        # Schmitt firing: the round stage reads a device field Basilisk does not set.
        on_times_msg = _build_firing_logic(
            ctx,
            bundle,
            ThrusterTorqueAllocation(
                firing="schmitt",
                min_fire_time=floor,
                level_on=min(1.0, max(threshold, 1e-6)),
                level_off=min(1.0, max(threshold, 1e-6)),
            ),
            hold,
        )
        _thruster_set(bundle).effector.cmdsInMsg.subscribeTo(on_times_msg)
    else:
        on_times_msg = None
        apply_inertial_force(ctx, bundle, hold.commanded_msg)

    ctx.add_scenario_recorder(
        f"{name}.hold_demand", controller.forceOutMsg, task=FSW_TASK
    )
    ctx.add_scenario_recorder(f"{name}.hold_command", hold.commanded_msg, task=FSW_TASK)
    ctx.add_scenario_recorder(f"{name}.hold_applied", hold.applied_msg, task=FSW_TASK)
    ctx.add_scenario_recorder(
        f"{name}.hold_pulses",
        on_times_msg if on_times_msg is not None else hold.pulses_msg,
        task=FSW_TASK,
    )


def _hill_converter(ctx: SimContext, member: str, target: str) -> Any:
    """Return the ``[[formations]]`` converter for ``member`` in ``target``'s frame."""
    for form in ctx.config.formations:
        chief = form.relative_to or form.members[0]
        if chief != target or member not in form.members:
            continue
        converter = ctx.modules_by_tag.get(f"{form.name}_{member}_hill")
        if converter is not None:
            return converter
    raise BuildError(
        f"spacecraft {member!r}: no [[formations]] entry records it "
        f"relative to {target!r}"
    )


def _thruster_set(bundle: SpacecraftBundle) -> Any:
    """Return the vehicle's thruster set or raise ``BuildError``."""
    if bundle.thruster is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: holding with pulses requires "
            "a thrusters effector"
        )
    return bundle.thruster


def _declared_floor(bundle: SpacecraftBundle) -> float:
    """Return the largest declared ``min_on_time``; the firing stage takes one value."""
    floors = [
        device.min_on_time
        for cfg in bundle.config.effectors
        if cfg.type == "thrusters"
        for device in cfg.thrusters
        if device.min_on_time is not None
    ]
    if not floors:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: holding with pulses needs a "
            "declared min_on_time on the set"
        )
    return max(floors)


def _set_geometry(
    bundle: SpacecraftBundle,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return the set's force directions, their body moments and peak forces."""
    devices = list(_thruster_set(bundle).factory.thrusterList.values())
    directions = np.array(
        [np.array(dev.thrDir_B, dtype=float).reshape(-1) for dev in devices]
    )
    positions = np.array(
        [np.array(dev.thrLoc_B, dtype=float).reshape(-1) for dev in devices]
    )
    return (
        directions,
        np.cross(positions, directions),
        np.array([float(dev.MaxThrust) for dev in devices]),
    )


__all__ = ["HoldController", "build_translations"]
