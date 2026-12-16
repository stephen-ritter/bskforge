#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""``[spacecraft.fsw.translation]``: holding a point in a sister's Hill frame.

The law is Basilisk's ``hillFrameRelativeControl`` and the relative state is
the one ``[[formations]]`` already records. What this module owns is the part
Basilisk does not ship: the road from the law's inertial force to the plant.

Two authorities reach the plant, and the difference is the point of naming
them. ``ideal`` writes the force into the vehicle's own ``extForceTorque``, so
the loop, the gains and the disturbance rejection are real while the
propellant is modelled rather than drawn. ``pulses`` allocates the force across
the declared thruster set -- non-negative magnitudes, rotated into the body
frame, floor-limited by each device's ``min_on_time`` -- and hands the
on-times to Basilisk's firing stage, so the set lights and the tank drains.

The two are not equally tight, and the columns say so. Under ``ideal`` a 10 m
displacement settles below 0.1 m; under ``pulses`` the same law and gains
settle near 7 m with 0.5 N devices. ``hold_applied`` is the force the gate
handed the plant, never an inference about what the hub felt: what the vehicle
did is read from the ``[[formations]]`` relative state, which is where a
formation is judged.

``forceTorqueThrForceMapping`` cannot carry the force leg: run standalone on a
set with force-capable pairs it answers a torque command and publishes
all-zero pulse forces for any force command, alone or together. Nothing else
in the installed ``fswAlgorithms`` rotates an inertial force into the body
frame the pulses live in, so the allocation is written here.

Firing commands carry force only: the attitude loop keeps the wheels, and any
torque the pulse set leaves behind lands on that loop rather than being
cancelled by the same thrusters.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import hillFrameRelativeControl

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.fsw import _build_firing_logic, ensure_trans_msg
from bskforge.errors import BuildError
from bskforge.schema.fsw import ThrusterTorqueAllocation

MAX_PULSES = 36  # Basilisk's fixed thruster-array width


def _nnls(matrix: np.ndarray, target: np.ndarray, iterations: int = 400) -> np.ndarray:
    """Least-squares solution of ``matrix @ x = target`` with ``x >= 0``.

    Multiplicative updates: every iterate is non-negative, so a set of
    unilaterally-acting thrusters cannot be commanded to pull. The gradient
    ratio is floored because a device whose column cannot help the current
    iterate would otherwise divide by zero.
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
    """Rotate an inertial vector into the body frame.

    ``MRP2C(sigma_BN)`` is the N-to-B matrix in Basilisk's convention, so the
    rotation is applied without a transpose; getting this backwards commands a
    force mirrored in the roll axis, which a translation loop then chases.
    """
    from Basilisk.utilities import RigidBodyKinematics as rbk

    return rbk.MRP2C(np.array(att_msg.read().sigma_BN, dtype=float)) @ vector_N


def _to_inertial(att_msg: Any, vector_B: np.ndarray) -> np.ndarray:
    """Rotate a body vector into the inertial frame."""
    from Basilisk.utilities import RigidBodyKinematics as rbk

    return rbk.MRP2C(np.array(att_msg.read().sigma_BN, dtype=float)).T @ vector_B


class HoldGate(sysModel.SysModel):
    """Deadband, ceiling and update period between the law and the plant.

    A formation is not flown with a continuous force: the decision is made
    every ``period`` seconds and held between them, and a vehicle inside its
    deadband is left alone. The deadband is two-valued, like the pointing one:
    one threshold makes a bird parked at the limit fire on every tick.

    Attributes:
        commanded_msg: Inertial force the gate passed to the plant.
        applied_msg: Inertial force the plant actually received.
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
        # The pulse row exists under both authorities: under ideal authority it
        # is written zero every tick, so a modelled bill cannot be mistaken for
        # a paid one.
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
        # Basilisk reports the offset of the vehicle from the chief, so the
        # distance to the hold point is the error against the declared point.
        offset = float(np.linalg.norm(error))
        if offset > self.outer_m:
            self._engaged = True
        elif offset < self.inner_m:
            self._engaged = False
        if not self._engaged:
            self._force_N = np.zeros(3)
            self._forces = np.zeros(MAX_PULSES)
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
            return  # ideal authority: the set is not wired, so nothing allocates
        force_B = _to_body(self.att_msg, force_N)
        stack = np.vstack((directions.T, moments.T))
        target = np.concatenate((force_B, np.zeros(3)))
        magnitudes = _nnls(stack, target)
        # A device cannot fire shorter than its floor, so the smallest force it
        # can hand over in one tick is ``peak * floor / dt``. A demand below
        # that is not a small pulse: it is a full one, and a full one on an
        # axis the law barely wants pushes the vehicle off hold. Those devices
        # are dropped and the force is re-split across the rest.
        quantum = thrusts * self.min_floor / self.dt_s
        keep = magnitudes >= quantum
        if not keep.any():
            # Nothing can be honoured this tick. A token demand sent to the
            # firing stage becomes a full minimum firing on every device it
            # touches, and that rectified force is far larger than what the
            # law asked for: the vehicle is pushed off the point it is trying
            # to reach. Silence is the only honest command here, and the
            # deadband decides whether the drift is worth re-arming for.
            self._forces = np.zeros(MAX_PULSES)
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
        forces = messaging.THRArrayCmdForceMsgPayload()  # ty: ignore
        forces.thrForce = [float(v) for v in self._forces]
        on_times = messaging.THRArrayOnTimeCmdMsgPayload()  # ty: ignore
        on_times.OnTimeRequest = [0.0] * MAX_PULSES
        self.commanded_msg.write(commanded, CurrentSimNanos, self.moduleID)
        self.applied_msg.write(applied, CurrentSimNanos, self.moduleID)
        self.thrForceCmdOutMsg.write(forces, CurrentSimNanos, self.moduleID)
        if self.authority == "ideal":
            self.pulses_msg.write(on_times, CurrentSimNanos, self.moduleID)


def build_translations(ctx: SimContext) -> None:
    """Build every ``[spacecraft.fsw.translation]`` law and force path.

    Runs after ``[[formations]]``, which is where the relative state the law
    reads is produced: a law built with the vehicles would subscribe to a
    converter that does not exist yet.

    Args:
        ctx: Simulation build context.
    """
    for bundle in ctx.bundles.values():
        section = bundle.config.fsw if bundle.config.fsw is not None else None
        cfg = section.translation if section is not None else None
        if cfg is None:
            continue
        _build_hold(ctx, bundle, cfg)


def _build_hold(ctx: SimContext, bundle: SpacecraftBundle, cfg: Any) -> None:
    """Wire one hold: law, gate, authority, recorders."""
    name = bundle.config.name
    target = ctx.bundles[cfg.target]
    converter = _hill_converter(ctx, name, cfg.target)
    law = hillFrameRelativeControl.HillFrameRelativeControl()
    law.ModelTag = f"{name}_hillFrameRelative"
    law.hillStateInMsg.subscribeTo(converter.hillStateOutMsg)
    law.chiefTransInMsg.subscribeTo(ensure_trans_msg(ctx, target))
    law.deputyVehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    law.setMu(cfg.mu if cfg.mu is not None else ctx.central_mu)
    law.setReferencePosition([float(v) for v in cfg.hold_H])
    law.setReferenceVelocity([float(v) for v in cfg.hold_v_H])
    gain = np.eye(3) * float(cfg.k)
    damping = np.eye(3) * float(cfg.p)
    law.setK([float(v) for v in gain.reshape(-1)])
    law.setP([float(v) for v in damping.reshape(-1)])
    ctx.add_fsw(law)
    ctx.register_tag(law.ModelTag, law)
    bundle.fsw["translation"] = law

    directions = moments = thrusts = None
    if cfg.authority == "pulses":
        directions, moments, thrusts = _set_geometry(bundle)

    estimator = bundle.fsw.get("estimator")
    if estimator is None:
        raise BuildError(
            f"spacecraft {name!r}: a translation law needs navigation to hold "
            "against; declare [spacecraft.fsw.estimator]"
        )
    gate = HoldGate(
        law.forceOutMsg,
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
        min_floor=_declared_floor(bundle) if cfg.authority == "pulses" else 0.0,
    )
    gate.ModelTag = f"{name}_holdGate"
    ctx.add_fsw(gate)
    ctx.register_tag(gate.ModelTag, gate)

    if cfg.authority == "pulses":
        floor = _declared_floor(bundle)
        # The firing threshold is the deliverable force quantum: one pulse of
        # ``floor`` seconds at peak force, spread over the tick that applies it.
        # Expressed as a fraction of peak, it is ``floor / dt``. The allocator
        # already drops anything below it; this keeps the firing stage from
        # re-lighting a device the allocation let go. Hysteresis belongs to the
        # position deadband, so on and off levels are the same.
        threshold = floor / ctx.config.simulation.dt.fsw
        # Schmitt firing, not "round": the round stage reads a device field
        # Basilisk does not provide, so the hysteresis stage is the one that fires.
        on_times_msg = _build_firing_logic(
            ctx,
            bundle,
            ThrusterTorqueAllocation(
                firing="schmitt",
                min_fire_time=floor,
                level_on=min(1.0, max(threshold, 1e-6)),
                level_off=min(1.0, max(threshold, 1e-6)),
            ),
            gate,
        )
        _thruster_set(bundle).effector.cmdsInMsg.subscribeTo(on_times_msg)
    else:
        on_times_msg = None
        bundle.ext_ft.cmdForceInertialInMsg.subscribeTo(gate.commanded_msg)

    ctx.add_scenario_recorder(f"{name}.hold_demand", law.forceOutMsg, task="fswTask")
    ctx.add_scenario_recorder(
        f"{name}.hold_command", gate.commanded_msg, task="fswTask"
    )
    ctx.add_scenario_recorder(f"{name}.hold_applied", gate.applied_msg, task="fswTask")
    ctx.add_scenario_recorder(
        f"{name}.hold_pulses",
        on_times_msg if on_times_msg is not None else gate.pulses_msg,
        task="fswTask",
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
        f"spacecraft {member!r}: no [[formations]] row holds it in "
        f"{target!r}'s Hill frame"
    )


def _thruster_set(bundle: SpacecraftBundle) -> Any:
    """The vehicle's thruster set, or a build error naming the gap."""
    if bundle.thruster is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: holding with pulses requires "
            "a thrusters effector"
        )
    return bundle.thruster


def _declared_floor(bundle: SpacecraftBundle) -> float:
    """The set's smallest firing, as declared rather than as the wheel reports.

    Basilisk's firing stage takes one floor for the set, so the strictest
    declared floor is the one that shapes every pulse.
    """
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


__all__ = ["HoldGate", "build_translations"]
