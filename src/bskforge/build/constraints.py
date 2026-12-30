#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Constraint build phase: joints between spacecraft and the child's placement."""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import constraintDynamicEffector, svIntegrators
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.context import SimContext
from bskforge.build.registry import apply_params
from bskforge.schema.constraints import ConstraintConfig


def build_constraints(ctx: SimContext) -> None:
    """Join each constrained pair, place each child and sync their integration."""
    joints = ctx.config.constraints
    if not joints:
        return
    order = [sc.name for sc in ctx.config.spacecraft]
    for joint in sorted(joints, key=lambda j: order.index(j.child)):
        _place_child(ctx, joint)
        _build_joint(ctx, joint)
    for group in _groups(joints, order):
        _integrate_together(ctx, group, joints)


def _column(value: Any) -> np.ndarray:
    """Return a Basilisk ``[[x], [y], [z]]`` vector as a flat array."""
    return np.asarray(value, dtype=float).reshape(3)


def _place_child(ctx: SimContext, joint: ConstraintConfig) -> None:
    """Set the child's initial state so the joint starts closed."""
    if not joint.docked:
        return
    parent = ctx.bundles[joint.parent].sc.hub
    child = ctx.bundles[joint.child].sc.hub
    dcm_b1n = rbk.MRP2C(_column(parent.sigma_BNInit))
    dcm_b2b1 = rbk.MRP2C(np.asarray(joint.sigma_child_parent, dtype=float))
    dcm_b2n = dcm_b2b1 @ dcm_b1n
    r_c1 = _column(parent.r_CN_NInit)
    r_b1 = r_c1 - dcm_b1n.T @ _column(parent.r_BcB_B)
    point = r_b1 + dcm_b1n.T @ (
        np.asarray(joint.parent_point_B) + np.asarray(joint.offset_B)
    )
    r_b2 = point - dcm_b2n.T @ np.asarray(joint.child_point_B)
    r_c2 = r_b2 + dcm_b2n.T @ _column(child.r_BcB_B)
    omega_b1 = _column(parent.omega_BN_BInit)
    v_c2 = _column(parent.v_CN_NInit) + np.cross(dcm_b1n.T @ omega_b1, r_c2 - r_c1)
    child.r_CN_NInit = [[float(c)] for c in r_c2]
    child.v_CN_NInit = [[float(c)] for c in v_c2]
    child.sigma_BNInit = [[float(c)] for c in rbk.C2MRP(dcm_b2n)]
    child.omega_BN_BInit = [[float(c)] for c in dcm_b2b1 @ omega_b1]


def _build_joint(ctx: SimContext, joint: ConstraintConfig) -> None:
    """Create the constraint effector on both vehicles, parent first."""
    effector = constraintDynamicEffector.ConstraintDynamicEffector()
    effector.ModelTag = joint.name
    effector.setR_P1B1_B1(list(joint.parent_point_B))
    effector.setR_P2B2_B2(list(joint.child_point_B))
    effector.setR_P2P1_B1Init(list(joint.offset_B))
    effector.setSigma_B2B1Init(list(joint.sigma_child_parent))
    effector.setAlpha(joint.alpha)
    effector.setBeta(joint.beta)
    apply_params(effector, joint.params, f"constraint {joint.name!r}")
    ctx.bundles[joint.parent].sc.addDynamicEffector(effector)
    ctx.bundles[joint.child].sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(joint.name, effector)
    switch = JointSwitch(
        effector,
        joint,
        ctx.bundles[joint.parent].sc.scStateOutMsg,
        ctx.bundles[joint.child].sc.scStateOutMsg,
    )
    switch.ModelTag = f"{joint.name}_switch"
    effector.effectorStatusInMsg.subscribeTo(switch.statusOutMsg)
    ctx.add_dyn(switch, priority=100)
    ctx.register_tag(switch.ModelTag, switch)
    peak = JointPeak(switch)
    peak.ModelTag = f"{joint.name}_peak"
    # The effector publishes its load first: equal priorities run in this order.
    ctx.add_dyn(peak)
    ctx.add_scenario_recorder(f"{joint.name}.status", switch.statusOutMsg)
    ctx.add_scenario_recorder(f"{joint.name}.load", switch.loadOutMsg)
    ctx.add_scenario_recorder(f"{joint.name}.peak_load", switch.peakLoadOutMsg)
    ctx.bundles[joint.parent].held.extend([effector, switch, peak])


#: Force on the child, and torque on the parent and on the child.
LOAD_FIELDS = ("Fc_N", "L1_B1", "L2_B2")


class JointSwitch(sysModel.SysModel):
    """Open and close a joint: release at a time or on command, close on capture.

    The effector reads ``statusOutMsg`` and applies no load while it is ``0``.

    Attributes:
        statusInMsg: ``0`` releases the joint and disarms capture; ``1`` arms
            capture. Each acts when the value changes.
        statusOutMsg: ``1`` while the joint holds, ``0`` while it is open.
        loadOutMsg: The effector's force and torques at the end of each step.
        peakLoadOutMsg: The greatest of each since the joint last closed.
        docked: Whether the joint holds.
        armed: Whether an open joint closes on capture.
        jammed: Set to keep an armed joint from closing, as failed latches do.
        measures: Port distance [m], attitude error [deg], port speed [m/s] and
            relative rate [deg/s] at the last step.
        events: ``(time [s], "capture" | "release")`` in order.
    """

    def __init__(
        self, effector: Any, joint: ConstraintConfig, parent_msg: Any, child_msg: Any
    ) -> None:
        """Watch the two vehicles' states."""
        super().__init__()
        self.effector = effector
        self.joint = joint
        self.parent_msg = parent_msg
        self.child_msg = child_msg
        self.release_at_ns = (
            None if joint.release_at_s is None else int(joint.release_at_s * 1e9)
        )
        self.statusInMsg = messaging.DeviceStatusMsgReader()
        self.statusOutMsg = messaging.DeviceStatusMsg()
        self.loadOutMsg = effector.constraintElements
        self.peakLoadOutMsg = messaging.ConstDynEffectorMsg()
        self._peak: dict[str, list[float]] = {}
        self.docked = joint.docked
        self.armed = joint.capture is not None
        self.jammed = False
        self.measures: dict[str, float] = {}
        self.events: list[tuple[float, str]] = []
        self._last_status: int | None = None
        self._p1 = np.asarray(joint.parent_point_B, dtype=float) + np.asarray(
            joint.offset_B, dtype=float
        )
        self._p2 = np.asarray(joint.child_point_B, dtype=float)
        self._dcm_b2b1 = rbk.MRP2C(np.asarray(joint.sigma_child_parent, dtype=float))

    def Reset(self, CurrentSimNanos: int) -> None:
        """Publish the starting state."""
        self._peak = {name: [0.0, 0.0, 0.0] for name in LOAD_FIELDS}
        self._write_peak(CurrentSimNanos)
        self._write(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Apply commands and the release time, then check capture."""
        time_s = CurrentSimNanos * 1e-9
        self._read_command(time_s)
        due = self.release_at_ns is not None and CurrentSimNanos >= self.release_at_ns
        if due:
            self.release_at_ns = None
            self._release(time_s)
        captured = False
        if CurrentSimNanos > 0:
            self.measures = self._measure()
            if not self.docked and self.armed and not self.jammed and self._captured():
                self.docked = captured = True
                self.events.append((time_s, "capture"))
        self._write(CurrentSimNanos)
        if captured:
            self._peak = self._closing_load(time_s)
            self._write_peak(CurrentSimNanos)

    def _closing_load(self, time_s: float) -> dict[str, list[float]]:
        """Load on the two vehicles as the joint closes, before they move under it."""
        # Each call evaluates one vehicle's side and hands the turn to the other.
        self.effector.computeForceTorque(time_s, 0.0)
        torque_parent = _column(self.effector.torqueExternalPntB_B)
        self.effector.computeForceTorque(time_s, 0.0)
        return {
            "Fc_N": _column(self.effector.forceExternal_N).tolist(),
            "L1_B1": torque_parent.tolist(),
            "L2_B2": _column(self.effector.torqueExternalPntB_B).tolist(),
        }

    def track_peak(self, CurrentSimNanos: int) -> None:
        """Keep each load that exceeds the greatest since the joint closed."""
        if not self.docked:
            return
        load = self.loadOutMsg.read()
        for name, held in self._peak.items():
            value = list(getattr(load, name))
            if np.dot(value, value) > np.dot(held, held):
                self._peak[name] = value
        self._write_peak(CurrentSimNanos)

    def _write_peak(self, CurrentSimNanos: int) -> None:
        payload = messaging.ConstDynEffectorMsgPayload(**self._peak)
        self.peakLoadOutMsg.write(payload, CurrentSimNanos, self.moduleID)

    def _read_command(self, time_s: float) -> None:
        if not (self.statusInMsg.isLinked() and self.statusInMsg.isWritten()):
            return
        status = int(self.statusInMsg().deviceStatus)
        if status == self._last_status:
            return
        self._last_status = status
        if status == 0:
            self._release(time_s)
        elif self.joint.capture is not None:
            self.armed = True

    def _release(self, time_s: float) -> None:
        self.armed = False
        if self.docked:
            self.docked = False
            self.events.append((time_s, "release"))

    def _measure(self) -> dict[str, float]:
        """Port distance, attitude error, port speed and rate against the hold."""
        parent = self.parent_msg.read()
        child = self.child_msg.read()
        dcm_b1n = rbk.MRP2C(np.asarray(parent.sigma_BN, dtype=float))
        dcm_b2n = rbk.MRP2C(np.asarray(child.sigma_BN, dtype=float))
        w1_n = dcm_b1n.T @ np.asarray(parent.omega_BN_B, dtype=float)
        w2_n = dcm_b2n.T @ np.asarray(child.omega_BN_B, dtype=float)
        arm1 = dcm_b1n.T @ self._p1
        arm2 = dcm_b2n.T @ self._p2
        gap = (np.asarray(child.r_BN_N) + arm2) - (np.asarray(parent.r_BN_N) + arm1)
        speed = (np.asarray(child.v_BN_N) + np.cross(w2_n, arm2)) - (
            np.asarray(parent.v_BN_N) + np.cross(w1_n, arm1)
        )
        error = dcm_b2n @ (self._dcm_b2b1 @ dcm_b1n).T
        cos_angle = np.clip((np.trace(error) - 1.0) / 2.0, -1.0, 1.0)
        return {
            "distance_m": float(np.linalg.norm(gap)),
            "angle_deg": float(np.degrees(np.arccos(cos_angle))),
            "speed_mps": float(np.linalg.norm(speed)),
            "rate_degps": float(np.degrees(np.linalg.norm(w2_n - w1_n))),
        }

    def _captured(self) -> bool:
        capture = self.joint.capture
        assert capture is not None  # armed only with a capture section
        limits = capture.model_dump()
        return all(self.measures[key] <= limits[key] for key in limits)

    def _write(self, CurrentSimNanos: int) -> None:
        payload = messaging.DeviceStatusMsgPayload()
        payload.deviceStatus = int(self.docked)
        self.statusOutMsg.write(payload, CurrentSimNanos, self.moduleID)
        # The effector updates after the vehicles integrate, a step too late.
        self.effector.readInputMessage()


class JointPeak(sysModel.SysModel):
    """Update a switch's ``peakLoadOutMsg`` once the effector has published its load."""

    def __init__(self, switch: JointSwitch) -> None:
        """Track the load of ``switch``'s joint."""
        super().__init__()
        self.switch = switch

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Take the step's load into the peak."""
        self.switch.track_peak(CurrentSimNanos)


def _groups(joints: list[ConstraintConfig], order: list[str]) -> list[list[str]]:
    """Return the sets of vehicles joined directly or through others, in order."""
    group_of = {name: {name} for name in order}
    for joint in joints:
        merged = group_of[joint.parent] | group_of[joint.child]
        for name in merged:
            group_of[name] = merged
    seen: list[set[str]] = []
    for name in order:
        group = group_of[name]
        if len(group) > 1 and group not in seen:
            seen.append(group)
    return [sorted(group, key=order.index) for group in seen]


def _integrate_together(
    ctx: SimContext, group: list[str], joints: list[ConstraintConfig]
) -> None:
    """Integrate a joined group by one RKF45 integrator on its first vehicle."""
    lead = ctx.bundles[group[0]]
    integrator = svIntegrators.svIntegratorRKF45(lead.sc)
    members = [j for j in joints if j.parent in group]
    abs_tol = [j.abs_tol for j in members if j.abs_tol is not None]
    rel_tol = [j.rel_tol for j in members if j.rel_tol is not None]
    if abs_tol:
        integrator.setAbsoluteTolerance(min(abs_tol))
    if rel_tol:
        integrator.setRelativeTolerance(min(rel_tol))
    lead.sc.setIntegrator(integrator)
    for name in group[1:]:
        lead.sc.syncDynamicsIntegration(ctx.bundles[name].sc)
    lead.held.append(integrator)
