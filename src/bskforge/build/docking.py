#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Docking: the child's attitude reference and its approach to the parent's port.

Both read the two vehicles' states, or a sensor's estimate of them, and the joint
geometry of a ``[[constraints]]`` entry; the approach stops while the joint holds.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import hillFrameRelativeControl
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import orbitalMotion

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.forces import apply_inertial_force
from bskforge.build.navigation import own_state
from bskforge.errors import BuildError
from bskforge.schema.constraints import ConstraintConfig
from bskforge.schema.fsw import DockAlignGuidance, DockTranslation


def joint_named(ctx: SimContext, name: str) -> ConstraintConfig:
    """Return the ``[[constraints]]`` entry called ``name``."""
    for joint in ctx.config.constraints:
        if joint.name == name:
            return joint
    raise BuildError(f"no [[constraints]] entry named {name!r}")


def _state(msg: Any) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return position, velocity, the [BN] matrix and body rate from a state."""
    state = msg.read()
    return (
        np.asarray(state.r_BN_N, dtype=float),
        np.asarray(state.v_BN_N, dtype=float),
        rbk.MRP2C(np.asarray(state.sigma_BN, dtype=float)),
        np.asarray(state.omega_BN_B, dtype=float),
    )


class ParentAttitude:
    """The parent's attitude and body rate, true or as a sensor has them.

    With the messages connected, the last usable estimate turns on at its own rate,
    and the planned attitude stands in before the first.

    Attributes:
        attInMsg: The sensor's estimate of the parent's attitude and body rate.
        statusInMsg: On while that estimate is fit to use.
    """

    def __init__(self, parent_msg: Any, child_msg: Any) -> None:
        """Read the parent's state, or a sensor and the child's own state."""
        self.parent_msg = parent_msg
        self.child_msg = child_msg
        self.attInMsg = messaging.NavAttMsgReader()
        self.statusInMsg = messaging.DeviceStatusMsgReader()
        self.dcm_ph = np.eye(3)
        self._held: tuple[float, np.ndarray, np.ndarray] | None = None

    def follow(self, sensor: Any, planned_sigma_PH: list[float]) -> None:
        """Take the attitude from ``sensor``, and the planned one until it has it."""
        self.attInMsg.subscribeTo(sensor.attOutMsg)
        self.statusInMsg.subscribeTo(sensor.attStatusOutMsg)
        self.dcm_ph = rbk.MRP2C(np.asarray(planned_sigma_PH, dtype=float))

    @property
    def usable(self) -> bool:
        """Whether the attitude is the true one or a usable estimate."""
        return not self.statusInMsg.isLinked() or bool(self.statusInMsg().deviceStatus)

    def at(self, seconds: float) -> tuple[np.ndarray, np.ndarray]:
        """Return the parent's [BN] and body rate [rad/s] at ``seconds``."""
        if not self.statusInMsg.isLinked():
            _, _, dcm_b1n, omega_b1 = _state(self.parent_msg)
            return dcm_b1n, omega_b1
        if self.usable:
            seen = self.attInMsg()
            self._held = (
                float(seen.timeTag),
                rbk.MRP2C(np.asarray(seen.sigma_BN, dtype=float)),
                np.asarray(seen.omega_BN_B, dtype=float),
            )
        if self._held is None:
            return self._planned()
        since, dcm_b1n, omega_b1 = self._held
        turn = omega_b1 * (seconds - since)
        if float(np.linalg.norm(turn)) < 1e-12:
            return dcm_b1n, omega_b1
        return rbk.PRV2C(turn) @ dcm_b1n, omega_b1

    def _planned(self) -> tuple[np.ndarray, np.ndarray]:
        """The planned attitude, in the Hill frame of the child's own orbit."""
        r, v, _, _ = _state(self.child_msg)
        momentum = np.cross(r, v)
        radial = r / np.linalg.norm(r)
        normal = momentum / np.linalg.norm(momentum)
        dcm_hn = np.array([radial, np.cross(normal, radial), normal])
        rate = float(np.linalg.norm(momentum)) / float(r @ r)
        return self.dcm_ph @ dcm_hn, self.dcm_ph @ np.array([0.0, 0.0, rate])


class DockAlignment(sysModel.SysModel):
    """Publish the docked attitude: the parent's, turned by the held one."""

    def __init__(self, parent: ParentAttitude, joint: ConstraintConfig) -> None:
        """Read the parent's attitude; hold ``joint``'s relative attitude."""
        super().__init__()
        self.parent = parent
        self.joint = joint.name
        self.dcm_b2b1 = rbk.MRP2C(np.asarray(joint.sigma_child_parent, dtype=float))
        self.attRefOutMsg = messaging.AttRefMsg()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Write the first reference."""
        self.UpdateState(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Write the docked attitude and the parent's rate."""
        dcm_b1n, omega_b1 = self.parent.at(CurrentSimNanos * 1e-9)
        payload = messaging.AttRefMsgPayload()
        payload.sigma_RN = [float(c) for c in rbk.C2MRP(self.dcm_b2b1 @ dcm_b1n)]
        payload.omega_RN_N = [float(c) for c in dcm_b1n.T @ omega_b1]
        payload.domega_RN_N = [0.0, 0.0, 0.0]
        self.attRefOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def guide_dock_align(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    guid: DockAlignGuidance,
    nav_msg: Any,
    prefix: str,
    handles: dict[str, Any],
) -> tuple[Any, Any, str]:
    """Build the ``dockAlign`` guidance module."""
    joint = joint_named(ctx, guid.constraint)
    states = [ctx.bundles[joint.parent].sc.scStateOutMsg, own_state(bundle)]
    ref = DockAlignment(ParentAttitude(*states), joint)
    ref.ModelTag = f"{prefix}_dockAlign"
    return ref, ref.attRefOutMsg, "ref"


def port_geometry(
    joint: ConstraintConfig, cfg: DockTranslation
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return the parent's port, the child's, the held [B2B1] and the way out."""
    p1 = np.asarray(joint.parent_point_B, dtype=float) + np.asarray(
        joint.offset_B, dtype=float
    )
    axis = np.asarray(
        cfg.approach_axis_B
        if cfg.approach_axis_B is not None
        else joint.parent_point_B,
        dtype=float,
    )
    norm = float(np.linalg.norm(axis))
    if norm == 0.0:
        raise BuildError(
            f"dock on constraint {joint.name!r}: set approach_axis_B; the parent "
            "port is at the body origin, so it gives no direction"
        )
    return (
        p1,
        np.asarray(joint.child_point_B, dtype=float),
        rbk.MRP2C(np.asarray(joint.sigma_child_parent, dtype=float)),
        axis / norm,
    )


class DockApproach(sysModel.SysModel):
    """Move the Hill-frame reference from the standoff to the port.

    Runs before ``hillFrameRelativeControl``; the controller's force passes
    to the dynamics while the joint is open. Armed, the reference closes on
    the port from the standoff, or from nearer when re-armed nearer; disarmed,
    it holds at the standoff, so a released vehicle backs out and waits.

    Attributes:
        forceOutMsg: Inertial force passed to the dynamics.
        standoff: Distance of the reference port from the parent's port [m].
    """

    def __init__(
        self,
        controller: Any,
        switch: Any,
        parent_msg: Any,
        child_msg: Any,
        joint: ConstraintConfig,
        cfg: DockTranslation,
    ) -> None:
        """Hold the controller, the joint's switch and the approach settings."""
        super().__init__()
        self.controller = controller
        self.switch = switch
        self.parent_msg = parent_msg
        self.child_msg = child_msg
        self.cfg = cfg
        self.p1, self.p2, self.dcm_b2b1, self.axis_b1 = port_geometry(joint, cfg)
        self.forceOutMsg = messaging.CmdForceInertialMsg()
        self.standoff = cfg.standoff_m
        self._start_s: float | None = None
        self._from_m = cfg.standoff_m

    def Reset(self, CurrentSimNanos: int) -> None:
        """Start with no force."""
        self._write(np.zeros(3), CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Set the controller's reference for this step."""
        time_s = CurrentSimNanos * 1e-9
        if self.switch.docked:
            self._start_s = None
            return
        closing = 0.0
        standoff = self.cfg.standoff_m
        if not self.switch.armed:
            self._start_s = None
        else:
            if self._start_s is None:
                self._start_s = max(self.cfg.approach_at_s, time_s)
                distance = self.switch.measures.get("distance_m", standoff)
                self._from_m = min(standoff, distance)
            standoff = self._from_m
            if time_s >= self._start_s:
                standoff = max(
                    0.0, standoff - self.cfg.closing_speed * (time_s - self._start_s)
                )
                closing = self.cfg.closing_speed if standoff > 0.0 else 0.0
        self.standoff = standoff
        r1, v1, dcm_b1n, omega_b1 = _state(self.parent_msg)
        dcm_nb1 = dcm_b1n.T
        dcm_nb2 = dcm_nb1 @ self.dcm_b2b1.T
        axis_n = dcm_nb1 @ self.axis_b1
        port = r1 + dcm_nb1 @ self.p1 + axis_n * standoff
        r2 = port - dcm_nb2 @ self.p2
        v2 = v1 + np.cross(dcm_nb1 @ omega_b1, r2 - r1) - axis_n * closing
        rho, rho_dot = orbitalMotion.rv2hill(r1, v1, r2, v2)
        self.controller.setReferencePosition([float(c) for c in rho])
        self.controller.setReferenceVelocity([float(c) for c in rho_dot])

    def gate(self, CurrentSimNanos: int) -> None:
        """Pass the controller's force while the joint is open, zero otherwise."""
        force = np.zeros(3)
        if not self.switch.docked:
            force = np.asarray(
                self.controller.forceOutMsg.read().forceRequestInertial, dtype=float
            )
            limit = self.cfg.max_force
            magnitude = float(np.linalg.norm(force))
            if limit is not None and magnitude > limit:
                force *= limit / magnitude
        self._write(force, CurrentSimNanos)

    def _write(self, force: np.ndarray, CurrentSimNanos: int) -> None:
        payload = messaging.CmdForceInertialMsgPayload()
        payload.forceRequestInertial = [float(c) for c in force]
        self.forceOutMsg.write(payload, CurrentSimNanos, self.moduleID)


class _Gate(sysModel.SysModel):
    """Run :meth:`DockApproach.gate` after the controller."""

    def __init__(self, approach: DockApproach) -> None:
        super().__init__()
        self.approach = approach

    def Reset(self, CurrentSimNanos: int) -> None:
        """No state to reset."""

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Forward this step's force."""
        self.approach.gate(CurrentSimNanos)


def build_dock(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: DockTranslation, hill_msg: Any
) -> None:
    """Wire the approach: reference, ``hillFrameRelativeControl`` and gate."""
    name = bundle.config.name
    joint = joint_named(ctx, cfg.constraint)
    parent = ctx.bundles[joint.parent]
    controller = hillFrameRelativeControl.HillFrameRelativeControl()
    controller.ModelTag = f"{name}_dockControl"
    controller.hillStateInMsg.subscribeTo(hill_msg)
    from bskforge.build.fsw import ensure_trans_msg

    controller.chiefTransInMsg.subscribeTo(ensure_trans_msg(ctx, parent))
    controller.deputyVehicleConfigInMsg.subscribeTo(bundle.veh_config_msg)
    controller.setMu(cfg.mu if cfg.mu is not None else ctx.central_mu)
    controller.setK([float(c) for c in (np.eye(3) * cfg.k).reshape(-1)])
    controller.setP([float(c) for c in (np.eye(3) * cfg.p).reshape(-1)])
    approach = DockApproach(
        controller,
        ctx.modules_by_tag[f"{joint.name}_switch"],
        parent.sc.scStateOutMsg,
        bundle.sc.scStateOutMsg,
        joint,
        cfg,
    )
    approach.ModelTag = f"{name}_dockApproach"
    gate = _Gate(approach)
    gate.ModelTag = f"{name}_dockGate"
    ctx.add_fsw(approach, priority=-10)
    ctx.add_fsw(controller, priority=-11)
    ctx.add_fsw(gate, priority=-12)
    for module in (approach, controller, gate):
        ctx.register_tag(module.ModelTag, module)
    bundle.held.append(gate)
    bundle.fsw["translation"] = controller
    apply_inertial_force(ctx, bundle, approach.forceOutMsg)
    ctx.add_scenario_recorder(f"{name}.dock_force", approach.forceOutMsg, task=FSW_TASK)
