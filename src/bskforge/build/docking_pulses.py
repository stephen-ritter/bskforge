#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""The dock approach on thrusters: a pulse, a coast on the orbit, the next pulse.

Each pulse is the velocity change that brings the chaser to its next aim point
in the time given, from the Clohessy-Wiltshire equations of the parent's orbit.
Nothing pushes between pulses, so the path is the one the orbit gives.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.utilities import orbitalMotion

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.docking import (
    DockAlignment,
    ParentAttitude,
    _state,
    joint_named,
    port_geometry,
)
from bskforge.build.navigation import NavigatedState, orbit_from, own_state
from bskforge.errors import BuildError
from bskforge.schema.constraints import ConstraintConfig
from bskforge.schema.fsw import DockTranslation

MAX_THRUSTERS = 36  # Basilisk's fixed thruster-array width
#: Longest single coast, as a share of the orbit; the equations are singular at half.
MAX_COAST = 0.3
#: How far past the port the approach goes on before it backs out [m].
PASSED_M = 0.15
#: Firing periods a pulse at the standoff takes to bring the chaser back.
RETURN_PERIODS = 3


def coast_matrices(rate: float, t: float) -> tuple[np.ndarray, np.ndarray]:
    """Return the Clohessy-Wiltshire maps of position and velocity to position at ``t``.

    ``rate`` is the parent's orbit rate [rad/s]; axes are radial, along-track
    and cross-track.
    """
    s, c = np.sin(rate * t), np.cos(rate * t)
    from_position = np.array([[4 - 3 * c, 0, 0], [6 * (s - rate * t), 1, 0], [0, 0, c]])
    from_velocity = (
        np.array(
            [
                [s, 2 * (1 - c), 0],
                [2 * (c - 1), 4 * s - 3 * rate * t, 0],
                [0, 0, s],
            ]
        )
        / rate
    )
    return from_position, from_velocity


def on_times(
    wrenches: np.ndarray, impulse: np.ndarray, floors: np.ndarray
) -> np.ndarray:
    """Return each thruster's on-time for a force and moment impulse.

    Least squares over on-times that are zero or at least the thruster's floor.

    Args:
        wrenches: One column of force and moment per thruster [N, N*m].
        impulse: Wanted force and moment impulse [N*s, N*m*s].
        floors: Smallest firing of each thruster [s].
    """
    free = np.zeros(wrenches.shape[1], dtype=bool)
    times = np.zeros(wrenches.shape[1])
    slack = 1e-9 * max(float(np.abs(wrenches.T @ impulse).max()), 1e-12)
    # Lawson and Hanson's active set: add the most useful thruster, drop any driven
    # negative on the way to the least-squares split of those in use.
    for _ in range(3 * len(times)):
        gain = wrenches.T @ (impulse - wrenches @ times)
        gain[free] = -np.inf
        if gain.max() <= slack:
            break
        free[int(np.argmax(gain))] = True
        while True:
            split = np.zeros_like(times)
            split[free] = np.linalg.lstsq(wrenches[:, free], impulse, rcond=None)[0]
            below = free & (split <= 0.0)
            if not below.any():
                break
            step = np.min(times[below] / (times[below] - split[below]))
            times = times + step * (split - times)
            free &= times > 1e-12
        times = split
    return np.where(times >= floors, times, 0.0)


class DockPulses(sysModel.SysModel):
    """Fly the chaser to its standoff, hold it there and take it to the port.

    With ``relInMsg`` and ``relStatusInMsg`` connected it steers on that estimate in
    place of the vehicles' true states. A chaser that reads its own navigation then
    works the parent's orbit out from that and the estimate.

    Attributes:
        relInMsg: The chaser in the parent's Hill frame, as a sensor has it; all zero
            while it has none.
        relStatusInMsg: On while that estimate is fit to steer on.
        parent: Where the parent points, true or as a sensor has it.
        onTimeOutMsg: On-time per thruster, written when it changes.
        phase: ``"transfer"``, ``"hold"`` or ``"close"``.
        stuck_off: Indices of thrusters that fire nothing whatever is commanded.
        stuck_on: Indices of thrusters that fire every step.
    """

    def __init__(
        self,
        switch: Any,
        parent_msg: Any,
        child_msg: Any,
        mass_msg: Any,
        joint: ConstraintConfig,
        cfg: DockTranslation,
        step_s: float,
        wrenches: np.ndarray,
        floors: np.ndarray,
    ) -> None:
        """Hold the joint's switch, the vehicles' states and the thruster set."""
        super().__init__()
        self.switch = switch
        self.parent_msg = parent_msg
        self.child_msg = child_msg
        self.parent = ParentAttitude(parent_msg, child_msg)
        self.mass_msg = mass_msg
        self.cfg = cfg
        self.step_s = step_s
        self.wrenches = wrenches
        self.floors = floors
        self.relInMsg = messaging.HillRelStateMsgReader()
        self.relStatusInMsg = messaging.DeviceStatusMsgReader()
        self.p1, self.p2, self.dcm_b2b1, self.axis_b1 = port_geometry(joint, cfg)
        self.onTimeOutMsg = messaging.THRArrayOnTimeCmdMsg()
        self.stuck_off: set[int] = set()
        self.stuck_on: set[int] = set()
        self._forget()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Start with every thruster off."""
        self._forget()
        self._fire(np.zeros(len(self.floors)), CurrentSimNanos)

    def _forget(self) -> None:
        self.phase = "transfer"
        self._arrive_s: float | None = None
        self._close_from = (0.0, 0.0)
        self._next_s = 0.0
        self._firing = False
        self._quiet_s = 0.0
        self._written_ns = -1
        self._ordered = np.zeros(len(self.floors))
        self._ordered_ns = 0

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Decide on a pulse when one is due, then keep a stuck thruster firing."""
        self._steer(CurrentSimNanos)
        if self.stuck_on and self._written_ns != CurrentSimNanos:
            left = self._ordered - (CurrentSimNanos - self._ordered_ns) * 1e-9
            self._write(np.clip(left, 0.0, None), CurrentSimNanos)

    def _steer(self, CurrentSimNanos: int) -> None:
        """Decide on a pulse when one is due; between them, leave the set alone."""
        now = CurrentSimNanos * 1e-9
        if self.switch.docked:
            if self._firing:
                self._fire(np.zeros(len(self.floors)), CurrentSimNanos)
            self._forget()
            return
        if not self._look(now):
            self.phase, self._arrive_s = "transfer", None
            return
        if self.phase == "transfer" and self._arrive_s is None and not self._sees():
            # Nothing to steer on yet, or not well enough.
            return
        self._change_phase(now)
        if self._firing and now + 1e-6 >= self._quiet_s:
            self._fire(np.zeros(len(self.floors)), CurrentSimNanos)
        # The set ignores a second command written at the same time.
        if now + 1e-6 < self._next_s or self._written_ns == CurrentSimNanos:
            return
        dv = self._wanted_dv(now)
        self._next_s = now + self.cfg.period
        if self._arrive_s is not None and self._arrive_s > now:
            self._next_s = min(self._next_s, self._arrive_s)
        if dv is not None:
            self._pulse(dv, CurrentSimNanos)

    def _sees(self) -> bool:
        """Whether there is an estimate fit to steer on."""
        if not self.relStatusInMsg.isLinked():
            return True
        return bool(self.relStatusInMsg().deviceStatus)

    def _look(self, now: float) -> bool:
        """Read both vehicles, in the parent's Hill frame; false with no estimate."""
        self._dcm_b1n, omega_b1 = self.parent.at(now)
        r2, v2, self._dcm_b2n, _ = _state(self.child_msg)
        if self.relInMsg.isLinked():
            estimate = self.relInMsg()
            self._rho = np.array(estimate.r_DC_H)
            self._rho_dot = np.array(estimate.v_DC_H)
            if not self._rho.any():
                return False
        if self.relInMsg.isLinked() and isinstance(self.child_msg, NavigatedState):
            r1, v1 = orbit_from(r2, v2, self._rho, self._rho_dot)
        else:
            r1, v1, _, _ = _state(self.parent_msg)
        if not self.relInMsg.isLinked():
            rho, rho_dot = orbitalMotion.rv2hill(r1, v1, r2, v2)
            self._rho, self._rho_dot = np.ravel(rho), np.ravel(rho_dot)
        radius = float(np.linalg.norm(r1))
        momentum = np.cross(r1, v1)
        self._rate = float(np.linalg.norm(momentum)) / radius**2
        radial, normal = r1 / radius, momentum / np.linalg.norm(momentum)
        self._dcm_hn = np.array([radial, np.cross(normal, radial), normal])
        # The parent's rate as the Hill frame sees it, which carries its port round.
        self._turn_h = self._dcm_hn @ (self._dcm_b1n.T @ omega_b1) - np.array(
            [0.0, 0.0, self._rate]
        )
        return True

    def _place(self, out_m: float, ahead_s: float) -> np.ndarray:
        """The chaser's place in the docked attitude, ``out_m`` out, ``ahead_s`` on."""
        in_b1 = self.p1 + self.axis_b1 * out_m - self.dcm_b2b1.T @ self.p2
        in_h = self._dcm_hn @ (self._dcm_b1n.T @ in_b1)
        angle = float(np.linalg.norm(self._turn_h)) * ahead_s
        if angle < 1e-12:
            return in_h
        axis = self._turn_h / np.linalg.norm(self._turn_h)
        return (
            in_h * np.cos(angle)
            + np.cross(axis, in_h) * np.sin(angle)
            + axis * float(axis @ in_h) * (1.0 - np.cos(angle))
        )

    def _out(self) -> tuple[float, float]:
        """The chaser's distance out along the approach axis, and off it [m]."""
        off = self._rho - self._place(0.0, 0.0)
        axis = self._dcm_hn @ (self._dcm_b1n.T @ self.axis_b1)
        along = float(off @ axis)
        return along, float(np.linalg.norm(off - along * axis))

    def _change_phase(self, now: float) -> None:
        """Move between the flight to the standoff, the hold and the final approach."""
        cfg = self.cfg
        out, aside = self._out()
        if self.phase == "close" and (
            not self._sees()
            or not self.parent.usable
            or not self.switch.armed
            or out < -PASSED_M
            or aside > max(cfg.hold_m, out)
        ):
            self.phase, self._arrive_s, self._next_s = "transfer", None, now
        sees = self._sees() and self.parent.usable
        ready = sees and self.switch.armed and now >= cfg.approach_at_s
        lined_up = aside <= cfg.hold_m and 0.0 < out <= cfg.standoff_m
        if self.phase == "transfer" and self._arrive_s is None and ready and lined_up:
            self.phase, self._next_s = "close", now
            self._close_from = (now, out)
        if self.phase == "transfer":
            gap = float(np.linalg.norm(self._rho - self._place(cfg.standoff_m, 0.0)))
            if self._arrive_s is None:
                longest = MAX_COAST * 2.0 * np.pi / self._rate
                coast = max(gap / cfg.transfer_speed, cfg.period)
                self._arrive_s = now + min(coast, longest)
                self._next_s = now
            # The stop burn is centred on the arrival.
            lead = 0.5 * float(np.linalg.norm(self._rho_dot)) / self._acceleration()
            if now + lead + 0.5 * self.step_s >= self._arrive_s:
                self.phase, self._arrive_s, self._next_s = "hold", None, now
        if self.phase == "hold":
            gap = float(np.linalg.norm(self._rho - self._place(cfg.standoff_m, 0.0)))
            slow = float(np.linalg.norm(self._rho_dot)) < cfg.closing_speed
            if gap > 10.0 * cfg.hold_m:
                self.phase, self._arrive_s, self._next_s = "transfer", None, now
            elif ready and slow and gap <= 2.0 * cfg.hold_m:
                self.phase, self._next_s = "close", now
                self._close_from = (now, out)

    def _acceleration(self) -> float:
        """The least the set gives along a body axis, on the vehicle's mass [m/s^2]."""
        forces = self.wrenches[:3]
        push = min(
            float(np.clip(side * forces[k], 0.0, None).sum())
            for k in range(3)
            for side in (1.0, -1.0)
        )
        return push / float(self.mass_msg.read().massSC)

    def _wanted_dv(self, now: float) -> np.ndarray | None:
        """The velocity change for the next aim point, or None if the coast will do."""
        cfg = self.cfg
        ahead = RETURN_PERIODS * cfg.period
        out, allowed = cfg.standoff_m, cfg.hold_m
        if self.phase == "transfer" and self._arrive_s is not None:
            ahead = max(self._arrive_s - now, self.step_s)
        elif self.phase == "close":
            since, start = self._close_from
            left = start - cfg.closing_speed * (now - since)
            if left < cfg.closing_speed * cfg.period:
                # The last stretch to the port is flown with the thrusters quiet.
                return None
            ahead = cfg.period
            out, allowed = left - cfg.closing_speed * cfg.period, 0.0
        from_position, from_velocity = coast_matrices(self._rate, ahead)
        carried = from_position @ self._rho
        miss = self._place(out, ahead) - carried - from_velocity @ self._rho_dot
        if float(np.linalg.norm(miss)) <= allowed:
            return None
        return np.linalg.solve(from_velocity, miss)

    def _pulse(self, dv_h: np.ndarray, CurrentSimNanos: int) -> None:
        """Fire ``dv_h`` (Hill frame) with no net moment, up to one period long."""
        dv_b = self._dcm_b2n @ (self._dcm_hn.T @ dv_h)
        impulse = float(self.mass_msg.read().massSC) * dv_b
        times = on_times(
            self.wrenches, np.concatenate((impulse, np.zeros(3))), self.floors
        )
        longest = float(times.max())
        if longest > self.cfg.period:
            times = times * (self.cfg.period / longest)
        if times.any() or self._firing:
            self._fire(times, CurrentSimNanos)

    def _fire(self, times: np.ndarray, CurrentSimNanos: int) -> None:
        """Write the on-times; the set restarts its pulses on every write."""
        self._firing = bool(times.any())
        self._ordered, self._ordered_ns = times, CurrentSimNanos
        self._quiet_s = CurrentSimNanos * 1e-9 + float(times.max())
        self._write(times, CurrentSimNanos)

    def _write(self, times: np.ndarray, CurrentSimNanos: int) -> None:
        """Write ``times`` as the set fires them, its stuck thrusters included."""
        self._written_ns = CurrentSimNanos
        times = np.array(times)
        times[list(self.stuck_on)] = 1.5 * self.step_s
        times[list(self.stuck_off)] = 0.0
        payload = messaging.THRArrayOnTimeCmdMsgPayload()
        payload.OnTimeRequest = [float(v) for v in times] + [0.0] * (
            MAX_THRUSTERS - len(times)
        )
        self.onTimeOutMsg.write(payload, CurrentSimNanos, self.moduleID)


def build_dock_pulses(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: DockTranslation,
    directions: np.ndarray,
    moments: np.ndarray,
    thrusts: np.ndarray,
) -> None:
    """Wire the pulsed approach to the vehicle's thruster set."""
    name = bundle.config.name
    joint = joint_named(ctx, cfg.constraint)
    thruster = bundle.thruster
    assert thruster is not None  # the set's geometry came from it
    declared = next(e for e in bundle.config.effectors if e.type == "thrusters")
    pulses = DockPulses(
        ctx.modules_by_tag[f"{joint.name}_switch"],
        ctx.bundles[joint.parent].sc.scStateOutMsg,
        own_state(bundle),
        bundle.sc.scMassOutMsg,
        joint,
        cfg,
        ctx.config.simulation.dt.fsw,
        (np.hstack((directions, moments)) * thrusts[:, None]).T,
        np.array([float(d.min_on_time or 0.0) for d in declared.thrusters]),
    )
    pulses.ModelTag = f"{name}_dockPulses"
    ctx.add_fsw(pulses, priority=-10)
    ctx.register_tag(pulses.ModelTag, pulses)
    bundle.fsw["translation"] = pulses
    bundle.fsw["thruster_firing"] = pulses
    thruster.effector.cmdsInMsg.subscribeTo(pulses.onTimeOutMsg)
    thruster.cmd_src_msg = pulses.onTimeOutMsg
    ctx.add_scenario_recorder(f"{name}.dock_pulses", pulses.onTimeOutMsg, task=FSW_TASK)


def connect_dock_sensors(ctx: SimContext) -> None:
    """Point each approach that steers on a sensor at its messages.

    Raises:
        BuildError: The sensor lacks a message the approach needs.
    """
    for sc in ctx.config.spacecraft:
        dock = None if sc.fsw is None else sc.fsw.translation
        if dock is None or dock.type != "dock" or dock.sensor is None:
            continue
        sensor = ctx.modules_by_tag[f"{sc.name}_{dock.sensor}"]
        pulses = ctx.modules_by_tag[f"{sc.name}_dockPulses"]
        try:
            pulses.relInMsg.subscribeTo(sensor.relOutMsg)
            pulses.relStatusInMsg.subscribeTo(sensor.statusOutMsg)
        except AttributeError as exc:
            raise BuildError(
                f"spacecraft {sc.name!r}: dock sensor {dock.sensor!r} needs a "
                "HillRelStateMsg relOutMsg and a DeviceStatusMsg statusOutMsg"
            ) from exc
        if not dock.sensor_attitude:
            continue
        aligned = [
            module
            for tag, module in ctx.modules_by_tag.items()
            if isinstance(module, DockAlignment)
            and tag.startswith(f"{sc.name}_")
            and module.joint == dock.constraint
        ]
        try:
            for reader in (pulses, *aligned):
                reader.parent.follow(sensor, dock.planned_sigma_PH)
        except AttributeError as exc:
            raise BuildError(
                f"spacecraft {sc.name!r}: dock sensor_attitude needs {dock.sensor!r} "
                "to have a NavAttMsg attOutMsg and a DeviceStatusMsg attStatusOutMsg"
            ) from exc
