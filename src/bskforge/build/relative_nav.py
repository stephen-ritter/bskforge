#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Relative navigation: a ranging sensor on another vehicle and the filter on it.

The sensor measures range and direction with noise while the target is in its field of
view. A Kalman filter on the Clohessy-Wiltshire equations turns that into relative
position and velocity in the target's Hill frame, carries them through an outage, and
takes the vehicle's own accelerometer as the input between measurements.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.navigation import NavigatedState, orbit_from
from bskforge.schema.sensors import RelativeNavConfig

#: Velocity uncertainty of a first measurement [m/s].
FIRST_SPEED = 0.5
#: Velocity uncertainty under which the estimate is fit to steer on [m/s].
SETTLED_SPEED = 0.01
#: Unmodelled acceleration the filter allows for [m/s^2].
UNKNOWN_ACCEL = 2.0e-5
#: Share of a measured velocity change the filter does not trust.
UNKNOWN_DV = 0.02


def hill_frame(r: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, float]:
    """Return the [HN] matrix (radial, along-track, normal) and the orbit rate."""
    momentum = np.cross(r, v)
    radial, normal = r / np.linalg.norm(r), momentum / np.linalg.norm(momentum)
    rate = float(np.linalg.norm(momentum) / (r @ r))
    return np.array([radial, np.cross(normal, radial), normal]), rate


def coast_step(rate: float, t: float) -> np.ndarray:
    """Return the Clohessy-Wiltshire map of position and velocity over ``t``."""
    s, c, n = np.sin(rate * t), np.cos(rate * t), rate
    return np.array(
        [
            [4 - 3 * c, 0, 0, s / n, 2 * (1 - c) / n, 0],
            [6 * (s - n * t), 1, 0, 2 * (c - 1) / n, (4 * s - 3 * n * t) / n, 0],
            [0, 0, c, 0, 0, s / n],
            [3 * n * s, 0, 0, c, 2 * s, 0],
            [6 * n * (c - 1), 0, 0, -2 * s, 4 * c - 3, 0],
            [0, 0, -n * s, 0, 0, c],
        ]
    )


class RelativeNavigator(sysModel.SysModel):
    """Measure the target and estimate the vehicle's motion about it.

    Attributes:
        relOutMsg: Estimated position and velocity in the target's Hill frame; the last
            one stands while ``usable`` is false.
        statusOutMsg: 1 while the estimate is usable, 0 while it is not.
        tracking: Whether the last step had a measurement.
        usable: Whether the estimate has settled and is at most ``max_coast_s`` old.
        state: The estimate, or None before the first measurement.
        covariance: Its covariance.
        lost: Set to stop the measurements.
        stuck: Set to repeat the last measurement.
        bias_B: Offset added to each measurement, body frame [m].
        extra_noise_m: Added noise per axis [m].
        navigation: The vehicle's own navigation; its true state when None.
    """

    def __init__(
        self, own_msg: Any, target_msg: Any, cfg: RelativeNavConfig, step_s: float
    ) -> None:
        """Watch the two vehicles' states."""
        super().__init__()
        self.own_msg = own_msg
        self.target_msg = target_msg
        self.cfg = cfg
        self.step_s = step_s
        axis = np.asarray(cfg.boresight_B, dtype=float)
        self.boresight = axis / np.linalg.norm(axis)
        self.relOutMsg = messaging.HillRelStateMsg()
        self.statusOutMsg = messaging.DeviceStatusMsg()
        self.lost = False
        self.stuck = False
        self.bias_B = np.zeros(3)
        self.extra_noise_m = 0.0
        self.navigation: NavigatedState | None = None
        self._start()

    def _start(self) -> None:
        self.rng = np.random.default_rng(self.cfg.rng_seed)
        self.state: np.ndarray | None = None
        self.covariance = np.zeros((6, 6))
        self.tracking = False
        self.usable = False
        self._since_s = 0.0
        self._last_ns: int | None = None
        self._last_dv = np.zeros(3)
        self._held: np.ndarray | None = None

    def Reset(self, CurrentSimNanos: int) -> None:
        """Forget the estimate."""
        self._start()
        self._write(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Carry the estimate to now, then correct it if there is a measurement."""
        own, target = self.own_msg.read(), self.target_msg.read()
        r2, r1 = np.asarray(own.r_BN_N), np.asarray(target.r_BN_N)
        dcm_bn = rbk.MRP2C(np.asarray(own.sigma_BN, dtype=float))
        if self.navigation is None:
            dcm_hn, rate = hill_frame(r1, np.asarray(target.v_BN_N))
            known_bn, dcm_ng = dcm_bn, np.eye(3)
            gained = np.asarray(own.TotalAccumDV_CN_N, dtype=float)
        else:
            known = self.navigation.read()
            dcm_hn, rate = self._target_frame(known)
            known_bn = rbk.MRP2C(np.asarray(known.sigma_BN, dtype=float))
            dcm_ng = known_bn.T
            gained = np.asarray(known.TotalAccumDVBdy, dtype=float)
        dt = 0.0
        if self._last_ns is not None:
            dt = (CurrentSimNanos - self._last_ns) * 1e-9
        self._last_ns = CurrentSimNanos
        if self.state is not None and dt > 0.0:
            self._carry(rate, dt, dcm_hn @ dcm_ng @ (gained - self._last_dv))
        self._last_dv = gained
        measured = self._measure(dcm_bn @ (r1 - r2))
        self.tracking = measured is not None
        self._since_s = 0.0 if self.tracking else self._since_s + dt
        if measured is not None:
            to_h = dcm_hn @ known_bn.T
            self._correct(-to_h @ measured, to_h @ self._noise(measured) @ to_h.T)
        self.usable = (
            self.state is not None
            and self._since_s <= self.cfg.max_coast_s
            and float(np.sqrt(self.covariance.diagonal()[3:].max())) <= SETTLED_SPEED
        )
        self._write(CurrentSimNanos)

    def _target_frame(self, known: Any) -> tuple[np.ndarray, float]:
        """The target's Hill frame and rate, from the vehicle's own navigated orbit."""
        r, v = np.asarray(known.r_BN_N), np.asarray(known.v_BN_N)
        if self.state is not None:
            r, v = orbit_from(r, v, self.state[:3], self.state[3:])
        return hill_frame(r, v)

    def _carry(self, rate: float, dt: float, dv: np.ndarray) -> None:
        """Coast the estimate over ``dt`` with the velocity change it felt halfway."""
        assert self.state is not None
        step, half = coast_step(rate, dt), coast_step(rate, dt / 2.0)
        push = half @ np.concatenate((np.zeros(3), dv))
        self.state = step @ self.state + push
        arm = np.array([[dt * dt / 2.0], [dt]])
        noise = np.kron(arm @ arm.T, np.eye(3)) * UNKNOWN_ACCEL**2
        noise += np.outer(push, push) * UNKNOWN_DV**2
        self.covariance = step @ self.covariance @ step.T + noise

    def _measure(self, line_B: np.ndarray) -> np.ndarray | None:
        """The target from the sensor, body frame [m], or None without a reading."""
        distance = float(np.linalg.norm(line_B))
        seen = (
            0.0 < distance <= self.cfg.max_range_m
            and float(line_B @ self.boresight)
            >= distance * np.cos(np.radians(self.cfg.fov_deg))
            and not self.lost
        )
        if not seen:
            return None
        if self.stuck and self._held is not None:
            return self._held
        chol = np.linalg.cholesky(self._noise(line_B))
        reading = line_B + chol @ self.rng.standard_normal(3) + self.bias_B
        if self.extra_noise_m > 0.0:
            reading = reading + self.extra_noise_m * self.rng.standard_normal(3)
        self._held = reading
        return reading

    def _noise(self, line_B: np.ndarray) -> np.ndarray:
        """The stated covariance of a measurement along ``line_B`` [m^2]."""
        distance = float(np.linalg.norm(line_B))
        along = np.outer(line_B, line_B) / distance**2
        ranging = float(
            np.hypot(self.cfg.range_sigma_m, self.cfg.range_sigma_ratio * distance)
        )
        across = max(np.radians(self.cfg.bearing_sigma_deg) * distance, 1.0e-4)
        return along * ranging**2 + (np.eye(3) - along) * across**2

    def _correct(self, place: np.ndarray, noise: np.ndarray) -> None:
        if self.state is None:
            self.state = np.concatenate((place, np.zeros(3)))
            self.covariance = np.zeros((6, 6))
            self.covariance[:3, :3] = noise
            self.covariance[3:, 3:] = np.eye(3) * FIRST_SPEED**2
            return
        gain = np.linalg.solve(
            self.covariance[:3, :3] + noise, self.covariance[:3, :]
        ).T
        self.state = self.state + gain @ (place - self.state[:3])
        # Joseph's form keeps the covariance symmetric and positive.
        keep = np.eye(6)
        keep[:, :3] -= gain
        self.covariance = keep @ self.covariance @ keep.T + gain @ noise @ gain.T

    def _write(self, CurrentSimNanos: int) -> None:
        payload = messaging.HillRelStateMsgPayload()
        state = np.zeros(6) if self.state is None else self.state
        payload.r_DC_H = [float(c) for c in state[:3]]
        payload.v_DC_H = [float(c) for c in state[3:]]
        self.relOutMsg.write(payload, CurrentSimNanos, self.moduleID)
        status = messaging.DeviceStatusMsgPayload()
        status.deviceStatus = int(self.usable)
        self.statusOutMsg.write(status, CurrentSimNanos, self.moduleID)
