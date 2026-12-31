#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""A vehicle's own navigation with errors, and what flight software reads of it."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.schema.fsw import NavigationErrors

#: FSW-task order: the error-free navigation, then its errors, ahead of the sensors
#: and guidance that read it.
NAVIGATION_PRIORITY = 111
NAVIGATION_ERRORS_PRIORITY = 110


class _Drift:
    """A first-order Gauss-Markov error on three axes."""

    def __init__(self, sigma: float, time_s: float, rng: np.random.Generator) -> None:
        self.time_s = time_s
        self.rng = rng
        self.value = sigma * rng.standard_normal(3)

    def step(self, sigma: float, dt: float) -> np.ndarray:
        """Carry the error over ``dt`` toward a spread of ``sigma``."""
        kept = np.exp(-dt / self.time_s)
        push = sigma * np.sqrt(1.0 - kept * kept) * self.rng.standard_normal(3)
        self.value = kept * self.value + push
        return self.value


class NavigationWithErrors(sysModel.SysModel):
    """Add errors to a ``simpleNav``'s attitude and translation.

    Attributes:
        attOutMsg: Attitude, body rate and Sun direction with the errors.
        transOutMsg: Position, velocity and accumulated velocity change with the errors.
        extra_offset_B: Added attitude offset, a body-frame rotation vector [rad].
        extra_drift: Added attitude drift sigma per axis [rad].
        extra_jitter: Added attitude jitter sigma per axis [rad].
    """

    def __init__(self, nav: Any, cfg: NavigationErrors) -> None:
        """Read ``nav`` and add ``cfg``'s errors."""
        super().__init__()
        self.nav = nav
        self.cfg = cfg
        self.sunStateInMsg = nav.sunStateInMsg
        self.attOutMsg = messaging.NavAttMsg()
        self.transOutMsg = messaging.NavTransMsg()
        self.extra_offset_B = np.zeros(3)
        self.extra_drift = 0.0
        self.extra_jitter = 0.0
        self._start()

    def _start(self) -> None:
        cfg = self.cfg
        self.rng = np.random.default_rng(cfg.rng_seed)
        attitude = float(np.radians(cfg.attitude_drift_deg))
        self._attitude = _Drift(attitude, cfg.drift_time_s, self.rng)
        self._position = _Drift(cfg.position_drift_m, cfg.drift_time_s, self.rng)
        self._velocity = _Drift(cfg.velocity_drift_mps, cfg.drift_time_s, self.rng)
        self._last_ns: int | None = None
        self._last_dv = np.zeros(3)
        self._gained = np.zeros(3)

    def Reset(self, CurrentSimNanos: int) -> None:
        """Start the errors over, and write what guidance reads at its own reset."""
        self._start()
        self.nav.UpdateState(CurrentSimNanos)
        self.UpdateState(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Write this step's navigation."""
        dt = 0.0
        if self._last_ns is not None:
            dt = (CurrentSimNanos - self._last_ns) * 1e-9
        self._last_ns = CurrentSimNanos
        self._write_attitude(dt, CurrentSimNanos)
        self._write_translation(dt, CurrentSimNanos)

    def _write_attitude(self, dt: float, CurrentSimNanos: int) -> None:
        cfg, true = self.cfg, self.nav.attOutMsg.read()
        jitter = float(np.hypot(np.radians(cfg.attitude_jitter_deg), self.extra_jitter))
        drift = float(np.hypot(np.radians(cfg.attitude_drift_deg), self.extra_drift))
        error = np.radians(cfg.attitude_offset_deg) + self.extra_offset_B
        error = error + self._attitude.step(drift, dt)
        error = error + jitter * self.rng.standard_normal(3)
        turn = np.eye(3) if not error.any() else rbk.PRV2C(error)
        rate = np.asarray(true.omega_BN_B) + np.radians(cfg.rate_offset_degps)
        rate = rate + np.radians(cfg.rate_noise_degps) * self.rng.standard_normal(3)
        payload = messaging.NavAttMsgPayload()
        payload.timeTag = true.timeTag
        payload.sigma_BN = _floats(rbk.C2MRP(turn @ rbk.MRP2C(true.sigma_BN)))
        payload.omega_BN_B = _floats(rate)
        payload.vehSunPntBdy = _floats(turn @ np.asarray(true.vehSunPntBdy))
        self.attOutMsg.write(payload, CurrentSimNanos, self.moduleID)

    def _write_translation(self, dt: float, CurrentSimNanos: int) -> None:
        cfg, true = self.cfg, self.nav.transOutMsg.read()
        dv = np.asarray(true.vehAccumDV, dtype=float)
        self._gained = self._gained + (1.0 + cfg.accel_scale) * (dv - self._last_dv)
        noise = cfg.accel_noise_mps * np.sqrt(dt) * self.rng.standard_normal(3)
        self._gained = self._gained + noise
        self._last_dv = dv
        place = self._position.step(cfg.position_drift_m, dt)
        speed = self._velocity.step(cfg.velocity_drift_mps, dt)
        payload = messaging.NavTransMsgPayload()
        payload.timeTag = true.timeTag
        payload.r_BN_N = _floats(np.asarray(true.r_BN_N) + place)
        payload.v_BN_N = _floats(np.asarray(true.v_BN_N) + speed)
        payload.vehAccumDV = _floats(self._gained)
        self.transOutMsg.write(payload, CurrentSimNanos, self.moduleID)


class NavigatedState:
    """A vehicle's navigation, read like its spacecraft state message."""

    def __init__(self, nav: NavigationWithErrors) -> None:
        """Read ``nav``'s two messages."""
        self.nav = nav

    def read(self) -> SimpleNamespace:
        """Return the navigated state and velocity change, body frame [m/s]."""
        attitude, place = self.nav.attOutMsg.read(), self.nav.transOutMsg.read()
        return SimpleNamespace(
            r_BN_N=place.r_BN_N,
            v_BN_N=place.v_BN_N,
            sigma_BN=attitude.sigma_BN,
            omega_BN_B=attitude.omega_BN_B,
            TotalAccumDVBdy=place.vehAccumDV,
        )


def own_state(bundle: Any) -> Any:
    """Return what the vehicle knows of itself: its state, or navigation with errors."""
    nav = bundle.fsw.get("estimator")
    if isinstance(nav, NavigationWithErrors):
        return NavigatedState(nav)
    return bundle.sc.scStateOutMsg


def orbit_from(
    r2: np.ndarray, v2: np.ndarray, rho: np.ndarray, rho_dot: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Return a target's position and velocity from a vehicle's own and its place there.

    ``rho`` and ``rho_dot`` are the vehicle in the target's Hill frame. The vehicle's
    own Hill frame stands in for the target's, which holds while the two are close.
    """
    momentum = np.cross(r2, v2)
    radial, normal = r2 / np.linalg.norm(r2), momentum / np.linalg.norm(momentum)
    dcm_hn = np.array([radial, np.cross(normal, radial), normal])
    spin = np.array([0.0, 0.0, float(np.linalg.norm(momentum)) / float(r2 @ r2)])
    return r2 - dcm_hn.T @ rho, v2 - dcm_hn.T @ (rho_dot + np.cross(spin, rho))


def _floats(values: Any) -> list[float]:
    return [float(v) for v in values]
