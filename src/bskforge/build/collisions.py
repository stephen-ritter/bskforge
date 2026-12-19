#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Contact between vehicle hulls, recorded as ``collision.<a>.<b>``.

Basilisk has no contact model between spacecraft, so contact is detected and
reported only: the vehicles pass through each other. Each step tests the motion
since the last step as a straight line, so a fast pass between samples counts.
"""

from __future__ import annotations

from itertools import combinations
from typing import Any

import numpy as np
from Basilisk.architecture import sysModel
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.context import RecorderSpec, SimContext, SpacecraftBundle

#: After the spacecraft and before the recorders in the dynamics task.
MONITOR_PRIORITY = -500


class _Hull:
    """A vehicle's hull spheres and its state reader."""

    def __init__(self, bundle: SpacecraftBundle) -> None:
        hull = bundle.config.hull
        assert hull is not None
        self.name = bundle.config.name
        self.state_msg = bundle.sc.scStateOutMsg
        self.radii = np.array([s.radius for s in hull.spheres])
        self.offsets_B = np.array([s.position_B for s in hull.spheres], dtype=float)

    def spheres(self) -> tuple[np.ndarray, np.ndarray]:
        """Inertial centres and velocities of the spheres."""
        state = self.state_msg.read()
        dcm_NB = rbk.MRP2C(np.array(state.sigma_BN, dtype=float)).T
        offsets_N = self.offsets_B @ dcm_NB.T
        omega_N = dcm_NB @ np.array(state.omega_BN_B, dtype=float)
        centres = np.array(state.r_BN_N, dtype=float) + offsets_N
        velocities = np.array(state.v_BN_N, dtype=float) + np.cross(omega_N, offsets_N)
        return centres, velocities


class ContactRecord:
    """One pair's samples, read by the export as a recorder.

    Fields: ``clearance_m`` (least gap between spheres over the step, negative
    when they overlap), ``closing_speed`` (approach speed of the nearest sphere
    pair, positive closing), ``in_contact`` and ``contacts`` (contacts begun so
    far).
    """

    def __init__(self) -> None:
        """Start empty."""
        self._times: list[int] = []
        self._rows: list[tuple[float, float, int, int]] = []

    def append(self, nanos: int, row: tuple[float, float, int, int]) -> None:
        """Add one sample."""
        self._times.append(nanos)
        self._rows.append(row)

    def clear(self) -> None:
        """Drop every sample."""
        self._times.clear()
        self._rows.clear()

    def size(self) -> int:
        """Number of samples."""
        return len(self._times)

    def times(self) -> np.ndarray:
        """Sample times [ns]."""
        return np.array(self._times, dtype=np.int64)

    def _column(self, index: int, dtype: Any) -> np.ndarray:
        return np.array([row[index] for row in self._rows], dtype=dtype)

    @property
    def clearance_m(self) -> np.ndarray:
        """Least gap between the hulls over each step [m]."""
        return self._column(0, float)

    @property
    def closing_speed(self) -> np.ndarray:
        """Approach speed of the nearest spheres [m/s]."""
        return self._column(1, float)

    @property
    def in_contact(self) -> np.ndarray:
        """1 while the hulls touch."""
        return self._column(2, np.int64)

    @property
    def contacts(self) -> np.ndarray:
        """Contacts begun so far."""
        return self._column(3, np.int64)


class CollisionMonitor(sysModel.SysModel):
    """Test every hull pair each step and append to its record."""

    def __init__(self, pairs: list[tuple[_Hull, _Hull, ContactRecord]]) -> None:
        """Keep the pairs to test."""
        super().__init__()
        self.pairs = pairs
        self._previous: dict[str, np.ndarray] = {}
        self._contacts = [0] * len(pairs)
        self._touching = [False] * len(pairs)

    def Reset(self, CurrentSimNanos: int) -> None:
        """Start every pair apart, with no history."""
        self._previous = {}
        self._contacts = [0] * len(self.pairs)
        self._touching = [False] * len(self.pairs)
        for _, _, record in self.pairs:
            record.clear()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Measure each pair from its last position to its current one."""
        current = {}
        for hull_a, hull_b, _ in self.pairs:
            for hull in (hull_a, hull_b):
                if hull.name not in current:
                    current[hull.name] = hull.spheres()
        for index, (hull_a, hull_b, record) in enumerate(self.pairs):
            centres_a, velocities_a = current[hull_a.name]
            centres_b, velocities_b = current[hull_b.name]
            now = centres_b[None, :, :] - centres_a[:, None, :]
            before = now
            if hull_a.name in self._previous and hull_b.name in self._previous:
                before = (
                    self._previous[hull_b.name][None, :, :]
                    - self._previous[hull_a.name][:, None, :]
                )
            reach = hull_a.radii[:, None] + hull_b.radii[None, :]
            gaps = _closest_on_segments(before, now) - reach
            a, b = np.unravel_index(int(np.argmin(gaps)), gaps.shape)
            clearance = float(gaps[a, b])
            separation = now[a, b]
            distance = float(np.linalg.norm(separation))
            relative = velocities_b[b] - velocities_a[a]
            closing = -float(separation @ relative) / distance if distance > 0 else 0.0
            touching = clearance <= 0.0
            if touching and not self._touching[index]:
                self._contacts[index] += 1
            self._touching[index] = touching
            record.append(
                CurrentSimNanos,
                (clearance, closing, int(touching), self._contacts[index]),
            )
        self._previous = {name: spheres[0] for name, spheres in current.items()}


def _closest_on_segments(start: np.ndarray, end: np.ndarray) -> np.ndarray:
    """Least norm of ``start + s (end - start)`` for s in [0, 1], elementwise."""
    step = end - start
    length2 = np.einsum("...i,...i", step, step)
    with np.errstate(invalid="ignore", divide="ignore"):
        s = np.where(length2 > 0, -np.einsum("...i,...i", start, step) / length2, 0.0)
    s = np.clip(s, 0.0, 1.0)
    return np.linalg.norm(start + s[..., None] * step, axis=-1)


def build_collisions(ctx: SimContext) -> None:
    """Monitor every pair of vehicles that both declare a hull."""
    hulls = [_Hull(b) for b in ctx.bundles.values() if b.config.hull is not None]
    if len(hulls) < 2:
        return
    pairs = []
    for hull_a, hull_b in combinations(hulls, 2):
        record = ContactRecord()
        pairs.append((hull_a, hull_b, record))
        ctx.scenario_recorders.append(
            RecorderSpec(key=f"collision.{hull_a.name}.{hull_b.name}", recorder=record)
        )
    monitor = CollisionMonitor(pairs)
    monitor.ModelTag = "collisionMonitor"
    ctx.add_dyn(monitor, priority=MONITOR_PRIORITY)
    ctx.register_tag(monitor.ModelTag, monitor)
