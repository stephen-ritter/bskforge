#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""A star tracker's declared mount must not move the estimated attitude.

The tracker senses along its own axes. The filter needs the body attitude,
so the mount composes with the measurement: a vehicle flying straight with a
crooked tracker reports straight, and a vehicle flying crooked reports
crooked. The mount is known, so it is not noise.
"""

from __future__ import annotations

import numpy as np

from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner


def ukf_scenario(sigma_SB: list[float]) -> dict:
    """One craft flying a known attitude, estimated from a mounted tracker."""
    return {
        "simulation": {"duration": 60.0},
        "spacecraft": [
            {
                "name": "sc1",
                "orbit": {"type": "elements", "elements": {"a": 7200e3}},
                "attitude": {
                    "initial": {
                        "sigma_BN": [0.1, -0.2, 0.05],
                        "omega_BN_B": [0.001, -0.01, 0.03],
                    }
                },
                "sensors": [
                    {"type": "starTracker", "name": "st1", "sigma_SB": sigma_SB}
                ],
                "fsw": {"estimator": {"type": "inertialUKF"}},
            }
        ],
    }


def mean_gap(document: dict) -> float:
    """Fly ``document`` and report the settled estimate-to-truth attitude gap."""
    frames = ScenarioRunner(validate_scenario(document)).run(duration=60.0).frames
    est_frame = frames["sc1.nav_state"]
    truth_frame = frames["sc1.state"]
    cols = ["sigma_BN[0]", "sigma_BN[1]", "sigma_BN[2]"]
    est = est_frame[cols].to_numpy()
    t_est = est_frame["time"].to_numpy()
    t_truth = truth_frame["time"].to_numpy()
    truth = np.column_stack(
        [np.interp(t_est, t_truth, truth_frame[col].to_numpy()) for col in cols]
    )
    assert np.isfinite(est).all()
    tail = slice(len(est) // 4 * 3, None)
    return float(np.linalg.norm(est[tail] - truth[tail], axis=1).mean())


class TestMountedTracker:
    def test_a_half_turn_mount_still_reports_the_body_attitude(self):
        gap = mean_gap(ukf_scenario([1.0, 0.0, 0.0]))
        assert gap < 1.5e-3, f"the mount leaked into the estimate: {gap:.1e}"

    def test_a_quarter_turn_mount_still_reports_the_body_attitude(self):
        gap = mean_gap(ukf_scenario([0.0, 0.0, 1.0]))
        assert gap < 1.5e-3, f"the mount direction is not the declared one: {gap:.1e}"

    def test_an_arbitrary_mount_still_reports_the_body_attitude(self):
        gap = mean_gap(ukf_scenario([0.12, -0.07, 0.05]))
        assert gap < 1.5e-3, f"the mount leaked into the estimate: {gap:.1e}"

    def test_an_aligned_tracker_is_unmoved_by_the_composition(self):
        gap = mean_gap(ukf_scenario([0.0, 0.0, 0.0]))
        assert gap < 1.5e-3

    def test_a_mount_builds_no_extra_module(self):
        aligned = ScenarioRunner(validate_scenario(ukf_scenario([0.0, 0.0, 0.0])))
        mounted = ScenarioRunner(validate_scenario(ukf_scenario([0.3, 0.1, -0.2])))
        assert set(aligned.build().context.modules_by_tag) == set(
            mounted.build().context.modules_by_tag
        )
