"""Planned slews (``constrainedSlew``) and rasters (``eulerRotation.raster``)."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pandas as pd
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.errors import BuildError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

SUN_N = np.array([0.0, 1.5e11, 0.0])
#: About 167 deg about +z: the direct turn sweeps body +x across the Sun at +y.
GOAL = [0.0, 0.0, 0.9]


def document(**guidance: Any) -> dict:
    """A small vehicle on wheels that slews by ``constrainedSlew``."""
    slew = {"type": "constrainedSlew", "at": 20.0, "sigma_BN_goal": GOAL, **guidance}
    return {
        "simulation": {"duration": 400.0, "dt": {"dynamics": 0.1, "fsw": 0.5}},
        "world": {"central_body": "earth", "sun": {"position": SUN_N.tolist()}},
        "spacecraft": [
            {
                "name": "sat",
                "hub": {
                    "mass": 100.0,
                    "inertia": {"ixx": 10.0, "iyy": 10.0, "izz": 10.0},
                },
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [7.0e6, 0, 0], "velocity": [0, 7546.0, 0]},
                },
                "logging": {"state": {"sample_time": 0.5}},
                "effectors": [
                    {
                        "type": "reactionWheels",
                        "inertia": 0.05,
                        "wheels": [
                            {"direction_B": [1, 0, 0]},
                            {"direction_B": [0, 1, 0]},
                            {"direction_B": [0, 0, 1]},
                        ],
                    }
                ],
                "fsw": {"guidance": slew, "control": {"type": "mrpFeedback"}},
            }
        ],
    }


def states(**guidance: Any) -> pd.DataFrame:
    """The vehicle's state stream."""
    config = validate_scenario(document(**guidance))
    return ScenarioRunner(config).run().frames["sat.state"]


def sigma(row: pd.Series) -> np.ndarray:
    return np.array([row[f"sigma_BN[{i}]"] for i in range(3)])


def closest_to_sun(frame: pd.DataFrame) -> float:
    """Smallest angle between body +x and the Sun over the run [deg]."""
    angles = []
    for _, row in frame.iterrows():
        boresight = rbk.MRP2C(sigma(row)).T @ [1.0, 0.0, 0.0]
        position = np.array([row[f"r_BN_N[{i}]"] for i in range(3)])
        sun = (SUN_N - position) / np.linalg.norm(SUN_N - position)
        angles.append(math.degrees(math.acos(np.clip(boresight @ sun, -1.0, 1.0))))
    return min(angles)


def assert_at_goal(frame: pd.DataFrame) -> None:
    final = sigma(frame.iloc[-1])
    assert np.allclose(final, GOAL, atol=0.01), f"should end at {GOAL}, ended {final}"


def test_an_unconstrained_slew_sweeps_the_boresight_across_the_sun():
    """With no zone the planned path is the direct turn."""
    frame = states()
    assert_at_goal(frame)
    assert closest_to_sun(frame) < 5.0


def test_a_keep_out_zone_keeps_the_boresight_off_the_sun():
    """A 30 deg zone around the Sun holds body +x outside it all the way."""
    zone = {"body": "sun", "boresights": [{"boresight_B": [1, 0, 0], "fov_deg": 30.0}]}
    frame = states(keep_out=zone)
    assert_at_goal(frame)
    closest = closest_to_sun(frame)
    assert closest > 30.0, f"boresight came {closest:.1f} deg from the Sun"


def test_the_shortest_path_search_plans_no_longer_path_and_reaches_the_goal():
    """``shortest`` never plans a longer path than ``distance`` round a zone."""
    zone = {"body": "sun", "boresights": [{"boresight_B": [1, 0, 0], "fov_deg": 30.0}]}

    def plan(cost: str) -> tuple[float, bool]:
        doc = document(keep_out=zone, cost=cost)
        ctx = ScenarioRunner(validate_scenario(doc)).build().context
        planner = ctx.modules_by_tag["sat_constrainedAttitudeManeuver"]
        ctx.sim.InitializeSimulation()
        ctx.sim.ConfigureStopTime(int(25e9))
        ctx.sim.ExecuteSimulation()
        path = [
            [planner.returnPathCoord(node, axis) for axis in range(3)]
            for node in range(planner.path.N)
        ]
        length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
        return float(length), planner.useShortestPath

    quick, quick_flag = plan("distance")
    best, best_flag = plan("shortest")
    assert (quick_flag, best_flag) == (False, True)
    assert 0 < best <= quick + 1e-9, f"shortest {best:g}, distance {quick:g}"
    assert_at_goal(states(keep_out=zone, cost="shortest"))


def test_the_slew_waits_for_its_start_time():
    """Before ``at`` the reference holds the starting attitude."""
    frame = states(at=100.0)
    before = frame[frame["time"] < 100.0]
    drift = max(np.linalg.norm(sigma(row)) for _, row in before.iterrows())
    assert drift < 1e-3, f"attitude moved {drift} before the slew"
    assert_at_goal(frame)


def test_a_zone_body_needs_an_ephemeris():
    """Only the Sun or a SPICE body can anchor a zone."""
    zone = {"body": "mars", "boresights": [{"boresight_B": [1, 0, 0], "fov_deg": 10.0}]}
    with pytest.raises(BuildError, match="zone body 'mars' has no ephemeris"):
        ScenarioRunner(validate_scenario(document(keep_out=zone))).build()


def test_a_raster_sweeps_and_repeats():
    """Yaw runs 0 to 30 deg and back in 30 s legs, then starts again."""
    doc = document()
    doc["simulation"]["duration"] = 130.0
    doc["spacecraft"][0]["fsw"] = {
        "guidance": {"type": "inertial3D"},
        "reference_rotation": {
            "type": "eulerRotation",
            "raster": [
                {"angles_deg": [0, 0, 0], "rates_dps": [1, 0, 0], "duration_s": 30},
                {"angles_deg": [30, 0, 0], "rates_dps": [-1, 0, 0], "duration_s": 30},
            ],
        },
        "control": {"type": "mrpFeedback"},
    }
    frame = ScenarioRunner(validate_scenario(doc)).run().frames["sat.state"]

    def yaw(seconds: float) -> float:
        row = frame.iloc[int(np.argmin(np.abs(frame["time"] - seconds)))]
        return math.degrees(rbk.MRP2Euler321(sigma(row))[0])

    for seconds, expected in [(25, 25), (45, 15), (85, 25), (115, 5)]:
        assert yaw(seconds) == pytest.approx(expected, abs=2.0), (
            f"yaw at {seconds} s should be near {expected} deg, was {yaw(seconds):.1f}"
        )
