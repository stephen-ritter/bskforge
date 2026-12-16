#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""``vehiclePoint``: a reference that tracks a moving sister vehicle."""

from __future__ import annotations

import math

import numpy as np
import pandas as pd
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU = 3.986004418e14
R_CIRC = 7.2e6
V_CIRC = math.sqrt(MU / R_CIRC)
# An along-track pair's sightline turns at the mean rate, not at zero.
N_MEAN = math.sqrt(MU / R_CIRC**3)
DURATION = 300.0
AXES = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _bird(name: str, along_track: float, fsw: dict) -> dict:
    """One 3-axis-wheeled vehicle on the circular reference orbit."""
    return {
        "name": name,
        "hub": {"mass": 300.0, "inertia": {"ixx": 400.0, "iyy": 400.0, "izz": 400.0}},
        "orbit": {
            "type": "rv",
            "rv": {
                "position": [R_CIRC, along_track, 0.0],
                "velocity": [0.0, V_CIRC, 0.0],
            },
        },
        "effectors": [
            {
                "type": "reactionWheels",
                "inertia": 0.05,
                "wheels": [{"direction_B": list(axis)} for axis in AXES],
            }
        ],
        "fsw": fsw,
    }


def _stack(axis: list[float], scan: list[float]) -> dict:
    """The pointing stack: gaze, law, wheels."""
    return {
        "guidance": {
            "type": "vehiclePoint",
            "target": "",
            "point_axis_B": axis,
            "scan_axis_B": scan,
        },
        "estimator": {"type": "simpleNav"},
        "control": {"type": "mrpFeedback", "k": 1.0, "p": 20.0},
        "allocation": {"type": "rwMotorTorque"},
    }


def _pair(chief_fsw: dict, deputy_fsw: dict) -> dict:
    """A 200 m along-track pair, both bodies starting at zero attitude."""
    return {
        "simulation": {
            "name": "vehicle-point pair",
            "duration": DURATION,
            "dt": {"dynamics": 0.5, "fsw": 1.0},
        },
        "world": {"central_body": "earth"},
        "spacecraft": [
            _bird("chief", 0.0, chief_fsw),
            _bird("deputy", 200.0, deputy_fsw),
        ],
    }


def _mutual() -> dict:
    """Chief holds the deputy on -Z, deputy holds the chief on +Z."""
    document = _pair(
        _stack([0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
        _stack([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
    )
    document["spacecraft"][0]["fsw"]["guidance"]["target"] = "deputy"
    document["spacecraft"][1]["fsw"]["guidance"]["target"] = "chief"
    return document


def _bore_deg(state: pd.Series, boresight_B: list[float], sight: np.ndarray) -> float:
    """Angle between a body axis and ``sight`` (inertial), in degrees."""
    sigma = [state[f"sigma_BN[{i}]"] for i in range(3)]
    bore = rbk.MRP2C(np.array(sigma, dtype=float)).T @ np.array(
        boresight_B, dtype=float
    )
    vector = np.asarray(sight, dtype=float)
    cosine = float(bore @ vector / (np.linalg.norm(bore) * np.linalg.norm(vector)))
    return float(math.degrees(math.acos(min(1.0, max(-1.0, cosine)))))


def _sightlines(frames: dict) -> tuple[np.ndarray, np.ndarray]:
    """Per-sample vectors: chief-to-deputy, and deputy-to-chief."""
    keys = [f"r_CN_N[{i}]" for i in range(3)]
    chief = frames["chief.state"][keys].to_numpy(float)
    deputy = frames["deputy.state"][keys].to_numpy(float)
    return deputy - chief, chief - deputy


@pytest.fixture(scope="module")
def mutual_frames() -> dict:
    """One mutual-stare flight, shared by the seats that read it."""
    return ScenarioRunner(validate_scenario(_mutual())).run(duration=DURATION).frames


def test_each_bird_walks_its_own_axis_onto_the_sightline(mutual_frames: dict) -> None:
    """Two axes, one sightline, both closed from 90 deg off."""
    to_deputy, to_chief = _sightlines(mutual_frames)
    deputy = mutual_frames["deputy.state"]
    chief = mutual_frames["chief.state"]
    quarter = len(deputy) // 4
    start = _bore_deg(deputy.iloc[0], [0.0, 0.0, 1.0], to_chief[0])
    middle = _bore_deg(deputy.iloc[quarter], [0.0, 0.0, 1.0], to_chief[quarter])
    end = _bore_deg(deputy.iloc[-1], [0.0, 0.0, 1.0], to_chief[-1])
    assert start > 5.0, "a pair that starts on target proves nothing"
    assert middle > end, "the error must be closing, not wandering"
    # The residual is the gyroscopic lag of a proportional law holding a frame
    # that turns at the orbit rate; the gaze itself is not what is left over.
    assert end < 1.0, f"deputy held {end:.3f} deg off the sightline"
    assert _bore_deg(chief.iloc[-1], [0.0, 0.0, -1.0], to_deputy[-1]) < 1.0


def test_the_reference_keeps_up_with_the_orbit_rate(mutual_frames: dict) -> None:
    """The sightline turns 20 deg in this horizon; the boresight does not."""
    _, to_chief = _sightlines(mutual_frames)
    deputy = mutual_frames["deputy.state"]
    turn = math.degrees(N_MEAN * DURATION)
    end = _bore_deg(deputy.iloc[-1], [0.0, 0.0, 1.0], to_chief[-1])
    assert end < 0.05 * turn, f"held {end:.3f} deg against a {turn:.1f} deg turn"


def test_an_inertial_reference_loses_the_sister() -> None:
    """The same pair and horizon under ``inertial3D``: the frame walks away."""
    attitude = {
        "guidance": {"type": "inertial3D", "sigma_R0N": [0.0, 0.0, 0.0]},
        "estimator": {"type": "simpleNav"},
        "control": {"type": "mrpFeedback", "k": 1.0, "p": 20.0},
        "allocation": {"type": "rwMotorTorque"},
    }
    frames = (
        ScenarioRunner(validate_scenario(_pair(attitude, attitude)))
        .run(duration=DURATION)
        .frames
    )
    _, to_chief = _sightlines(frames)
    deputy = frames["deputy.state"]
    assert _bore_deg(deputy.iloc[-1], [0.0, 0.0, 1.0], to_chief[-1]) > 10.0


def test_the_target_must_be_a_vehicle_of_this_scenario() -> None:
    document = _mutual()
    document["spacecraft"][0]["fsw"]["guidance"]["target"] = "herald"
    with pytest.raises(ConfigError, match=r"is not a \[\[spacecraft\]\] name"):
        validate_scenario(document)


def test_a_vehicle_may_not_gaze_at_itself() -> None:
    document = _mutual()
    document["spacecraft"][0]["fsw"]["guidance"]["target"] = "chief"
    with pytest.raises(ConfigError, match="target is itself"):
        validate_scenario(document)


def test_a_reference_with_no_law_tracking_it_is_refused() -> None:
    document = _mutual()
    del document["spacecraft"][0]["fsw"]["control"]
    with pytest.raises(ConfigError, match=r"reference\s+that nothing tracks"):
        validate_scenario(document)


@pytest.mark.parametrize(
    ("point", "scan", "reason"),
    [
        ([1.0, 0.0, 0.0], [2.0, 0.0, 0.0], "parallel"),
        ([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], "non-zero"),
    ],
)
def test_axes_that_cannot_define_roll_are_refused(
    point: list[float], scan: list[float], reason: str
) -> None:
    document = _mutual()
    guidance = document["spacecraft"][1]["fsw"]["guidance"]
    guidance["point_axis_B"] = point
    guidance["scan_axis_B"] = scan
    with pytest.raises(ConfigError, match=reason):
        validate_scenario(document)
