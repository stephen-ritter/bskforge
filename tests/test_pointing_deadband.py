#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""The pointing deadband: when the vehicle is pointed well enough, rest.

Two thresholds per error -- attitude and rate -- decide whether the control
law sees the tracking error at all. Inside the inner pair the law is handed
zeros, and the pair gives the switch its hysteresis: a vehicle parked at a
single threshold fires its wheels every step instead of holding.

The pointing measurement is upstream of the band. A scenario that reads its
own tracking error reads what the vehicle actually did, not what the control
law was allowed to know.
"""

from __future__ import annotations

import functools

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.export import frames_from_recorders
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

INNER_ATT_DEG = 0.1
OUTER_ATT_DEG = 0.2
FLIGHT_S = 600.0

BAND = {
    "inner_att_deg": INNER_ATT_DEG,
    "outer_att_deg": OUTER_ATT_DEG,
    "inner_rate_dps": 0.02,
    "outer_rate_dps": 0.05,
}


def document(band: dict | None) -> dict:
    """One wheel-steered craft pointed 17 deg off its reference."""
    fsw = {
        "estimator": {"type": "simpleNav"},
        "guidance": {"type": "inertial3D", "sigma_R0N": [0.0, 0.0, 0.0]},
        "control": {"type": "mrpFeedback", "k": 3.5, "p": 30.0, "ki": -1.0},
        "allocation": {"type": "rwMotorTorque"},
    }
    if band is not None:
        fsw["deadband"] = band
    return {
        "simulation": {"duration": FLIGHT_S, "dt": {"dynamics": 0.1, "fsw": 1.0}},
        "spacecraft": [
            {
                "name": "sc1",
                "hub": {
                    "mass": 500.0,
                    "inertia": {"ixx": 100.0, "iyy": 90.0, "izz": 80.0},
                },
                "orbit": {"type": "elements", "elements": {"a": 7000e3}},
                "attitude": {"initial": {"sigma_BN": [0.05, -0.05, 0.02]}},
                "effectors": [
                    {
                        "type": "reactionWheels",
                        "inertia": 0.2,
                        "wheels": [
                            {"direction_B": [1, 0, 0], "max_torque": 0.2},
                            {"direction_B": [0, 1, 0], "max_torque": 0.2},
                            {"direction_B": [0, 0, 1], "max_torque": 0.2},
                        ],
                    }
                ],
                "fsw": fsw,
            }
        ],
    }


def vectors(frame, base: str) -> np.ndarray:
    """Return the three columns of a vector payload as one array."""
    return frame[[f"{base}[{i}]" for i in range(3)]].to_numpy()


def principal_angle(frame, base: str = "sigma_BR") -> np.ndarray:
    """Scalar attitude error in degrees, the same measure Basilisk uses."""
    norm = np.linalg.norm(vectors(frame, base), axis=1)
    return 4.0 * np.arctan(norm) * 180.0 / np.pi


@functools.cache
def flight(band_key: str) -> dict[str, np.ndarray]:
    """Fly with (``"band"``) or without (``"plain"``) the deadband."""
    band = BAND if band_key == "band" else None
    built = ScenarioRunner(validate_scenario(document(band))).build()
    context = built.context
    control = context.modules_by_tag["sc1_mrpFeedback"]
    error = context.modules_by_tag["sc1_attErr"]
    context.add_scenario_recorder("law", control.guidInMsg)
    context.add_scenario_recorder("track", error.attGuidOutMsg)
    context.add_scenario_recorder("cmd", control.cmdTorqueOutMsg)
    context.sim.ConfigureStopTime(int(FLIGHT_S * 1e9))
    context.sim.InitializeSimulation()
    context.sim.ExecuteSimulation()
    frames = frames_from_recorders(list(context.scenario_recorders))
    return {
        "time": frames["track"]["time"].to_numpy(),
        "error_deg": principal_angle(frames["track"]),
        "law_deg": principal_angle(frames["law"]),
        "torque": np.linalg.norm(vectors(frames["cmd"], "torqueRequestBody"), axis=1),
    }


class TestAbsenceLaw:
    def test_no_deadband_declared_builds_no_deadband(self):
        plain = ScenarioRunner(validate_scenario(document(None))).build()
        gated = ScenarioRunner(validate_scenario(document(BAND))).build()
        added = set(gated.context.modules_by_tag) - set(plain.context.modules_by_tag)
        assert added == {"sc1_deadband"}


class TestLaws:
    def test_a_deadband_with_no_control_law_is_refused(self):
        doc = document(BAND)
        del doc["spacecraft"][0]["fsw"]["control"]
        with pytest.raises(ConfigError, match=r"declare \[spacecraft\.fsw\.control\]"):
            validate_scenario(doc)

    def test_an_inner_bound_outside_the_outer_is_refused(self):
        with pytest.raises(ConfigError, match="inner attitude bound"):
            validate_scenario(document({**BAND, "inner_att_deg": OUTER_ATT_DEG * 2.0}))

    def test_a_zero_bound_is_refused(self):
        with pytest.raises(ConfigError):
            validate_scenario(document({**BAND, "inner_rate_dps": 0.0}))


@pytest.fixture(scope="module")
def banded() -> dict[str, np.ndarray]:
    """The flight with the pointing deadband declared."""
    return flight("band")


@pytest.fixture(scope="module")
def plain() -> dict[str, np.ndarray]:
    """The same flight with the control law wired straight to the error."""
    return flight("plain")


class TestControlRests:
    """The band's work: quiet wheels, pointing still inside requirement."""

    def rest_start(self, banded: dict[str, np.ndarray]) -> int:
        """Index of the first step where the law is handed nothing."""
        quiet = (banded["law_deg"] == 0.0) & (banded["error_deg"] > 0.0)
        assert quiet[1:].any(), "the band never closed"
        return int(np.argmax(quiet[1:])) + 1

    def test_inside_the_band_the_law_sees_no_error(self, banded):
        start = self.rest_start(banded)
        assert banded["law_deg"][start] == 0.0
        # The measurement keeps telling the truth the law is not told.
        assert banded["error_deg"][start] == pytest.approx(INNER_ATT_DEG, rel=0.05)

    def test_the_wheels_are_commanded_exactly_when_the_law_sees_error(self, banded):
        assert np.array_equal(banded["torque"] == 0.0, banded["law_deg"] == 0.0)

    def test_the_error_is_held_inside_the_outer_bound(self, banded):
        start = self.rest_start(banded)
        # Drift past the bound is caught on the next pass of the fsw task.
        assert banded["error_deg"][start:].max() <= OUTER_ATT_DEG * 1.05

    def test_the_band_rests_the_wheels_for_most_of_the_flight(self, banded):
        start = self.rest_start(banded)
        assert (banded["torque"][start:] == 0.0).mean() >= 0.5

    def test_without_the_band_the_law_never_rests(self, plain):
        assert (plain["torque"][1:] != 0.0).all()
        assert np.array_equal(plain["torque"] == 0.0, plain["law_deg"] == 0.0)

    def test_the_pointing_target_is_reached_either_way(self, banded, plain):
        for books in (banded, plain):
            assert books["error_deg"][-1] < 1.0
            assert books["error_deg"].max() > 10.0, "the case never slewed"
