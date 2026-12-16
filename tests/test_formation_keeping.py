#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""``[spacecraft.fsw.translation]``: holding a point in another vehicle's Hill frame."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import load_scenario, validate_scenario
from bskforge.runner import ScenarioRunner

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"

MU = 3.986004418e14
R_CIRC = 4.2164e7
V_CIRC = math.sqrt(MU / R_CIRC)
HOLD = [0.0, 100.0, 0.0]
AXES = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _vehicle(
    name: str, along_track: float, fsw: dict, extra: list | None = None
) -> dict:
    """One wheeled vehicle on the circular reference orbit."""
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
            },
            *(extra or []),
        ],
        "fsw": fsw,
    }


def _set(max_thrust: float = 0.5, min_on_time: float = 0.02) -> dict:
    """Six devices through the centre of mass, one per body-axis direction."""
    return {
        "type": "thrusters",
        "fuel_tank": {"fuel_mass": 2.0, "radius_m": 0.2},
        "thrusters": [
            {
                "model": "Blank_Thruster",
                "max_thrust": max_thrust,
                "min_on_time": min_on_time,
                "direction_B": list(direction),
                "position_B": [0.0, 0.0, 0.0],
            }
            for direction in (
                (1, 0, 0),
                (-1, 0, 0),
                (0, 1, 0),
                (0, -1, 0),
                (0, 0, 1),
                (0, 0, -1),
            )
        ],
    }


ATTITUDE = {
    "guidance": {"type": "inertial3D"},
    "estimator": {"type": "simpleNav"},
    "control": {"type": "mrpFeedback", "k": 1.0, "p": 20.0},
    "allocation": {"type": "rwMotorTorque"},
}


def _hold(**changes) -> dict:
    """The declared hold, with the named fields replaced."""
    declared = {
        "type": "hillFrameRelative",
        "target": "chief",
        "hold_H": list(HOLD),
        "k": 1.0e-4,
        "p": 2.0e-2,
        "period": 10.0,
        "inner_m": 0.5,
        "outer_m": 1.0,
        "authority": "ideal",
    }
    declared.update(changes)
    return declared


def _pair(
    authority: str = "ideal",
    *,
    offset: float = 110.0,
    deputy_fsw: dict | None = None,
) -> dict:
    """Chief on the reference orbit, deputy ``offset`` m along-track of it."""
    stack = {**ATTITUDE, "translation": _hold(authority=authority)}
    deputy = _vehicle(
        "deputy",
        offset,
        deputy_fsw if deputy_fsw is not None else stack,
        [_set()],
    )
    deputy["disturbances"] = [
        {
            "type": "solarRadiationPressure",
            "model": "cannonball",
            "area": 20.0,
            "reflection_coeff": 1.3,
        }
    ]
    return {
        "simulation": {
            "name": "formation-hold",
            "duration": 900.0,
            "dt": {"dynamics": 0.5, "fsw": 1.0},
        },
        "world": {
            "central_body": "earth",
            "sun": {"position": [1.496e11, 0.0, 0.0]},
        },
        "spacecraft": [_vehicle("chief", 0.0, dict(ATTITUDE)), deputy],
        "formations": [
            {
                "name": "hold",
                "members": ["chief", "deputy"],
                "relative_to": "chief",
                "barycenter": False,
            }
        ],
    }


def _hold_error(frames: dict) -> tuple[np.ndarray, np.ndarray]:
    """Time and distance of the deputy from its declared hold point."""
    rel = frames["hold.rel_deputy"]
    columns = [c for c in rel.columns if c.startswith("r_")]
    offset = rel[columns].to_numpy(float) - np.array(HOLD)
    return rel["time"].to_numpy(float), np.linalg.norm(offset, axis=1)


@pytest.fixture(scope="module")
def held_frames() -> dict:
    """One closed-loop hold under ideal authority, shared by the tests below."""
    return ScenarioRunner(validate_scenario(_pair())).run(duration=1800.0).frames


def test_the_hold_closes_on_the_declared_point(held_frames: dict) -> None:
    """A spacecraft 10 m off its hold point closes in and stays in the band.

    The settled motion is a limit cycle bounded by the deadband.
    """
    time, error = _hold_error(held_frames)
    assert error[0] == pytest.approx(10.0, abs=0.5)
    settled = error[time > 900.0]
    assert settled.max() < 1.5, f"worst settled error {settled.max():.2f} m"
    assert settled.mean() < 1.0, f"mean settled error {settled.mean():.2f} m"
    assert settled.mean() < error[0] / 5.0


def test_the_hold_fires_no_pulses_under_ideal_authority(held_frames: dict) -> None:
    """Ideal authority records a flat pulse row and uses no fuel."""
    pulses = held_frames["deputy.hold_pulses"]
    columns = [c for c in pulses.columns if c.startswith("OnTimeRequest")]
    assert not (pulses[columns].to_numpy(float) > 0.0).any()
    assert held_frames["deputy.hold"]["fuel_used_kg"].abs().max() == pytest.approx(0.0)


def test_the_budget_rows_come_out_whole(held_frames: dict) -> None:
    """The budget row reports demanded and applied impulse and the fuel load."""
    budget = held_frames["deputy.hold"]
    assert list(budget.columns) == [
        "time",
        "demanded_impulse_Ns",
        "applied_impulse_Ns",
        "on_time_s",
        "pulses_open",
        "firing_decisions",
        "fuel_kg",
        "fuel_used_kg",
    ]
    assert budget["demanded_impulse_Ns"].iloc[-1] > 0.0
    assert (
        budget["applied_impulse_Ns"].iloc[-1] <= budget["demanded_impulse_Ns"].iloc[-1]
    )
    assert budget["fuel_kg"].iloc[-1] <= 2.0


def test_the_deadband_leaves_a_vehicle_inside_the_band_alone(held_frames: dict) -> None:
    """Every decision inside the inner bound commands exactly zero force."""
    command = held_frames["deputy.hold_command"]
    axes = [f"forceRequestInertial[{i}]" for i in range(3)]
    force = np.linalg.norm(command[axes].to_numpy(float), axis=1)
    time, error = _hold_error(held_frames)
    decisions = np.flatnonzero(np.isclose(time % 10.0, 0.0))  # period 10 s
    inside = decisions[error[decisions] < 0.5]
    assert len(inside) > 20, "the hold never brought the vehicle inside the band"
    assert (force[inside] == 0.0).all(), "a decision inside the band commanded force"
    tail = force[time > 900.0]
    assert 0.25 < (tail == 0.0).mean() < 0.95, "the hold neither rests nor re-arms"


@pytest.fixture(scope="module")
def pulsed_frames() -> dict:
    """One closed-loop hold under pulse authority, shared by the tests below."""
    return ScenarioRunner(validate_scenario(_pair("pulses"))).run(duration=900.0).frames


def test_pulse_authority_lights_the_set_and_drains_the_tank(
    pulsed_frames: dict,
) -> None:
    """Under pulse authority the thrusters fire and the tank drains.

    Applied impulse matches demand, but the hold settles near 7 m rather than
    below 0.1 m; a change in that band means the pulse-to-hub path changed.
    """
    budget = pulsed_frames["deputy.hold"]
    pulses = pulsed_frames["deputy.hold_pulses"]
    columns = [c for c in pulses.columns if c.startswith("OnTimeRequest")]
    assert (pulses[columns].to_numpy(float) > 0.0).any(), "the set never lit"
    assert budget["firing_decisions"].iloc[-1] > 0
    assert budget["fuel_used_kg"].iloc[-1] > 0.0, "the tank did not drain"
    assert budget["applied_impulse_Ns"].iloc[-1] == pytest.approx(
        budget["demanded_impulse_Ns"].iloc[-1], rel=0.05
    )
    _, error = _hold_error(pulsed_frames)
    settled = error[-300:]
    assert 5.0 < settled.mean() < 9.0, (
        f"settled {settled.mean():.2f} m, not the expected pulses-authority accuracy"
    )


def test_both_authorities_report_the_same_columns(
    held_frames: dict, pulsed_frames: dict
) -> None:
    """Both authorities report the same budget columns."""
    assert list(held_frames["deputy.hold"].columns) == list(
        pulsed_frames["deputy.hold"].columns
    )
    ideal = held_frames["deputy.hold"]
    pulsed = pulsed_frames["deputy.hold"]
    assert ideal["fuel_used_kg"].abs().max() == pytest.approx(0.0)
    assert pulsed["fuel_used_kg"].iloc[-1] > ideal["fuel_used_kg"].iloc[-1]


def test_pulse_authority_is_the_default() -> None:
    """``authority`` defaults to ``pulses``."""
    document = _pair()
    del document["spacecraft"][1]["fsw"]["translation"]["authority"]
    fsw = validate_scenario(document).spacecraft[1].fsw
    assert fsw is not None and fsw.translation is not None
    assert fsw.translation.authority == "pulses"


def test_a_hold_needs_the_formation_row_that_defines_its_frame() -> None:
    document = _pair()
    document["formations"] = []
    with pytest.raises(ConfigError, match=r"needs a \[\[formations\]\]"):
        validate_scenario(document)


def test_the_hold_frame_is_the_formations_relative_to() -> None:
    document = _pair()
    document["formations"][0]["relative_to"] = "deputy"
    with pytest.raises(ConfigError, match=r"needs a \[\[formations\]\]"):
        validate_scenario(document)


def test_a_vehicle_may_not_hold_a_point_in_its_own_frame() -> None:
    document = _pair()
    document["spacecraft"][1]["fsw"]["translation"]["target"] = "deputy"
    with pytest.raises(ConfigError, match="target is itself"):
        validate_scenario(document)


def test_a_hold_needs_a_declared_tank() -> None:
    """A hold requires the thruster set to declare a fuel tank."""
    document = _pair()
    del document["spacecraft"][1]["effectors"][1]["fuel_tank"]
    with pytest.raises(ConfigError, match="declare the set's"):
        validate_scenario(document)


def test_a_hold_needs_navigation_to_hold_against() -> None:
    document = _pair()
    del document["spacecraft"][1]["fsw"]["estimator"]
    with pytest.raises(ConfigError, match=r"holds against\s+navigation"):
        validate_scenario(document)


def test_a_decision_period_must_land_on_a_tick() -> None:
    document = _pair()
    document["spacecraft"][1]["fsw"]["translation"]["period"] = 1.5
    with pytest.raises(ConfigError, match="whole number of FSW steps"):
        validate_scenario(document)


def test_the_deadband_needs_a_band_between_its_thresholds() -> None:
    document = _pair()
    document["spacecraft"][1]["fsw"]["translation"]["inner_m"] = 3.0
    with pytest.raises(ConfigError, match=r"inner bound 3 m is outside"):
        validate_scenario(document)


def test_a_hold_that_needs_torque_off_the_pulse_set_is_refused() -> None:
    """``thrusterTorque`` allocation and a pulse hold cannot share one set."""
    stack = {**ATTITUDE, "translation": _hold(authority="pulses")}
    stack["allocation"] = {"type": "thrusterTorque"}
    with pytest.raises(ConfigError, match="same pulse set"):
        validate_scenario(_pair(deputy_fsw=stack))


def test_no_translation_row_builds_no_hold(held_frames: dict) -> None:
    """Without a translation row no hold modules or recorders are built."""
    document = _pair()
    del document["spacecraft"][1]["fsw"]["translation"]
    frames = ScenarioRunner(validate_scenario(document)).run(duration=60.0).frames
    assert not [key for key in frames if ".hold" in key]
    assert _hold_error(frames)[1][0] == pytest.approx(10.0, abs=0.5)


def test_the_shipped_example_holds_its_point() -> None:
    """examples/formation_hold.toml closes its hold and uses no fuel."""
    config = load_scenario(EXAMPLES / "formation_hold.toml")
    frames = ScenarioRunner(config).run().frames
    time, error = _hold_error(frames)
    settled = error[time > 0.7 * time[-1]]
    assert settled.max() < 1.5, f"worst settled error {settled.max():.2f} m"
    budget = frames["deputy.hold"]
    assert budget["demanded_impulse_Ns"].iloc[-1] > 0.0
    assert budget["fuel_used_kg"].abs().max() == pytest.approx(0.0)
