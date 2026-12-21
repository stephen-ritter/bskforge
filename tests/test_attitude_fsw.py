#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Sun-line filters, solar-array pointing, reference changes and torque filtering."""

from __future__ import annotations

import math
import re
from typing import Any

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU_EARTH = 3.986004418e14
R_LEO = 7.0e6
SPEED = math.sqrt(MU_EARTH / R_LEO)
SUN_N = [0.0, 1.496e11, 0.0]
AXES = {
    "px": [1.0, 0.0, 0.0],
    "mx": [-1.0, 0.0, 0.0],
    "py": [0.0, 1.0, 0.0],
    "my": [0.0, -1.0, 0.0],
    "pz": [0.0, 0.0, 1.0],
    "mz": [0.0, 0.0, -1.0],
}


def mrp_to_dcm(sigma: np.ndarray) -> np.ndarray:
    """[BN] from the MRP sigma_BN."""
    s2 = float(sigma @ sigma)
    tilde = np.array(
        [[0, -sigma[2], sigma[1]], [sigma[2], 0, -sigma[0]], [-sigma[1], sigma[0], 0]]
    )
    return np.eye(3) + (8 * tilde @ tilde - 4 * (1 - s2) * tilde) / (1 + s2) ** 2


def scenario(fsw: dict, duration: float = 300.0, **vehicle: Any) -> dict:
    """One vehicle with three wheels in a circular orbit, the Sun along +y."""
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.1, "fsw": 0.5}},
        "world": {"central_body": "earth", "sun": {"position": SUN_N}},
        "spacecraft": [
            {
                "name": "sat",
                "hub": {
                    "mass": 300.0,
                    "inertia": {"ixx": 400.0, "iyy": 350.0, "izz": 300.0},
                },
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [R_LEO, 0, 0], "velocity": [0, SPEED, 0]},
                },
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
                "fsw": fsw,
                **vehicle,
            }
        ],
    }


def run(doc: dict) -> Any:
    return ScenarioRunner(validate_scenario(doc)).run()


def final_state(result: Any) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """sigma_BN, omega_BN_B and r_BN_N at the last sample."""
    row = result.frames["sat.state"].iloc[-1]

    def vector(field: str) -> np.ndarray:
        return np.array([row[f"{field}[{i}]"] for i in range(3)])

    return vector("sigma_BN"), vector("omega_BN_B"), vector("r_BN_N")


@pytest.mark.parametrize(
    "kind", ["sunlineSuKF", "sunlineUKF", "sunlineEKF", "sunlineSEKF", "okeefeEKF"]
)
def test_a_sunline_filter_tracks_the_sun_direction_in_the_body_frame(kind: str):
    """Each estimate settles near the true sun direction while the vehicle turns.

    okeefeEKF carries no body-rate state, so it trails a turning vehicle further.
    """
    doc = scenario(
        {"estimator": {"type": kind, "initial_sunline_B": [-0.2, -0.9, 0.3]}},
        duration=60.0,
        attitude={
            "initial": {"sigma_BN": [0.1, 0.2, -0.3], "omega_BN_B": [0, 0.01, 0.005]}
        },
        sensors=[
            {
                "type": "coarseSunSensor",
                "name": name,
                "boresight_B": axis,
                "fov_deg": 90.0,
            }
            for name, axis in AXES.items()
        ],
        css_constellations=[{"name": "css", "members": list(AXES)}],
    )
    result = run(doc)
    nav = result.frames["sat.nav_state"].iloc[-1]
    estimate = np.array([nav[f"vehSunPntBdy[{i}]"] for i in range(3)])
    sigma, _, r_bn = final_state(result)
    truth = mrp_to_dcm(sigma) @ (np.array(SUN_N) - r_bn)
    cosine = estimate @ truth / np.linalg.norm(estimate) / np.linalg.norm(truth)
    error = math.degrees(math.acos(min(1.0, cosine)))
    limit = 3.0 if kind == "okeefeEKF" else 1.0
    assert error < limit, (
        f"{kind} sun direction error should be < {limit} deg, got {error}"
    )


def test_solar_array_pointing_holds_the_heading_and_turns_the_array_off_the_sun():
    """The heading points at its target and the array drive is square to the Sun."""
    doc = scenario(
        {
            "guidance": {
                "type": "solarArrayPoint",
                "heading_B": [0, 0, 1],
                "heading_N": [1, 0, 0],
                "array_axis_B": [1, 0, 0],
            },
            "control": {"type": "mrpPD"},
        },
        duration=600.0,
    )
    sigma, _, r_bn = final_state(run(doc))
    bn = mrp_to_dcm(sigma)
    heading = bn.T @ [0, 0, 1]
    sun = np.array(SUN_N) - r_bn
    sun /= np.linalg.norm(sun)
    assert heading @ [1, 0, 0] > math.cos(math.radians(0.5)), (
        f"body +z should point along inertial +x, got {heading}"
    )
    cosine = (bn.T @ [1, 0, 0]) @ sun
    assert abs(cosine) < 0.01, (
        f"array axis should be perpendicular to the Sun, cosine {cosine}"
    )


def test_an_mrp_rotation_spins_the_reference():
    """mrpRotation's rate becomes the vehicle's body rate."""
    doc = scenario(
        {
            "guidance": {"type": "inertial3D"},
            "reference_rotation": {"type": "mrpRotation", "omega_RR0_R": [0, 0, 0.01]},
            "control": {"type": "mrpPD"},
        },
        duration=600.0,
    )
    _, omega, _ = final_state(run(doc))
    assert np.allclose(omega, [0, 0, 0.01], atol=1e-4), (
        f"body rate should be [0, 0, 0.01] rad/s, got {omega}"
    )


def test_an_euler_rotation_offsets_the_reference_by_its_angles():
    """A 30 degree yaw settles at the matching MRP."""
    doc = scenario(
        {
            "guidance": {"type": "inertial3D"},
            "reference_rotation": {"type": "eulerRotation", "angles_deg": [30, 0, 0]},
            "control": {"type": "mrpPD"},
        },
        duration=600.0,
    )
    sigma, _, _ = final_state(run(doc))
    expected = [0, 0, math.tan(math.radians(30) / 4)]
    assert np.allclose(sigma, expected, atol=1e-3), (
        f"sigma_BN should be {expected}, got {sigma}"
    )


def test_a_reference_offset_points_the_corrected_body_frame():
    """attRefCorrection steers the vehicle by the inverse of sigma_BcB."""
    doc = scenario(
        {
            "guidance": {"type": "inertial3D"},
            "reference_offset_B": [0, 0, 0.1],
            "control": {"type": "mrpPD"},
        },
        duration=600.0,
    )
    result = run(doc)
    sigma, _, _ = final_state(result)
    assert np.allclose(sigma, [0, 0, -0.1], atol=1e-3), (
        f"sigma_BN should be [0, 0, -0.1], got {sigma}"
    )
    assert "sat_attRefCorrection" in result.built.context.modules_by_tag


def test_prv_steering_drives_a_rate_servo_to_the_reference():
    """``steering = "prv"`` builds prvSteering and reaches the reference."""
    doc = scenario(
        {
            "guidance": {"type": "inertial3D", "sigma_R0N": [0.2, 0, 0]},
            "control": {"type": "rateServo", "steering": "prv"},
        },
        duration=600.0,
    )
    result = run(doc)
    sigma, _, _ = final_state(result)
    assert "sat_prvSteering" in result.built.context.modules_by_tag
    assert np.allclose(sigma, [0.2, 0, 0], atol=5e-3), (
        f"sigma_BN should reach [0.2, 0, 0], got {sigma}"
    )


def test_a_torque_filter_smooths_the_command_and_records_both_torques():
    """The filtered torque lags the raw one and the vehicle still converges."""
    doc = scenario(
        {
            "guidance": {"type": "inertial3D", "sigma_R0N": [0.2, 0, 0]},
            "control": {"type": "mrpPD"},
            "torque_filter": {"cutoff_hz": 0.1},
        },
        duration=600.0,
    )
    result = run(doc)
    raw = result.frames["sat.control_torque"]["torqueRequestBody[0]"].to_numpy()
    smooth = result.frames["sat.filtered_torque"]["torqueRequestBody[0]"].to_numpy()
    assert abs(smooth[2]) < abs(raw[2]), (
        f"filtered torque should start below the raw command, got {smooth[2]} "
        f"against {raw[2]}"
    )
    sigma, _, _ = final_state(result)
    assert np.allclose(sigma, [0.2, 0, 0], atol=1e-3), (
        f"sigma_BN should reach [0.2, 0, 0], got {sigma}"
    )


@pytest.mark.parametrize(
    ("fsw", "message"),
    [
        (
            {"guidance": {"type": "solarArrayPoint"}},
            "one of heading_N or target_body",
        ),
        (
            {
                "guidance": {"type": "sunSafePoint"},
                "reference_offset_B": [0, 0, 0.1],
                "control": {"type": "mrpPD"},
            },
            "gives the tracking error directly",
        ),
        (
            {
                "reference_rotation": {"type": "mrpRotation"},
                "control": {"type": "mrpPD"},
            },
            "adjust [spacecraft.fsw.guidance]",
        ),
        (
            {"guidance": {"type": "inertial3D"}, "reference_offset_B": [0, 0, 0.1]},
            "feed a controller",
        ),
        ({"torque_filter": {"cutoff_hz": 0.1}}, "smooths a controller's torque"),
        (
            {
                "guidance": {"type": "solarArrayPoint", "heading_N": [1, 0, 0]},
                "estimator": {"type": "inertialUKF"},
                "control": {"type": "mrpPD"},
            },
            "reads the Sun direction from simpleNav",
        ),
    ],
)
def test_refuses_an_inconsistent_attitude_section(fsw: dict, message: str):
    """Each refusal names what the section is missing."""
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(scenario(fsw))


def test_solar_array_pointing_aims_the_heading_at_a_target_body():
    """With ``target_body`` the heading follows the direction to that body."""
    doc = scenario(
        {
            "guidance": {
                "type": "solarArrayPoint",
                "heading_B": [0, 0, 1],
                "target_body": "earth",
                "array_axis_B": [1, 0, 0],
            },
            "control": {"type": "mrpPD"},
        },
        duration=600.0,
    )
    doc["world"] = {
        "central_body": "earth",
        "epoch": "2026-01-01 00:00:00.0 TDB",
        "spice": {"enabled": True},
        "gravities": [{"name": "earth", "central": True}, {"name": "sun"}],
    }
    sigma, _, r_bn = final_state(run(doc))
    heading = mrp_to_dcm(sigma).T @ [0, 0, 1]
    nadir = -r_bn / np.linalg.norm(r_bn)
    assert heading @ nadir > math.cos(math.radians(0.5)), (
        f"body +z should point at Earth's centre {nadir}, got {heading}"
    )


def sun_safe(estimator: dict, guidance: str = "sunSafePoint") -> dict:
    """A vehicle 67 degrees off the Sun with a CSS cluster under a controller."""
    return scenario(
        {
            "estimator": {"cluster": "css", **estimator},
            "guidance": {"type": guidance},
            "control": {"type": "mrpPD"},
        },
        attitude={"initial": {"sigma_BN": [0.0, 0.0, 0.3]}},
        sensors=[
            {
                "type": "coarseSunSensor",
                "name": name,
                "boresight_B": axis,
                "fov_deg": 90.0,
            }
            for name, axis in AXES.items()
        ],
        css_constellations=[{"name": "css", "members": list(AXES)}],
    )


@pytest.mark.parametrize(
    ("estimator", "limit_deg"),
    [
        ({"type": "cssWlsEst"}, 0.1),
        ({"type": "sunlineSuKF", "process_noise": 0.05}, 5.0),
    ],
)
def test_sun_safe_pointing_follows_a_sun_line_estimate(estimator: dict, limit_deg):
    """The estimator's Sun direction steers +x onto the Sun."""
    sigma, _, r_bn = final_state(run(sun_safe(estimator)))
    sun = mrp_to_dcm(sigma) @ (np.array(SUN_N) - r_bn)
    error = math.degrees(math.acos(sun[0] / np.linalg.norm(sun)))
    assert error < limit_deg, (
        f"{estimator['type']}: +x should be within {limit_deg} deg of the Sun, "
        f"got {error}"
    )


def test_a_sun_line_estimator_refuses_pointing_that_needs_an_attitude():
    """Only sunSafePoint can follow an estimate that carries no attitude."""
    with pytest.raises(ConfigError, match="gives the Sun direction, not an attitude"):
        validate_scenario(sun_safe({"type": "sunlineEKF"}, guidance="inertial3D"))
