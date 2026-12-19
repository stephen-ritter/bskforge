#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Solar arrays that turn about their drive axis to face the Sun."""

from __future__ import annotations

import math

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

SUN_N = np.array([1.0e11, 0.5e11, 1.0e11])
MOTOR = {"kp_Nm_per_rad": 2.0, "kd_Nm_s_per_rad": 6.0}


def scenario(**joints: object) -> dict:
    """A free hub with one sun-tracking joint, the Sun off every body axis."""
    return {
        "simulation": {"duration": 600.0, "dt": {"dynamics": 0.1, "fsw": 0.5}},
        "world": {"central_body": "earth", "sun": {"position": SUN_N.tolist()}},
        "spacecraft": [
            {
                "name": "sat",
                "hub": {
                    "mass": 500.0,
                    "inertia": {"ixx": 500.0, "iyy": 500.0, "izz": 500.0},
                },
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [7e6, 0, 0], "velocity": [0, 7546, 0]},
                },
                **joints,
            }
        ],
    }


def incidence(frames: dict, stream: str, axis_B: np.ndarray) -> tuple[float, float]:
    """Cosine between the turned array face and the Sun, and the best attainable."""
    theta = frames[stream]["theta"].iloc[-1]
    normal = np.array([0.0, 0.0, 1.0])
    turned = (
        normal * math.cos(theta)
        + np.cross(axis_B, normal) * math.sin(theta)
        + axis_B * (axis_B @ normal) * (1 - math.cos(theta))
    )
    state = frames["sat.state"].iloc[-1]
    sigma = np.array([state[f"sigma_BN[{i}]"] for i in range(3)])
    r_bn = np.array([state[f"r_BN_N[{i}]"] for i in range(3)])
    sun = rbk.MRP2C(sigma) @ (SUN_N - r_bn)
    sun /= np.linalg.norm(sun)
    return float(turned @ sun), math.sqrt(1 - float(axis_B @ sun) ** 2)


def test_a_hinged_array_turns_its_face_to_the_sun():
    """The hinge motor follows solarArrayReference to the best incidence."""
    doc = scenario(
        hinge=[
            {
                "name": "wing",
                "mass_kg": 10.0,
                "com_distance_m": 1.0,
                "inertia_kg_m2": [2.0, 2.0, 2.0],
                "motor": {**MOTOR, "track_sun": {"normal_B": [0, 0, 1]}},
            }
        ]
    )
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    seen, best = incidence(frames, "sat.hinge_wing", np.array([0.0, 1.0, 0.0]))
    assert seen > best - 1e-3, f"incidence cosine should reach {best}, got {seen}"
    assert abs(frames["sat.hinge_wing"]["theta"].iloc[-1]) > 0.1, "the hinge turned"


def test_a_spinning_array_turns_its_face_to_the_sun():
    """A one-axis spinning body tracks the Sun about its own axis."""
    doc = scenario(
        bodies=[
            {
                "type": "spinningBodyOneDOF",
                "name": "wing",
                "axis": {
                    "mass_kg": 10.0,
                    "inertia_kg_m2": [2.0, 2.0, 2.0],
                    "axis_S": [1.0, 0.0, 0.0],
                },
                "motor": {**MOTOR, "track_sun": {"normal_B": [0, 0, 1]}},
            }
        ]
    )
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    seen, best = incidence(frames, "sat.body_wing", np.array([1.0, 0.0, 0.0]))
    assert seen > best - 1e-3, f"incidence cosine should reach {best}, got {seen}"


def test_a_motor_refuses_two_targets():
    """``track_sun`` replaces ``angle_deg`` and ``profile``."""
    doc = scenario(
        hinge=[
            {
                "name": "wing",
                "mass_kg": 10.0,
                "motor": {
                    **MOTOR,
                    "angle_deg": 10.0,
                    "track_sun": {"normal_B": [0, 0, 1]},
                },
            }
        ]
    )
    with pytest.raises(ConfigError, match="exactly one of angle_deg, profile or"):
        validate_scenario(doc)
