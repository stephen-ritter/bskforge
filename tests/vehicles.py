#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Scenario fragments shared by the multi-vehicle tests."""

from __future__ import annotations

import math

MU_EARTH = 3.986004418e14
BODY_AXES = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def circular_speed(radius: float) -> float:
    """Circular orbit speed about Earth at ``radius`` [m/s]."""
    return math.sqrt(MU_EARTH / radius)


def wheeled_vehicle(
    name: str,
    radius: float,
    along_track: float,
    fsw: dict,
    extra_effectors: list | None = None,
) -> dict:
    """A three-wheel vehicle ``along_track`` m ahead on a circular orbit."""
    return {
        "name": name,
        "hub": {"mass": 300.0, "inertia": {"ixx": 400.0, "iyy": 400.0, "izz": 400.0}},
        "orbit": {
            "type": "rv",
            "rv": {
                "position": [radius, along_track, 0.0],
                "velocity": [0.0, circular_speed(radius), 0.0],
            },
        },
        "effectors": [
            {
                "type": "reactionWheels",
                "inertia": 0.05,
                "wheels": [{"direction_B": list(axis)} for axis in BODY_AXES],
            },
            *(extra_effectors or []),
        ],
        "fsw": fsw,
    }
