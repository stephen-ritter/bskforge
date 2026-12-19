#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Imaging strips, ground mapping and line of sight between vehicles."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU_EARTH = 3.986004418e14
R_EARTH = 6378136.6
R_LEO = R_EARTH + 500e3
SPEED = math.sqrt(MU_EARTH / R_LEO)
PERIOD = 2 * math.pi * math.sqrt(R_LEO**3 / MU_EARTH)


def vehicle(name: str, angle_deg: float = 0.0, **extra: Any) -> dict:
    """A vehicle in a 500 km equatorial orbit, ``angle_deg`` along it from +x."""
    angle = math.radians(angle_deg)
    return {
        "name": name,
        "hub": {"mass": 100.0, "inertia": {"ixx": 10.0, "iyy": 10.0, "izz": 10.0}},
        "orbit": {
            "type": "rv",
            "rv": {
                "position": [R_LEO * math.cos(angle), R_LEO * math.sin(angle), 0],
                "velocity": [-SPEED * math.sin(angle), SPEED * math.cos(angle), 0],
            },
        },
        **extra,
    }


def scenario(*vehicles: dict, duration: float = 60.0, **root: Any) -> dict:
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 1.0, "fsw": 1.0}},
        "world": {"central_body": "earth"},
        "spacecraft": list(vehicles),
        **root,
    }


def run(doc: dict) -> dict[str, Any]:
    return ScenarioRunner(validate_scenario(doc)).run().frames


def test_a_strip_target_sweeps_from_start_to_end_and_is_seen_overhead():
    """The target moves at its ground speed, and the vehicle above it has access."""
    strip = {
        "name": "coast",
        "start": {"lat": 0.0, "long": 0.0},
        "end": {"lat": 0.0, "long": 10.0},
        "speed": 5000.0,
        "min_elevation": 30.0,
    }
    frames = run(scenario(vehicle("sat", strips=["coast"]), strip=[strip]))
    state = frames["strip_coast.state"]
    r_lp = state[[f"r_LP_N[{i}]" for i in range(3)]].to_numpy()[1:]
    speed = np.linalg.norm(state[[f"v_LP_N[{i}]" for i in range(3)]].to_numpy()[-1])
    # The planet turns under the strip, so the inertial speed is near 5 km/s.
    assert speed == pytest.approx(5000.0, rel=0.1), f"expected ~5000 m/s, saw {speed}"
    swept = math.degrees(
        math.acos(np.dot(r_lp[0], r_lp[-1]) / np.linalg.norm(r_lp[0]) ** 2)
    )
    expected = math.degrees(5000.0 * 60.0 / R_EARTH)
    assert swept == pytest.approx(expected, rel=0.1), (
        f"expected the target {expected:.2f} deg along, saw {swept:.2f}"
    )
    access = frames["strip_coast.sat.access"]["hasAccess"]
    assert access.iloc[1] == 1, f"expected access over the start, saw {access.iloc[1]}"


def test_a_strip_target_waits_out_its_lead_time_before_granting_access():
    strip = {
        "name": "coast",
        "start": {"lat": 0.0, "long": 0.0},
        "end": {"lat": 0.0, "long": 10.0},
        "lead_time": 30.0,
    }
    frames = run(scenario(vehicle("sat", strips=["coast"]), strip=[strip]))
    access = frames["strip_coast.sat.access"]
    early = access[access["time"] < 25.0]["hasAccess"]
    late = access[access["time"] > 35.0]["hasAccess"]
    assert (early == 0).all() and (late == 1).all(), (
        f"expected access only after 30 s, saw {access[['time', 'hasAccess']].values}"
    )


def test_locationpointing_follows_a_strip_target():
    """The reference attitude puts the pointing axis on the moving strip target."""
    strip = {
        "name": "coast",
        "start": {"lat": 2.0, "long": 0.0},
        "end": {"lat": 2.0, "long": 20.0},
        "speed": 7000.0,
    }
    sat = vehicle(
        "sat",
        strips=["coast"],
        sensors=[{"type": "starTracker", "name": "st"}],
        effectors=[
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
        fsw={
            "estimator": {"type": "simpleNav"},
            "guidance": {
                "type": "locationPointing",
                "target_strip": "coast",
                "point_axis_B": [0, 0, 1],
            },
            "control": {"type": "mrpPD"},
        },
    )
    built = ScenarioRunner(validate_scenario(scenario(sat, strip=[strip]))).run().built
    modules = built.context.modules_by_tag
    sigma_rn = np.array(modules["sat_locationPointing"].attRefOutMsg.read().sigma_RN)
    target = np.array(modules["strip_coast"].currentStripStateOutMsg.read().r_LN_N)
    position = np.array(built.context.bundles["sat"].sc.scStateOutMsg.read().r_BN_N)
    line = (target - position) / np.linalg.norm(target - position)
    axis = mrp_to_dcm(sigma_rn).T @ np.array([0.0, 0.0, 1.0])
    angle = math.degrees(math.acos(np.clip(axis @ line, -1, 1)))
    assert angle < 0.5, f"expected +z on the target within 0.5 deg, saw {angle:.2f}"


def mrp_to_dcm(sigma: np.ndarray) -> np.ndarray:
    """The DCM [RN] of the MRP ``sigma``."""
    s2 = sigma @ sigma
    tilde = np.array(
        [[0, -sigma[2], sigma[1]], [sigma[2], 0, -sigma[0]], [-sigma[1], sigma[0], 0]]
    )
    return np.eye(3) + (8 * tilde @ tilde - 4 * (1 - s2) * tilde) / (1 + s2) ** 2


def test_ground_mapping_sees_the_points_under_a_nadir_instrument():
    """Of a grid around the sub-vehicle point, only the middle is in the cone."""
    sat = vehicle(
        "sat",
        attitude={"initial": {"sigma_BN": [0.0, 0.0, 0.0]}},
        ground_mapping={
            "grid": {"lat": [-4.0, 4.0], "long": [-4.0, 4.0], "step_deg": 4.0},
            "boresight_B": [-1.0, 0.0, 0.0],
            "half_angle_deg": 20.0,
        },
    )
    frames = run(scenario(sat, duration=2.0))
    seen = {
        index: frames[f"sat.mapping.{index}"]["hasAccess"].iloc[-1]
        for index in range(9)
    }
    assert seen == {i: int(i == 4) for i in range(9)}, (
        f"expected only the centre point (index 4) in view, saw {seen}"
    )


def test_ground_mapping_takes_listed_points_before_the_grid():
    sat = vehicle(
        "sat",
        ground_mapping={
            "points": [{"lat": 10.0, "long": 10.0}],
            "grid": {"lat": [0.0, 0.0], "long": [0.0, 1.0], "step_deg": 1.0},
        },
    )
    frames = run(scenario(sat, duration=2.0))
    names = sorted(k for k in frames if k.startswith("sat.mapping."))
    assert names == ["sat.mapping.0", "sat.mapping.1", "sat.mapping.2"], names


@pytest.mark.parametrize(
    ("angle", "visible"),
    [(30.0, True), (180.0, False)],
)
def test_vehicle_access_is_blocked_by_the_earth(angle, visible):
    """A vehicle 30 deg along the orbit is in sight; one opposite is behind Earth."""
    lead = vehicle("lead", vehicle_access=[{"vehicles": ["trail"]}])
    frames = run(scenario(lead, vehicle("trail", angle), duration=2.0))
    access = frames["lead.access.trail"]["hasAccess"].iloc[-1]
    assert access == int(visible), f"expected access {int(visible)}, saw {access}"


def test_vehicle_access_honours_the_sensor_cone():
    """The other vehicle ahead along +y is inside a +y cone and outside a -y one."""
    ahead, behind = (
        {"name": name, "vehicles": ["trail"], "boresight_B": axis, "half_angle_deg": 30}
        for name, axis in (("ahead", [0, 1, 0]), ("behind", [0, -1, 0]))
    )
    lead = vehicle(
        "lead",
        attitude={"initial": {"sigma_BN": [0.0, 0.0, 0.0]}},
        vehicle_access=[ahead, behind],
    )
    frames = run(scenario(lead, vehicle("trail", 2.0), duration=2.0))
    seen = (
        frames["lead.ahead.trail"]["hasAccess"].iloc[-1],
        frames["lead.behind.trail"]["hasAccess"].iloc[-1],
    )
    assert seen == (1, 0), f"expected (ahead 1, behind 0), saw {seen}"


@pytest.mark.parametrize(
    ("sat_extra", "root", "message"),
    [
        ({"strips": ["nowhere"]}, {}, "not \\[\\[strip\\]\\] names"),
        ({"vehicle_access": [{"vehicles": ["sat"]}]}, {}, "not other"),
        ({"vehicle_access": [{"vehicles": ["ghost"]}]}, {}, "not other"),
        (
            {"vehicle_access": [{"vehicles": ["x"], "boresight_B": [1, 0, 0]}]},
            {},
            "go together",
        ),
        (
            {"vehicle_access": [{"vehicles": ["x"], "sun_half_angle_deg": 30}]},
            {},
            "boresight_B, which is unset",
        ),
        ({"ground_mapping": {}}, {}, "needs points, a grid"),
        (
            {
                "ground_mapping": {
                    "grid": {"lat": [-90, 90], "long": [-180, 180], "step_deg": 1}
                }
            },
            {},
            "at most 1000",
        ),
        (
            {
                "ground_mapping": {
                    "grid": {"lat": [5, -5], "long": [0, 1], "step_deg": 1}
                }
            },
            {},
            "low, high",
        ),
        (
            {
                "fsw": {
                    "guidance": {"type": "locationPointing", "target_strip": "nowhere"}
                }
            },
            {},
            "target_strip 'nowhere'",
        ),
    ],
)
def test_coverage_refusals(sat_extra, root, message):
    """Each malformed coverage setup is refused with the reason."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(scenario(vehicle("sat", **sat_extra), **root))
