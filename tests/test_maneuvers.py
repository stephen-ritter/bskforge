#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Lambert transfers, impulses and mean-element formation control."""

from __future__ import annotations

import math
import re
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import orbitalMotion as om

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU = 3.986004418e14
R_EARTH = 6378e3
A_TRANSFER = 1.0e7
PERIOD = 2 * math.pi * math.sqrt(A_TRANSFER**3 / MU)
BURN = round(PERIOD / 4 / 10) * 10
ARRIVE = round(PERIOD / 2 / 10) * 10
TARGET = [-(R_EARTH + 200e3), 0.0, 0.0]
DT = 1.0


def vehicle(name: str, **extra: Any) -> dict:
    """A vehicle on Basilisk's Lambert example orbit, recorded every step."""
    return {
        "name": name,
        "orbit": {
            "type": "elements",
            "elements": {
                "a": A_TRANSFER,
                "e": 0.001,
                "i": 5.0,
                "raan": 10.0,
                "omega": 10.0,
                "trueAnomaly": 10.0,
            },
        },
        "logging": {"state": {"sample_time": DT}},
        **extra,
    }


def scenario(*vehicles: dict, duration: float, fsw_dt: float = 10.0) -> dict:
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": DT, "fsw": fsw_dt}},
        "world": {"central_body": "earth"},
        "spacecraft": list(vehicles),
    }


def lambert(**extra: Any) -> dict:
    return {
        "type": "lambert",
        "name": "drop",
        "at": BURN,
        "arrive": ARRIVE,
        "target_N": TARGET,
        "max_miss_m": 500.0,
        "min_radius_m": R_EARTH,
        **extra,
    }


def run(doc: dict) -> dict[str, Any]:
    return ScenarioRunner(validate_scenario(doc)).run().frames


def state_at(frames: dict, vehicle_name: str, seconds: float) -> tuple:
    """r_BN_N and v_BN_N at ``seconds``."""
    states = frames[f"{vehicle_name}.state"]
    row = states.iloc[int(np.argmin(np.abs(states["time"] - seconds)))]
    r = np.array([row[f"r_BN_N[{i}]"] for i in range(3)])
    v = np.array([row[f"v_BN_N[{i}]"] for i in range(3)])
    return r, v


def applied(frames: dict, key: str) -> tuple[np.ndarray, float]:
    """The burn recorded on ``key`` and its start time [s]."""
    burns = frames[key]
    fired = burns[burns["burnStartTime"] > 0]
    assert len(fired), f"{key} should record a burn, recorded none"
    row = fired.iloc[-1]
    dv = np.array([row[f"dvInrtlCmd[{i}]"] for i in range(3)])
    return dv, row["burnStartTime"] / 1e9


def test_a_lambert_transfer_reaches_its_target_at_the_arrival_time():
    """The validated burn at ``at`` puts the vehicle on ``target_N`` at ``arrive``."""
    frames = run(scenario(vehicle("sat", maneuvers=[lambert()]), duration=ARRIVE + 10))
    r, _ = state_at(frames, "sat", ARRIVE)
    miss = float(np.linalg.norm(r - TARGET))
    assert miss < 1.0, f"arrival should be within 1 m of the target, missed by {miss}"
    dv, start = applied(frames, "sat.drop.burn")
    assert start == BURN, f"burn should start at {BURN} s, started at {start}"
    assert np.linalg.norm(dv) > 100.0, f"the transfer needs a burn, got {dv}"
    validation = frames["sat.drop.validation"]
    assert not validation["failedValidLambert"].iloc[-1], "Lambert solution invalid"


def test_an_arrival_velocity_adds_a_second_burn_that_matches_it():
    """lambertSecondDV's burn at ``arrive`` leaves the wanted velocity."""
    wanted = [0.0, -7500.0, 500.0]
    frames = run(
        scenario(
            vehicle("sat", maneuvers=[lambert(arrival_velocity_N=wanted)]),
            duration=ARRIVE + 10,
        )
    )
    _, v_before = state_at(frames, "sat", ARRIVE)
    dv, start = applied(frames, "sat.drop_arrival.burn")
    assert start == ARRIVE, f"second burn should start at {ARRIVE} s, got {start}"
    after = v_before + dv
    assert np.allclose(after, wanted, atol=0.01), (
        f"velocity after arrival should be {wanted}, got {after}"
    )


@pytest.mark.parametrize("frame", ["inertial", "hill", "body"])
def test_an_impulse_changes_the_velocity_by_its_vector(frame: str):
    """The velocity jump at ``at`` is ``dv`` turned from its frame into inertial."""
    doc = scenario(
        vehicle(
            "sat",
            attitude={"initial": {"sigma_BN": [0.1, -0.2, 0.3]}},
            maneuvers=[
                {
                    "type": "impulse",
                    "name": "kick",
                    "at": 20.0,
                    "dv": [1.0, 2.0, 3.0],
                    "frame": frame,
                }
            ],
        ),
        duration=40.0,
    )
    frames = run(doc)
    r, v = state_at(frames, "sat", 20.0)
    if frame == "hill":
        radial = r / np.linalg.norm(r)
        normal = np.cross(r, v) / np.linalg.norm(np.cross(r, v))
        expected = np.column_stack((radial, np.cross(normal, radial), normal)) @ [
            1,
            2,
            3,
        ]
    elif frame == "body":
        expected = rbk.MRP2C(np.array([0.1, -0.2, 0.3])).T @ [1, 2, 3]
    else:
        expected = np.array([1.0, 2.0, 3.0])
    dv, start = applied(frames, "sat.kick.burn")
    assert start == 20.0, f"impulse should start at 20 s, got {start}"
    assert np.allclose(dv, expected, atol=1e-9), (
        f"{frame} impulse should be {expected} inertial, got {dv}"
    )
    _, v_after = state_at(frames, "sat", 20.0 + DT)
    gravity_step = -MU * r / np.linalg.norm(r) ** 3 * DT
    jump = v_after - v - gravity_step
    assert np.allclose(jump, expected, atol=0.01), (
        f"velocity should jump by {expected} besides gravity, jumped by {jump}"
    )


def test_mean_element_feedback_settles_on_the_wanted_difference():
    """meanOEFeedback drives the deputy to the target mean-element difference."""
    oe = om.ClassicElements()
    oe.a, oe.e, oe.i = 11000e3, 0.4, math.radians(10)
    oe.Omega, oe.omega, oe.f = 0.0, math.radians(70), 0.0
    r1, v1 = om.elem2rv(MU, oe)
    oe2 = om.ClassicElements()
    oe2.a, oe2.e, oe2.i = oe.a * (1 + 1e-4), oe.e + 2e-4, oe.i - 3e-4
    oe2.Omega, oe2.omega = oe.Omega + 4e-4, oe.omega + 5e-4
    oe2.f = om.E2f(om.M2E(6e-4, oe2.e), oe2.e)
    r2, v2 = om.elem2rv(MU, oe2)
    wanted = [0.0, 0.0, 0.0, 3e-4, 2e-4, 1e-4]

    def member(name: str, r: Any, v: Any, **extra: Any) -> dict:
        return {
            "name": name,
            "hub": {"mass": 500.0},
            "orbit": {"type": "rv", "rv": {"position": list(r), "velocity": list(v)}},
            **extra,
        }

    doc = {
        "simulation": {
            "duration": 40 * 2 * math.pi * math.sqrt(oe.a**3 / MU),
            "dt": {"dynamics": 15.0, "fsw": 15.0},
        },
        "world": {
            "central_body": "earth",
            "gravities": [{"name": "earth", "central": True, "grav_order": 2}],
        },
        "spacecraft": [
            member("chief", r1, v1),
            member(
                "deputy",
                r2,
                v2,
                fsw={
                    "translation": {
                        "type": "meanOEFeedback",
                        "target": "chief",
                        "target_difference": wanted,
                    }
                },
            ),
        ],
    }
    frames = run(doc)

    def mean_elements(name: str) -> Any:
        row = frames[f"{name}.state"].iloc[-1]
        r = np.array([row[f"r_BN_N[{i}]"] for i in range(3)])
        v = np.array([row[f"v_BN_N[{i}]"] for i in range(3)])
        mean = om.ClassicElements()
        om.clMeanOscMap(6378136.6, om.J2_EARTH, om.rv2elem(MU, r, v), mean, -1)
        return mean

    chief, deputy = mean_elements("chief"), mean_elements("deputy")

    def anomaly(e: Any) -> float:
        return om.E2M(om.f2E(e.f, e.e), e.e)

    seen = [
        (deputy.a - chief.a) / chief.a,
        deputy.e - chief.e,
        deputy.i - chief.i,
        deputy.Omega - chief.Omega,
        math.remainder(deputy.omega - chief.omega, 2 * math.pi),
        anomaly(deputy) - anomaly(chief),
    ]
    assert np.allclose(seen, wanted, atol=2e-5), (
        f"mean-element difference should be {wanted}, got {seen}"
    )
    assert "deputy.formation_force" in frames


@pytest.mark.parametrize(
    ("maneuvers", "message"),
    [
        ([lambert(arrive=BURN)], "comes after the burn"),
        (
            [
                {"type": "impulse", "name": "kick", "at": 1.0, "dv": [1, 0, 0]},
                {"type": "impulse", "name": "kick", "at": 2.0, "dv": [1, 0, 0]},
            ],
            "duplicate maneuver names",
        ),
    ],
)
def test_refuses_inconsistent_maneuvers(maneuvers: list, message: str):
    """Each refusal names the problem."""
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(
            scenario(vehicle("sat", maneuvers=maneuvers), duration=ARRIVE)
        )


@pytest.mark.parametrize("target", ["sat", "ghost"])
def test_mean_element_feedback_refuses_a_target_that_is_not_another_vehicle(
    target: str,
):
    """The target names a different [[spacecraft]]."""
    doc = scenario(
        vehicle(
            "sat",
            fsw={
                "translation": {
                    "type": "meanOEFeedback",
                    "target": target,
                    "target_difference": [0, 0, 0, 0, 0, 0],
                }
            },
        ),
        duration=10.0,
    )
    with pytest.raises(ConfigError, match="is not another"):
        validate_scenario(doc)


def thrusting(name: str, maneuver: dict, duration: float, **extra: Any) -> dict:
    """A 100 kg vehicle on wheels with a 10 N thruster along body +z."""
    speed = math.sqrt(MU / 7.0e6)
    craft = {
        "name": name,
        "hub": {"mass": 100.0, "inertia": {"ixx": 50.0, "iyy": 50.0, "izz": 50.0}},
        "orbit": {
            "type": "rv",
            "rv": {"position": [7.0e6, 0, 0], "velocity": [0, speed, 0]},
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
            },
            {
                "type": "thrusters",
                "thrusters": [
                    {"name": "main", "direction_B": [0, 0, 1], "max_thrust": 10.0}
                ],
            },
        ],
        "fsw": {"guidance": {"type": "inertial3D"}, "control": {"type": "mrpPD"}},
        "maneuvers": [maneuver],
        **extra,
    }
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.1, "fsw": 0.5}},
        "world": {"central_body": "earth"},
        "spacecraft": [craft],
    }


def test_a_thruster_burn_turns_to_the_burn_and_fires_until_delivered():
    """5 m/s on 10 N and 100 kg takes about 50 s along the thrust axis."""
    maneuver = {
        "type": "impulse",
        "name": "raise",
        "at": 300.0,
        "dv": [0.0, 5.0, 0.0],
        "frame": "hill",
        "execution": "thrusters",
        "slew_s": 200.0,
    }
    frames = run(thrusting("sat", maneuver, duration=420.0))
    status = frames["sat.raise.execution"]
    firing = status[status["burnExecuting"] == 1]["time"]
    assert firing.min() == pytest.approx(300.0, abs=1.0), firing.min()
    assert firing.max() - firing.min() == pytest.approx(50.0, abs=2.0), (
        f"burn should last about 50 s, lasted {firing.max() - firing.min()}"
    )
    assert status["burnComplete"].iloc[-1] == 1
    states = frames["sat.state"]

    def row(seconds: float) -> Any:
        return states.iloc[int(np.argmin(np.abs(states["time"] - seconds)))]

    before, after = row(299.0), row(360.0)
    delivered = [
        after[f"TotalAccumDVBdy[{i}]"] - before[f"TotalAccumDVBdy[{i}]"]
        for i in range(3)
    ]
    assert np.allclose(delivered, [0, 0, 5.0], atol=0.06), (
        f"5 m/s along body +z, delivered {delivered}"
    )
    mid = row(305.0)
    sigma = np.array([mid[f"sigma_BN[{i}]"] for i in range(3)])
    velocity = np.array([mid[f"v_BN_N[{i}]"] for i in range(3)])
    thrust_N = rbk.MRP2C(sigma).T @ [0, 0, 1]
    angle = math.degrees(math.acos(thrust_N @ velocity / np.linalg.norm(velocity)))
    assert angle < 3.0, f"thrust should point along-track, {angle} deg off"


def test_a_lambert_transfer_flies_on_thrusters():
    """A finite burn lands within 200 m of the impulsive plan's target."""
    radius = 7.0e6
    rate = math.sqrt(MU / radius**3)
    angle = rate * 1400.0
    target = [(radius + 2000) * math.cos(angle), (radius + 2000) * math.sin(angle), 0]
    maneuver = {
        "type": "lambert",
        "name": "hop",
        "at": 200.0,
        "arrive": 1400.0,
        "target_N": target,
        "execution": "thrusters",
        "slew_s": 150.0,
    }
    frames = run(thrusting("sat", maneuver, duration=1410.0))
    states = frames["sat.state"]
    row = states.iloc[int(np.argmin(np.abs(states["time"] - 1400.0)))]
    r = np.array([row[f"r_BN_N[{i}]"] for i in range(3)])
    miss = float(np.linalg.norm(r - target))
    assert miss < 200.0, f"thruster transfer should arrive within 200 m, missed {miss}"


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"effectors": []}, "declare a thrusters effector"),
        ({"fsw": {"guidance": {"type": "inertial3D"}}}, "and a controller"),
        ({"maneuver_thrusters": ["aux"]}, "names thrusters ['aux']"),
    ],
)
def test_a_thruster_burn_refuses_a_vehicle_that_cannot_fly_it(change, message):
    """Each refusal says what the burn is missing."""
    maneuver = {
        "type": "impulse",
        "name": "raise",
        "at": 100.0,
        "dv": [0, 1.0, 0],
        "execution": "thrusters",
        "thrusters": change.pop("maneuver_thrusters", []),
    }
    doc = thrusting("sat", maneuver, duration=10.0)
    doc["spacecraft"][0].update(change)
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(doc)
