"""Small-body navigation and waypoints: ``small_body_nav``, ``smallBodyWaypoint``."""

from __future__ import annotations

import math
import re
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import macros

from bskforge.build.fsw import ephem_for
from bskforge.build.small_body import hill_dcm
from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

#: Eros's spin period [s].
PERIOD_S = 18972.0
FIRST = np.array([-30000.0, 0.0, 0.0])
SECOND = np.array([0.0, 30000.0, 0.0])
SWITCH_S = 900.0
DURATION_S = 1800.0


def document(**fsw: Any) -> dict:
    """A probe 34 km from a point-mass Eros on its heliocentric orbit."""
    return {
        "simulation": {
            "name": "small-body",
            "duration": DURATION_S,
            "dt": {"dynamics": 1.0, "fsw": 1.0},
        },
        "world": {
            "central_body": "eros",
            "gravities": [
                {
                    "name": "eros",
                    "type": "custom",
                    "central": True,
                    "mu": 4.46275472004e5,
                    "radius": 16000.0,
                    "orbit": {
                        "a": 2.18160e11,
                        "e": 0.2227,
                        "i_deg": 10.829,
                        "raan_deg": 304.3,
                        "argp_deg": 178.9,
                        "f_deg": 10.0,
                    },
                    "rotation": {
                        "ra_deg": 11.369,
                        "dec_deg": 17.227,
                        "period_s": PERIOD_S,
                    },
                }
            ],
        },
        "spacecraft": [
            {
                "name": "probe",
                "hub": {
                    "mass": 500.0,
                    "inertia": {"ixx": 100.0, "iyy": 100.0, "izz": 100.0},
                },
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [34000.0, 0, 0], "velocity": [0, 3.623, 0]},
                },
                "fsw": fsw,
            }
        ],
    }


def waypoints() -> dict:
    return {
        "type": "smallBodyWaypoint",
        "body": "eros",
        "waypoints": [
            {"at": 0.0, "position_O": FIRST.tolist()},
            {"at": SWITCH_S, "position_O": SECOND.tolist()},
        ],
        "position_gain": 2.0e-3,
    }


def fly(**fsw: Any) -> SimpleNamespace:
    """Run, recording the Sun-centred truth and the filter's output each 60 s."""
    ctx = ScenarioRunner(validate_scenario(document(**fsw))).build().context
    bundle = ctx.bundles["probe"]
    view = bundle.fsw.get("small_body_view") or next(
        m for m in bundle.held if type(m).__name__ == "SunCentred"
    )
    period = macros.sec2nano(60.0)
    task = ctx.sim.TaskList[0].Name
    recorders = {
        "trans": view.transOutMsg.recorder(period),
        "body": view.bodyOutMsg.recorder(period),
    }
    nav = bundle.fsw.get("small_body_nav")
    if nav is not None:
        out = getattr(nav, "smallBodyNavOutMsg", None) or nav.smallBodyNavUKFOutMsg
        recorders["nav"] = out.recorder(period)
    for recorder in recorders.values():
        ctx.sim.AddModelToTask(task, recorder)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(DURATION_S))
    ctx.sim.ExecuteSimulation()
    times = recorders["trans"].times() * macros.NANO2SEC
    hill = []
    for i in range(len(times)):
        body = SimpleNamespace(
            r_BdyZero_N=recorders["body"].r_BdyZero_N[i],
            v_BdyZero_N=recorders["body"].v_BdyZero_N[i],
        )
        relative = recorders["trans"].r_BN_N[i] - body.r_BdyZero_N
        hill.append(hill_dcm(body) @ relative if i else np.full(3, np.nan))
    return SimpleNamespace(times=times, hill=np.array(hill), rec=recorders)


@pytest.fixture(scope="module")
def ekf_flight() -> SimpleNamespace:
    return fly(
        small_body_nav={"type": "smallBodyNavEKF", "body": "eros"},
        translation=waypoints(),
    )


def at(flight: SimpleNamespace, seconds: float) -> int:
    return int(np.argmin(np.abs(flight.times - seconds)))


def test_waypoints_draw_the_probe_to_each_point_in_turn(ekf_flight):
    """Distance to the active waypoint shrinks; the switch retargets the law."""
    hill = ekf_flight.hill

    def miss(seconds: float, point: np.ndarray) -> float:
        return float(np.linalg.norm(hill[at(ekf_flight, seconds)] - point))

    assert miss(SWITCH_S - 60, FIRST) < 0.5 * miss(60, FIRST), (
        f"first waypoint: {miss(60, FIRST):.0f} m at 60 s, "
        f"{miss(SWITCH_S - 60, FIRST):.0f} m before the switch"
    )
    assert miss(DURATION_S, SECOND) < 0.7 * miss(SWITCH_S, SECOND), (
        f"second waypoint: {miss(SWITCH_S, SECOND):.0f} m at the switch, "
        f"{miss(DURATION_S, SECOND):.0f} m at the end"
    )


def test_the_ekf_tracks_the_relative_position(ekf_flight):
    """The EKF's Hill-frame position stays within 50 m of the truth."""
    estimate = np.array(ekf_flight.rec["nav"].state)[1:, :3]
    error = np.linalg.norm(estimate - ekf_flight.hill[1:], axis=1)
    assert error.max() < 50.0, f"largest EKF position error {error.max():.1f} m"


def test_the_body_ephemeris_carries_its_spin(ekf_flight):
    """The body's rate is its spin about its pole, in its own frame."""
    omega = ekf_flight.rec["body"].omega_BN_B[-1]
    expected = 2 * math.pi / PERIOD_S
    assert np.allclose(omega, [0.0, 0.0, expected], atol=1e-9), (
        f"spin should be [0, 0, {expected:.3e}] rad/s, was {omega}"
    )


def test_the_ukf_tracks_the_range():
    """The UKF works in the body frame; its range matches the truth's."""
    flight = fly(small_body_nav={"type": "smallBodyNavUKF", "body": "eros"})
    estimate = np.linalg.norm(np.array(flight.rec["nav"].state)[1:, :3], axis=1)
    truth = np.linalg.norm(flight.hill[1:], axis=1)
    error = np.abs(estimate - truth).max()
    assert error < 50.0, f"largest UKF range error {error:.1f} m"


@pytest.mark.parametrize(
    ("fsw", "message"),
    [
        (
            {"small_body_nav": {"body": "eros", "process_noise": [1.0, 2.0]}},
            "smallBodyNavEKF takes 4 process_noise values, saw 2",
        ),
        (
            {
                "translation": {
                    **waypoints(),
                    "waypoints": [
                        {"at": 10.0, "position_O": [0, 0, 0]},
                        {"at": 5.0, "position_O": [0, 0, 0]},
                    ],
                }
            },
            "waypoints run in increasing time, saw [10.0, 5.0]",
        ),
    ],
)
def test_bad_small_body_settings_are_refused(fsw, message):
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(document(**fsw))


def test_a_waypoint_body_must_be_a_gravity_body():
    doc = document(translation={**waypoints(), "body": "bennu"})
    with pytest.raises(BuildError, match="'bennu'"):
        ScenarioRunner(validate_scenario(doc)).build()


def test_basilisk_still_leaves_the_ekf_body_ephemeris_at_the_origin() -> None:
    """``build/small_body.py`` feeds the waypoint law the measured body ephemeris.

    Basilisk 2.12.2's ``SmallBodyNavEKF`` copies its zeroed output over its
    input for the body's position and velocity. When this fails, the EKF's
    ``asteroidEphemerisOutMsg`` carries them: the law can read it instead.
    """
    ctx = (
        ScenarioRunner(
            validate_scenario(
                document(small_body_nav={"type": "smallBodyNavEKF", "body": "eros"})
            )
        )
        .build()
        .context
    )
    nav = ctx.bundles["probe"].fsw["small_body_nav"]
    recorder = nav.asteroidEphemerisOutMsg.recorder()
    ctx.sim.AddModelToTask(ctx.sim.TaskList[0].Name, recorder)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(3.0))
    ctx.sim.ExecuteSimulation()
    position = recorder.r_BdyZero_N[-1]
    assert np.allclose(position, 0.0), (
        f"the EKF's body ephemeris reads {position}: Basilisk fills it; subscribe "
        "the waypoint law to nav.asteroidEphemerisOutMsg"
    )


def test_a_lambert_arrival_matches_the_turning_surface():
    """``arrival_velocity_S = 0`` leaves the probe moving with the surface."""
    from Basilisk.utilities import RigidBodyKinematics as rbk

    target = [17320.5, 10000.0, 0.0]
    doc = document()
    doc["simulation"]["duration"] = 1210.0
    doc["spacecraft"][0]["maneuvers"] = [
        {
            "type": "lambert",
            "name": "descend",
            "at": 100.0,
            "arrive": 1200.0,
            "target_N": target,
            "max_miss_m": 100.0,
            "min_radius_m": 10000.0,
            "arrival_velocity_S": [0.0, 0.0, 0.0],
        }
    ]
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    ephemeris = ephem_for(ctx, "eros", "test").recorder()
    state = ctx.bundles["probe"].sc.scStateOutMsg.recorder()
    for recorder in (ephemeris, state):
        ctx.sim.AddModelToTask(ctx.sim.TaskList[0].Name, recorder)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(1205.0))
    ctx.sim.ExecuteSimulation()
    position = state.r_BN_N[-1]
    miss = np.linalg.norm(position - target)
    assert miss < 100.0, f"probe should reach the target, missed by {miss:.1f} m"
    dcm_an = rbk.MRP2C(ephemeris.sigma_BN[-1])
    spin_N = dcm_an.T @ ephemeris.omega_BN_B[-1]
    surface = np.cross(spin_N, position)
    slip = np.linalg.norm(state.v_BN_N[-1] - surface)
    assert slip < 0.05, (
        f"probe should move with the surface at {surface}, moves at "
        f"{state.v_BN_N[-1]} ({slip:.3f} m/s apart)"
    )


def test_a_lambert_takes_one_arrival_velocity():
    doc = document()
    doc["spacecraft"][0]["maneuvers"] = [
        {
            "type": "lambert",
            "name": "descend",
            "at": 100.0,
            "arrive": 1200.0,
            "target_N": [17320.5, 10000.0, 0.0],
            "arrival_velocity_N": [0.0, 0.0, 0.0],
            "arrival_velocity_S": [0.0, 0.0, 0.0],
        }
    ]
    with pytest.raises(ConfigError, match="arrival_velocity_N or arrival_velocity_S"):
        validate_scenario(doc)
