"""Formation control: spacecraftPointing, hillToAttRef, inertialCartFeedback,
etSphericalControl and spacecraftReconfig."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import orbitalMotion as om

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU = 3.986004418e14
LEO = 7.0e6
GEO = 42164.0e3
WHEELS = {
    "type": "reactionWheels",
    "inertia": 0.05,
    "wheels": [{"direction_B": list(axis)} for axis in np.identity(3)],
}


def craft(name: str, position: list[float], radius: float, **fields: Any) -> dict:
    """A 100 kg vehicle on a circular equatorial orbit of ``radius``."""
    speed = math.sqrt(MU / radius)
    vehicle = {
        "name": name,
        "hub": {"mass": 100.0, "inertia": {"ixx": 100, "iyy": 100, "izz": 100}},
        "orbit": {
            "type": "rv",
            "rv": {"position": position, "velocity": [0.0, speed, 0.0]},
        },
        "logging": {"state": {"sample_time": 10.0}},
    }
    vehicle.update(fields)
    return vehicle


def run(spacecraft: list[dict], duration: float, dt: float = 1.0) -> dict:
    """Run the vehicles about Earth for ``duration`` seconds."""
    doc = {
        "simulation": {"duration": duration, "dt": {"dynamics": dt, "fsw": dt}},
        "world": {"central_body": "earth"},
        "spacecraft": spacecraft,
    }
    return ScenarioRunner(validate_scenario(doc)).run().frames


def column(frame: Any, name: str) -> np.ndarray:
    """The three components of ``name`` as an N x 3 array."""
    return frame[[f"{name}[{i}]" for i in range(3)]].to_numpy(float)


def test_spacecraft_pointing_turns_the_body_axis_onto_the_other_vehicle() -> None:
    """The deputy's +x axis settles on the line to the chief."""
    chief = craft("chief", [LEO, 0.0, 0.0], LEO)
    deputy = craft(
        "deputy",
        [LEO, -200.0, 50.0],
        LEO,
        effectors=[WHEELS],
        fsw={
            "guidance": {"type": "spacecraftPointing", "target": "chief"},
            "control": {"type": "mrpFeedback"},
        },
    )
    frames = run([chief, deputy], 600.0)
    end = frames["deputy.state"].iloc[-1:]
    line = (
        column(frames["chief.state"].iloc[-1:], "r_BN_N")[0] - column(end, "r_BN_N")[0]
    )
    axis = rbk.MRP2C(column(end, "sigma_BN")[0]).T @ [1.0, 0.0, 0.0]
    error = math.degrees(math.acos(np.clip(axis @ line / np.linalg.norm(line), -1, 1)))
    assert error < 0.1, f"+x is {error:.3f} deg off the line to the chief"


@pytest.mark.parametrize(
    ("gain", "limited"), [(1.0e-3, False), (1.0e-1, True)], ids=["linear", "limited"]
)
def test_hill_to_att_ref_offsets_the_attitude_by_the_relative_state(
    gain: float, limited: bool
) -> None:
    """The deputy holds sigma_R0N plus the gain times its Hill state, clamped."""
    base = [0.1, 0.0, 0.0]
    matrix = [[gain, 0, 0, 0, 0, 0], [0, gain, 0, 0, 0, 0], [0] * 6]
    chief = craft("chief", [LEO, 0.0, 0.0], LEO)
    deputy = craft(
        "deputy",
        [LEO + 100.0, -50.0, 0.0],
        LEO,
        effectors=[WHEELS],
        fsw={
            "guidance": {
                "type": "hillToAttRef",
                "chief": "chief",
                "gain": matrix,
                "sigma_R0N": base,
            },
            "control": {"type": "mrpFeedback"},
        },
    )
    frames = run([chief, deputy], 300.0)
    hill = frames["deputy.hill_state"].iloc[-1]
    state = np.array(
        [hill[f"r_DC_H[{i}]"] for i in range(3)]
        + [hill[f"v_DC_H[{i}]"] for i in range(3)]
    )
    offset = np.clip(np.array(matrix) @ state, -0.2, 0.2)
    assert (np.abs(offset[:2]) == 0.2).all() == limited, f"offset {offset}"
    expected = rbk.addMRP(np.array(base), offset)
    sigma = column(frames["deputy.state"].iloc[-1:], "sigma_BN")[0]
    # The reference carries no rate, so the attitude trails a drifting state.
    assert np.allclose(sigma, expected, atol=5e-3), (
        f"attitude {sigma}, expected {expected}"
    )


def test_inertial_cart_feedback_holds_the_offset_from_its_target() -> None:
    """The deputy closes from 50 m away onto 100 m radial of the chief."""
    chief = craft("chief", [LEO, 0.0, 0.0], LEO)
    deputy = craft(
        "deputy",
        [LEO + 50.0, 20.0, 0.0],
        LEO,
        fsw={
            "translation": {
                "type": "inertialCartFeedback",
                "target": "chief",
                "offset_N": [100.0, 0.0, 0.0],
            }
        },
    )
    frames = run([chief, deputy], 300.0)
    gap = (
        column(frames["deputy.state"].iloc[-1:], "r_BN_N")[0]
        - column(frames["chief.state"].iloc[-1:], "r_BN_N")[0]
    )
    assert np.allclose(gap, [100.0, 0.0, 0.0], atol=0.1), f"offset {gap}"
    assert "deputy.formation_force" in frames


def charged(
    name: str,
    position: list[float],
    mass: float,
    radius: float,
    volts: float,
    **fields: Any,
) -> dict:
    """A charged GEO vehicle: one sphere at the body origin."""
    vehicle = craft(
        name,
        position,
        GEO,
        charging={
            "spheres": [{"radius": radius, "position_B": [0.0, 0.0, 0.0]}],
            "voltage": volts,
        },
        **fields,
    )
    vehicle["hub"]["mass"] = mass
    return vehicle


def test_the_electrostatic_tractor_holds_its_separation_from_the_debris() -> None:
    """The servicer closes from 40 m to 30 m off the debris and stays there."""
    debris = charged("debris", [GEO, 0.0, 0.0], 2000.0, 4.0, -25000.0)
    servicer = charged(
        "servicer",
        [GEO + 40.0, 0.0, 0.0],
        500.0,
        5.0,
        25000.0,
        fsw={
            "translation": {
                "type": "etSphericalControl",
                "debris": "debris",
                "distance_m": 30.0,
            }
        },
    )
    frames = run([debris, servicer], 3 * 3600.0, dt=10.0)
    gap = column(frames["servicer.state"], "r_BN_N") - column(
        frames["debris.state"], "r_BN_N"
    )
    separation = np.linalg.norm(gap, axis=1)
    assert abs(separation[-1] - 30.0) < 0.1, f"separation {separation[-1]:.2f} m"
    pull = column(
        frames["servicer.electrostatic_force"].iloc[-1:], "forceRequestInertial"
    )
    assert np.linalg.norm(pull) > 1e-3, "the servicer feels no electrostatic force"


def _anomaly(mean: float, e: float) -> float:
    """The true anomaly [deg] at ``mean`` [rad]."""
    return math.degrees(om.E2f(om.M2E(mean, e), e))


def _elements(frame: Any, row: int) -> np.ndarray:
    """Classic elements at ``row``, mean anomaly last."""
    o = om.rv2elem(MU, column(frame, "r_BN_N")[row], column(frame, "v_BN_N")[row])
    f, e = float(o.f), float(o.e)  # ty: ignore
    mean = om.E2M(om.f2E(f, e), e)
    return np.array([o.a, e, o.i, o.Omega, o.omega, mean])


def test_reconfiguration_burns_reach_the_target_element_difference() -> None:
    """Basilisk's reconfiguration example reaches its target in one orbit."""
    a, e, mean = 11000e3, 0.4, math.radians(40.0)
    hub = {"mass": 500.0, "inertia": {"ixx": 900, "iyy": 800, "izz": 600}}
    chief = {
        "name": "chief",
        "hub": hub,
        "orbit": {
            "type": "elements",
            "elements": {
                "a": a,
                "e": e,
                "i": 60.0,
                "raan": 90.0,
                "omega": 60.0,
                "trueAnomaly": _anomaly(mean, e),
            },
        },
        "logging": {"state": {"sample_time": 60.0}},
    }
    deputy = {
        "name": "deputy",
        "hub": hub,
        "orbit": {
            "type": "elements",
            "elements": {
                "a": a * 1.0003,
                "e": e - 0.0002,
                "i": 60.0 + math.degrees(1e-4),
                "raan": 90.0 + math.degrees(4e-4),
                "omega": 60.0 - math.degrees(1e-4),
                "trueAnomaly": _anomaly(mean + 0.0002, e - 0.0002),
            },
        },
        "logging": {"state": {"sample_time": 60.0}},
        "effectors": [
            {
                "type": "thrusters",
                "thrusters": [
                    {
                        "model": "MOOG_Monarc_22_6",
                        "position_B": [0.0, 0.0, 0.0],
                        "direction_B": [1.0, 1.0, 1.0],
                    }
                    for _ in range(2)
                ],
            }
        ],
        "fsw": {
            "guidance": {"type": "inertial3D", "sigma_R0N": [1.0, 0.0, 0.0]},
            "control": {"type": "mrpFeedback", "k": 10.0, "p": 50.0},
            "translation": {
                "type": "spacecraftReconfig",
                "chief": "chief",
                "target_difference": [0.0, 1e-4, 2e-4, -1e-4, -2e-4, -3e-4],
                "slew_s": 400.0,
            },
        },
    }
    period = 2 * math.pi * math.sqrt(a**3 / MU)
    doc = {
        "simulation": {
            "duration": round(1.2 * period),
            "dt": {"dynamics": 2.0, "fsw": 2.0},
        },
        "world": {"central_body": "earth"},
        "spacecraft": [chief, deputy],
    }
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    chief_oe = _elements(frames["chief.state"], -1)
    difference = _elements(frames["deputy.state"], -1) - chief_oe
    difference[0] /= chief_oe[0]
    # The mean anomaly drifts with any residual semi-major axis difference.
    assert np.allclose(difference[:5] * 1e4, [0, 1, 2, -1, -2], atol=0.25), (
        f"element difference x1e4 {np.round(difference * 1e4, 3)}"
    )


def _pair(deputy_fsw: dict, **deputy: Any) -> dict:
    """A chief and a deputy flying ``deputy_fsw``."""
    chief = craft("chief", [LEO, 0.0, 0.0], LEO)
    return {
        "spacecraft": [
            chief,
            craft("deputy", [LEO + 50.0, 0.0, 0.0], LEO, fsw=deputy_fsw, **deputy),
        ]
    }


@pytest.mark.parametrize(
    ("fsw", "deputy", "message"),
    [
        (
            {"guidance": {"type": "spacecraftPointing", "target": "deputy"}},
            {},
            "spacecraftPointing target 'deputy' is not another",
        ),
        (
            {
                "guidance": {
                    "type": "hillToAttRef",
                    "chief": "nobody",
                    "gain": [[0] * 6] * 3,
                }
            },
            {},
            "hillToAttRef chief 'nobody' is not another",
        ),
        (
            {
                "guidance": {
                    "type": "hillToAttRef",
                    "chief": "chief",
                    "gain": [[0] * 6] * 2,
                }
            },
            {},
            "hillToAttRef gain is 3 rows of 6",
        ),
        (
            {"translation": {"type": "inertialCartFeedback", "target": "ghost"}},
            {},
            "inertialCartFeedback target 'ghost' is not another",
        ),
        (
            {
                "translation": {
                    "type": "etSphericalControl",
                    "debris": "chief",
                    "distance_m": 30.0,
                }
            },
            {},
            "etSphericalControl needs \\[spacecraft.charging\\] on it and on its "
            "debris",
        ),
        (
            {
                "translation": {
                    "type": "spacecraftReconfig",
                    "chief": "chief",
                    "target_difference": [0.0] * 6,
                }
            },
            {},
            "spacecraftReconfig fires thrusters",
        ),
        (
            {
                "control": {"type": "mrpFeedback"},
                "translation": {
                    "type": "spacecraftReconfig",
                    "chief": "chief",
                    "target_difference": [0.0] * 6,
                },
            },
            {
                "effectors": [
                    {
                        "type": "thrusters",
                        "thrusters": [
                            {
                                "direction_B": [1, 0, 0],
                                "position_B": [0, 0, 0],
                                "max_thrust": 1.0,
                            }
                        ],
                    }
                ]
            },
            "spacecraftReconfig turns the vehicle through one reference guidance",
        ),
    ],
    ids=[
        "pointing-at-itself",
        "unknown-chief",
        "gain-shape",
        "unknown-target",
        "uncharged-tractor",
        "reconfig-without-thrusters",
        "reconfig-without-guidance",
    ],
)
def test_a_formation_law_the_scenario_cannot_fly_is_refused(
    fsw: dict, deputy: dict, message: str
) -> None:
    """Each formation law names what it is missing at load time."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(_pair(fsw, **deputy))
