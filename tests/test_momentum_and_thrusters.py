"""Momentum management and thruster mapping: ``mtbMomentumManagement``,
``mtbFeedforward``, ``thrustRWDesat``, ``thrFiringRemainder`` and
``forceTorqueThrForceMapping``."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest

from bskforge.build import build_scenario
from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU = 3.986004418e14
SMALL_WHEEL_JS = 0.002
BARS = [
    [0.577, 0.577, 0.577],
    [-0.577, 0.577, -0.577],
    [-0.577, -0.577, 0.577],
    [0.577, -0.577, -0.577],
]
ATTITUDE = {
    "estimator": {"type": "simpleNav"},
    "guidance": {"type": "inertial3D"},
    "control": {"type": "mrpFeedback", "k": 3.5, "p": 30.0},
}


def mtb_sat(management: dict, **fsw: Any) -> dict:
    """A 100 kg bus with loaded small wheels and four torque bars."""
    return {
        "name": "sc1",
        "hub": {"mass": 100.0, "inertia": {"ixx": 100.0, "iyy": 90.0, "izz": 80.0}},
        "orbit": {"type": "elements", "elements": {"a": 6871e3}},
        "attitude": {"initial": {"sigma_BN": [0.02, -0.02, 0.01]}},
        "effectors": [
            {
                "type": "reactionWheels",
                "inertia": SMALL_WHEEL_JS,
                "wheels": [
                    {"direction_B": axis, "initial_speed": rpm, "max_torque": 0.01}
                    for axis, rpm in zip(
                        ([1, 0, 0], [0, 1, 0], [0, 0, 1]),
                        (3000.0, 2500.0, -2000.0),
                        strict=True,
                    )
                ],
            },
            {
                "type": "mtb",
                "bars": [{"direction_B": d, "max_dipole": 50.0} for d in BARS],
            },
        ],
        "fsw": ATTITUDE
        | {"allocation": {"type": "rwMotorTorque"}, "momentum_management": management}
        | fsw,
    }


def run(spacecraft: list[dict], duration: float, dt: float = 0.5) -> dict:
    """Run the vehicles in a centred-dipole field for ``duration`` seconds."""
    doc = {
        "simulation": {"duration": duration, "dt": {"dynamics": dt, "fsw": 1.0}},
        "environment": {"magnetic_field": {"type": "centered_dipole"}},
        "spacecraft": spacecraft,
    }
    return ScenarioRunner(validate_scenario(doc)).run().frames


def speeds(frames: dict, vehicle: str = "sc1") -> np.ndarray:
    """Wheel speeds [rad/s], one row per sample."""
    wheels = frames[f"{vehicle}.rw_speeds"]
    return wheels[[f"wheelSpeeds[{i}]" for i in range(3)]].to_numpy(float)


def attitude_error(frames: dict, vehicle: str = "sc1") -> float:
    """The final MRP magnitude against the identity reference."""
    state = frames[f"{vehicle}.state"]
    return float(np.linalg.norm(state[[f"sigma_BN[{i}]" for i in range(3)]].iloc[-1]))


def test_mtb_momentum_management_unloads_the_wheels() -> None:
    """The bars bleed the wheels' momentum while the wheels hold the attitude."""
    frames = run([mtb_sat({"type": "mtbMomentumManagement", "gain": 0.003})], 1800.0)
    momentum = np.linalg.norm(speeds(frames) * SMALL_WHEEL_JS, axis=1)
    assert momentum[-1] < 0.6 * momentum[0], (
        f"momentum {momentum[0]:.3f} -> {momentum[-1]:.3f} N*m*s"
    )
    assert attitude_error(frames) < 1e-3
    assert "sc1.mtb_cmds" in frames


def test_mtb_momentum_management_drives_the_wheels_to_their_targets() -> None:
    """With target speeds the wheels close more than half their distance in an hour."""
    targets = np.array([1000.0, 1000.0, 1000.0])
    frames = run(
        [
            mtb_sat(
                {
                    "type": "mtbMomentumManagement",
                    "gain": 0.003,
                    "target_speeds_rpm": targets.tolist(),
                }
            )
        ],
        3600.0,
    )
    rpm = speeds(frames) * 60.0 / (2 * math.pi)
    start, end = np.abs(rpm[0] - targets).sum(), np.abs(rpm[-1] - targets).sum()
    assert end < 0.5 * start, f"distance to targets {start:.0f} -> {end:.0f} rpm"


def test_mtb_feedforward_keeps_the_bars_torque_off_the_attitude() -> None:
    """Taking the bars' torque out of the wheel command steadies the pointing."""
    simple = {"type": "mtbMomentumManagementSimple", "kp": 0.003}
    plain = attitude_error(run([mtb_sat(simple)], 1800.0))
    fed = attitude_error(run([mtb_sat(simple | {"feedforward": True})], 1800.0))
    assert fed < 0.1 * plain, f"attitude error {fed:.2e} fed forward, {plain:.2e} not"


def cube_thrusters() -> dict:
    """Twelve 1 N thrusters, two tangential pairs on each face of a 2 m cube."""
    devices = []
    for axis in range(3):
        for side in (1.0, -1.0):
            for across in ((axis + 1) % 3, (axis + 2) % 3):
                for sense in (1.0, -1.0):
                    position, direction = [0.0] * 3, [0.0] * 3
                    position[axis], direction[across] = side, sense
                    devices.append(
                        {
                            "direction_B": direction,
                            "position_B": position,
                            "max_thrust": 1.0,
                        }
                    )
    return {"type": "thrusters", "thrusters": devices}


def leo(name: str, position: list[float], fsw: dict, effectors: list[dict]) -> dict:
    """A 500 kg vehicle on a circular 7000 km orbit."""
    return {
        "name": name,
        "hub": {"mass": 500.0, "inertia": {"ixx": 500, "iyy": 500, "izz": 500}},
        "orbit": {
            "type": "rv",
            "rv": {"position": position, "velocity": [0, math.sqrt(MU / 7e6), 0]},
        },
        "attitude": {"initial": {"sigma_BN": [0.05, -0.05, 0.02]}},
        "effectors": effectors,
        "fsw": fsw,
    }


def test_thrust_rw_desat_fires_the_wheel_momentum_away() -> None:
    """Thruster pulses take the loaded wheels below a fifth of their momentum."""
    wheels = {
        "type": "reactionWheels",
        "inertia": 0.2,
        "wheels": [
            {"direction_B": axis, "initial_speed": rpm, "max_torque": 1.0}
            for axis, rpm in zip(
                ([1, 0, 0], [0, 1, 0], [0, 0, 1]),
                (3000.0, -2500.0, 2000.0),
                strict=True,
            )
        ],
    }
    fsw = ATTITUDE | {
        "allocation": {"type": "rwMotorTorque"},
        "momentum_management": {
            "type": "thrustRWDesat",
            "threshold": 1.0,
            "firing_period_s": 5.0,
            "max_firing_s": 2.0,
        },
    }
    frames = run([leo("sc1", [7e6, 0, 0], fsw, [wheels, cube_thrusters()])], 900.0, 0.2)
    momentum = np.linalg.norm(speeds(frames) * 0.2, axis=1)
    assert momentum[-1] < 0.2 * momentum[0], (
        f"momentum {momentum[0]:.1f} -> {momentum[-1]:.1f} N*m*s"
    )


def test_remainder_firing_settles_the_attitude_on_thrusters() -> None:
    """thrFiringRemainder carries each on-time's remainder and settles the slew."""
    fsw = ATTITUDE | {
        "allocation": {
            "type": "thrusterTorque",
            "firing": "remainder",
            "min_fire_time": 0.02,
        }
    }
    frames = run([leo("sc1", [7e6, 0, 0], fsw, [cube_thrusters()])], 300.0, 0.2)
    assert attitude_error(frames) < 1e-3, f"attitude error {attitude_error(frames):.2e}"


def carried(**allocation: Any) -> dict:
    """A chief and a deputy holding 100 m from it on thrusters alone."""
    deputy_fsw = ATTITUDE | {
        "allocation": {
            "type": "thrusterTorque",
            "firing": "remainder",
            "min_fire_time": 0.02,
            "carry_force": True,
        }
        | allocation,
        "translation": {
            "type": "inertialCartFeedback",
            "target": "chief",
            "offset_N": [100.0, 0.0, 0.0],
        },
    }
    return {
        "simulation": {"duration": 600.0, "dt": {"dynamics": 0.2, "fsw": 1.0}},
        "spacecraft": [
            leo("chief", [7e6, 0, 0], {}, []),
            leo("deputy", [7e6 + 50.0, 20.0, 0.0], deputy_fsw, [cube_thrusters()]),
        ],
    }


def test_thrusters_carry_the_translation_force_and_the_attitude_torque() -> None:
    """forceTorqueThrForceMapping holds the offset and the attitude together."""
    doc = carried()
    built = build_scenario(validate_scenario(doc))
    ideal = built.context.bundles["deputy"].ext_ft.cmdForceInertialInMsg
    assert not ideal.isLinked(), "the ideal force effector still takes the law's force"
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    gap = (
        frames["deputy.state"][[f"r_BN_N[{i}]" for i in range(3)]].iloc[-1].to_numpy()
        - frames["chief.state"][[f"r_BN_N[{i}]" for i in range(3)]].iloc[-1].to_numpy()
    )
    assert np.allclose(gap, [100.0, 0.0, 0.0], atol=0.1), f"offset {gap}"
    assert attitude_error(frames, "deputy") < 1e-3


@pytest.mark.parametrize(
    ("sc", "message"),
    [
        (
            mtb_sat(
                {"type": "mtbMomentumManagement"},
                allocation={"type": "dipoleMapping"},
            ),
            'adjusts the wheel torques; declare allocation type "rwMotorTorque"',
        ),
        (
            leo(
                "sc1",
                [7e6, 0, 0],
                ATTITUDE
                | {"allocation": {"type": "thrusterTorque", "carry_force": True}},
                [cube_thrusters()],
            ),
            "carry_force maps a translation law's ideal force",
        ),
        (
            leo(
                "sc1",
                [7e6, 0, 0],
                ATTITUDE
                | {
                    "allocation": {"type": "rwMotorTorque"},
                    "momentum_management": {"type": "thrustRWDesat"},
                },
                [
                    {
                        "type": "reactionWheels",
                        "wheels": [{"direction_B": [1, 0, 0]}],
                    }
                ],
            ),
            "thrustRWDesat requires reactionWheels and thrusters effectors",
        ),
    ],
    ids=[
        "mtb-without-wheel-allocation",
        "carry-without-law",
        "desat-without-thrusters",
    ],
)
def test_a_momentum_or_thruster_table_the_vehicle_cannot_use_is_refused(
    sc: dict, message: str
) -> None:
    """Each refusal names what is missing."""
    doc = {
        "environment": {"magnetic_field": {"type": "centered_dipole"}},
        "spacecraft": [sc],
    }
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)
