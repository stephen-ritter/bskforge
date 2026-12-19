"""Actuator hardware: wheel voltages and encoders, motor sensors, stepper motors
and measured potentials."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import macros

from bskforge.build.context import DYN_TASK
from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

WHEEL_INERTIA = 0.05


def wheels(**fields: Any) -> dict:
    """Three 0.2 N*m wheels along the body axes."""
    return {
        "type": "reactionWheels",
        "inertia": WHEEL_INERTIA,
        "wheels": [
            {"direction_B": list(axis), "max_torque": 0.2} for axis in np.identity(3)
        ],
        **fields,
    }


def slewing(wheel_set: dict, **extra: Any) -> dict:
    """A vehicle turning from rest to sigma_R0N = [0.2, 0, 0] on its wheels."""
    return {
        "simulation": {"duration": 300.0, "dt": {"dynamics": 0.1, "fsw": 0.5}},
        "spacecraft": [
            {
                "name": "sc",
                "hub": {
                    "mass": 300.0,
                    "inertia": {"ixx": 40.0, "iyy": 40.0, "izz": 40.0},
                },
                "orbit": {"type": "elements", "elements": {"a": 7000e3}},
                "effectors": [wheel_set],
                "fsw": {
                    "guidance": {"type": "inertial3D", "sigma_R0N": [0.2, 0.0, 0.0]},
                    "estimator": {"type": "simpleNav"},
                    "control": {"type": "mrpFeedback", "k": 1.0, "p": 10.0},
                    "allocation": {"type": "rwMotorTorque"},
                },
                **extra,
            }
        ],
    }


def fly(doc: dict, seconds: float, watch: dict[str, str]) -> tuple[dict, dict]:
    """Run ``doc``, recording the modules' messages ``watch`` names, by tag."""
    runner = ScenarioRunner(validate_scenario(doc))
    ctx = runner.build().context
    recorders = {}
    for key, path in watch.items():
        tag, attribute = path.split(".")
        recorders[key] = getattr(ctx.modules_by_tag[tag], attribute).recorder()
        ctx.sim.AddModelToTask(DYN_TASK, recorders[key])
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
    ctx.sim.ExecuteSimulation()
    return recorders, ctx.bundles


def test_wheels_on_voltage_slew_the_vehicle_like_wheels_on_torque() -> None:
    """With unit gains the voltage chain delivers the commanded torque."""
    doc = slewing(wheels(voltage={"max_v": 10.0}))
    rec, _ = fly(
        doc,
        300.0,
        {
            "volts": "sc_rwMotorVoltage.voltageOutMsg",
            "torque": "sc_rwMotors.motorTorqueOutMsg",
            "state": "sc.scStateOutMsg",
        },
    )
    sigma = rec["state"].sigma_BN[-1]
    assert np.allclose(sigma, [0.2, 0.0, 0.0], atol=1e-3), f"attitude {sigma}"
    volts = rec["volts"].voltage[:, :3]
    assert np.abs(volts).max() <= 10.0, f"voltage reached {np.abs(volts).max():.2f} V"
    assert np.abs(volts).max() > 1.0, "the motors never saw a voltage"
    np.testing.assert_allclose(
        rec["torque"].motorTorque[1:, :3], volts[1:] * 0.02, atol=1e-12
    )


def test_a_motor_scale_factor_and_bias_reach_the_wheel_torque() -> None:
    """Each motor gives gain times its scale factor times the voltage, plus bias."""
    doc = slewing(
        wheels(
            voltage={
                "max_v": 10.0,
                "scale_factors": [0.5, 1.0, 1.0],
                "biases_Nm": [0.0, 0.01, 0.0],
            }
        )
    )
    rec, _ = fly(
        doc,
        20.0,
        {
            "volts": "sc_rwMotorVoltage.voltageOutMsg",
            "torque": "sc_rwMotors.motorTorqueOutMsg",
        },
    )
    expected = rec["volts"].voltage[:, :3] * 0.02 * [0.5, 1.0, 1.0] + [0, 0.01, 0]
    np.testing.assert_allclose(
        rec["torque"].motorTorque[1:, :3], expected[1:], atol=1e-12
    )


def test_the_speed_loop_closes_on_a_weak_motor() -> None:
    """With speed_gain the wheel's spin-up follows the command a weak motor misses."""

    def shortfall(gain: float) -> float:
        doc = slewing(
            wheels(
                voltage={
                    "max_v": 10.0,
                    "speed_gain": gain,
                    "scale_factors": [0.6, 0.6, 0.6],
                }
            )
        )
        rec, _ = fly(
            doc,
            30.0,
            {
                "command": "sc_rwMotorVoltage.torqueInMsg",
                "torque": "sc_rwMotors.motorTorqueOutMsg",
            },
        )
        asked = rec["command"].motorTorque[10:, 0]
        given = rec["torque"].motorTorque[10:, 0]
        return float(np.abs(given - asked).sum() / np.abs(asked).sum())

    open_loop, closed = shortfall(0.0), shortfall(1.0)
    assert closed < 0.8 * open_loop, (
        f"torque shortfall {closed:.3f} closed loop against {open_loop:.3f} open"
    )


def test_the_encoder_gives_whole_clicks_per_step() -> None:
    """Encoder speeds are whole clicks over the step and track the true speeds."""
    clicks = 100
    doc = slewing(wheels(encoder={"clicks_per_rotation": clicks}))
    frames = ScenarioRunner(validate_scenario(doc)).run(duration=60.0).frames
    sensed = frames["sc.rw_speeds_sensed"]
    truth = frames["sc.rw_speeds"]
    quantum = 2 * math.pi / clicks / 0.1
    speeds = sensed[[f"wheelSpeeds[{i}]" for i in range(3)]].to_numpy(float)
    assert np.allclose(speeds / quantum, np.round(speeds / quantum), atol=1e-6), (
        "an encoder speed falls between clicks"
    )
    true = truth[[f"wheelSpeeds[{i}]" for i in range(3)]].to_numpy(float)
    assert np.abs(speeds[-1] - true[-1]).max() < 2 * quantum, (
        f"encoder {speeds[-1]} against truth {true[-1]}"
    )


def body_doc(body: dict, duration: float = 60.0) -> dict:
    """One 500 kg bus carrying ``body``."""
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.05, "fsw": 0.5}},
        "spacecraft": [
            {
                "name": "sc1",
                "hub": {
                    "mass": 500.0,
                    "inertia": {"ixx": 100.0, "iyy": 90.0, "izz": 80.0},
                },
                "orbit": {"type": "elements", "elements": {"a": 7000e3}},
                "bodies": [body],
            }
        ],
    }


def test_a_biased_motor_sensor_holds_the_joint_off_its_target() -> None:
    """A 2 deg angle bias leaves the joint 2 deg short of the motor's target."""
    body = {
        "type": "spinningBodyOneDOF",
        "name": "wheel",
        "axis": {"mass_kg": 10.0, "inertia_kg_m2": [1.0, 1.0, 1.0]},
        "motor": {
            "kp_Nm_per_rad": 5.0,
            "kd_Nm_s_per_rad": 10.0,
            "angle_deg": 30.0,
            "sensor": {"angle_bias_deg": 2.0},
        },
    }
    frames = ScenarioRunner(validate_scenario(body_doc(body, 120.0))).run().frames
    true = math.degrees(frames["sc1.body_wheel"]["theta"].iloc[-1])
    sensed = math.degrees(frames["sc1.body_wheel_sensed"]["theta"].iloc[-1])
    assert true == pytest.approx(28.0, abs=0.05), f"joint at {true:.3f} deg"
    assert sensed == pytest.approx(30.0, abs=0.05), f"sensor reads {sensed:.3f} deg"


def stepper(commands: list[dict]) -> dict:
    """A prescribed body turned in 5 deg, 1 s steps about z."""
    return {
        "type": "prescribedMotion",
        "name": "dial",
        "mass_kg": 10.0,
        "inertia_kg_m2": [1.0, 1.0, 1.0],
        "rotation": {
            "type": "stepper",
            "step_angle_deg": 5.0,
            "step_time_s": 1.0,
            "commands": commands,
        },
    }


def dial_angle(frames: dict, at: float) -> float:
    """The stepper's angle [deg] at ``at``."""
    motor = frames["sc1.body_dial_stepper"]
    row = int(np.argmin(np.abs(motor["time"].to_numpy() - at)))
    return math.degrees(motor["theta"].iloc[row])


def test_a_stepper_turns_the_body_in_whole_steps_to_each_command() -> None:
    """Six steps reach 30 deg; a later command steps back to -10 deg."""
    doc = body_doc(
        stepper([{"at": 0.0, "angle_deg": 30.0}, {"at": 10.0, "angle_deg": -10.0}])
    )
    frames = ScenarioRunner(validate_scenario(doc)).run(duration=20.0).frames
    assert dial_angle(frames, 3.0) == pytest.approx(15.0, abs=1e-6)
    assert dial_angle(frames, 9.0) == pytest.approx(30.0, abs=1e-6)
    assert dial_angle(frames, 20.0) == pytest.approx(-10.0, abs=1e-6)
    sigma = frames["sc1.body_dial_rotation"]["sigma_PM[2]"].iloc[-1]
    assert sigma == pytest.approx(math.tan(math.radians(-10.0) / 4), abs=1e-6)


def test_a_command_mid_step_counts_from_the_end_of_that_step() -> None:
    """Interrupted mid-step, the stepper still lands on its new target."""
    doc = body_doc(
        stepper([{"at": 0.0, "angle_deg": 30.0}, {"at": 2.5, "angle_deg": 0.0}])
    )
    frames = ScenarioRunner(validate_scenario(doc)).run(duration=10.0).frames
    assert dial_angle(frames, 10.0) == pytest.approx(0.0, abs=1e-6)


def test_a_measured_potential_wanders_within_its_bound() -> None:
    """The estimate differs from the fixed potential by no more than its bound."""

    def charged(name: str, x: float, volts: float, **fields: Any) -> dict:
        return {
            "name": name,
            "hub": {"mass": 500.0},
            "orbit": {
                "type": "rv",
                "rv": {
                    "position": [42164e3 + x, 0.0, 0.0],
                    "velocity": [0, 3074.66, 0],
                },
            },
            "charging": {"spheres": [{"radius": 1.0}], "voltage": volts, **fields},
        }

    doc = {
        "simulation": {"duration": 600.0, "dt": {"dynamics": 1.0, "fsw": 1.0}},
        "spacecraft": [
            charged("a", 0.0, -500.0, estimate={"sigma_v": 5.0, "bound_v": 20.0}),
            charged("b", 20.0, 300.0),
        ],
    }
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    error = frames["a.potential_estimate"]["voltage"].to_numpy() + 500.0
    assert np.abs(error).max() <= 20.0 + 1e-9, (
        f"error reached {np.abs(error).max():.2f} V"
    )
    assert np.abs(error).max() > 1.0, "the estimate never left the truth"


@pytest.mark.parametrize(
    ("effector", "message"),
    [
        (
            {
                "type": "reactionWheels",
                "wheels": [{"direction_B": [1, 0, 0]}],
                "voltage": {"max_v": 10.0},
            },
            "set max_torque on every wheel",
        ),
        (wheels(voltage={"max_v": 10.0, "min_v": 12.0}), "min_v is below max_v"),
        (
            wheels(voltage={"max_v": 10.0, "biases_Nm": [0.0]}),
            "biases_Nm has 1 entries for 3 wheels",
        ),
    ],
    ids=["no-max-torque", "min-over-max", "bias-count"],
)
def test_a_wheel_voltage_table_the_set_cannot_use_is_refused(
    effector: dict, message: str
) -> None:
    """Each refusal names the wheel or field at fault."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(slewing(effector))


def test_stepper_commands_run_in_order() -> None:
    """A command before an earlier one is refused."""
    doc = body_doc(
        stepper([{"at": 5.0, "angle_deg": 10.0}, {"at": 1.0, "angle_deg": 0.0}])
    )
    with pytest.raises(ConfigError, match="stepper commands run in increasing time"):
        validate_scenario(doc)
