#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Disturbance injection: a plant can be pushed by something no actuator
commanded, and a plant without such a declaration flies as before."""

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner


def scenario(disturbance) -> dict:
    """A torque-free craft with one declared disturbance, or none."""
    return {
        "simulation": {"duration": 60.0},
        "spacecraft": [
            {
                "name": "sc1",
                "orbit": {"type": "elements", "elements": {"a": 7000e3}},
                "hub": {
                    "mass": 100.0,
                    "inertia": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                },
                "disturbances": [disturbance] if disturbance else [],
            }
        ],
    }


def run(disturbance, duration=60.0):
    """Fly the default craft with ``disturbance`` for ``duration``."""
    return ScenarioRunner(validate_scenario(scenario(disturbance))).run(
        duration=duration
    )


class TestExternalTorque:
    def test_absent_disturbance_adds_no_module(self):
        plain = ScenarioRunner(validate_scenario(scenario(None))).build()
        assert not [tag for tag in plain.context.modules_by_tag if "torque" in tag]

    def test_a_declared_torque_turns_the_plant(self):
        frames = run({"type": "externalTorque", "torque_B": [1e-3, 0.0, 0.0]}).frames
        omega = frames["sc1.state"]["omega_BN_B[0]"].to_numpy()
        # 1e-3 N*m on a 1 kg*m^2 axis for 60 s: 0.06 rad/s, and nothing
        # else about the other axes.
        assert omega[-1] == pytest.approx(0.06, abs=1e-4)
        assert abs(omega[0]) < 1e-9
        assert abs(frames["sc1.state"]["omega_BN_B[1]"].to_numpy()[-1]) < 1e-12

    def test_a_declared_force_moves_the_plant(self):
        plain = run(None).frames["sc1.state"]["v_BN_N[1]"].to_numpy()
        pushed = run({"type": "externalTorque", "force_B": [0.0, 1.0, 0.0]}).frames
        downrange = pushed["sc1.state"]["v_BN_N[1]"].to_numpy()
        # 1 N on 100 kg for 60 s is 0.6 m/s along the body axis it names.
        assert downrange[-1] - plain[-1] == pytest.approx(0.6, abs=0.02)
        assert pushed["sc1.state"]["omega_BN_B[0]"].to_numpy()[-1] == pytest.approx(
            0.0, abs=1e-12
        )

    def test_a_push_with_nothing_in_it_is_refused(self):
        with pytest.raises(ConfigError, match="torque_B or force_B"):
            validate_scenario(scenario({"type": "externalTorque"}))


class TestTorquePulse:
    def test_the_pulse_lands_on_the_effector(self):
        disturbance = {
            "type": "torquePulse",
            "name": "slap",
            "amplitude_B": [1e-3, 0.0, 0.0],
            "interval_s": 1.0,
            "on_ticks": 2,
            "off_ticks": 4,
        }
        built = ScenarioRunner(validate_scenario(scenario(disturbance))).build()
        effector = built.context.modules_by_tag["sc1_slap"]
        amplitude = np.array(effector.pulsedTorqueExternalPntB_B).flatten()
        assert amplitude == pytest.approx([1e-3, 0.0, 0.0])
        assert effector.pulseInterval == 1.0
        assert effector.countOnPulse == 2
        assert effector.countOff == 4

    def test_a_cycle_returns_the_momentum_it_took(self):
        disturbance = {
            "type": "torquePulse",
            "amplitude_B": [1e-3, 0.0, 0.0],
            "interval_s": 1.0,
            "on_ticks": 2,
            "off_ticks": 0,
        }
        omega = (
            run(disturbance, duration=8.0)
            .frames["sc1.state"]["omega_BN_B[0]"]
            .to_numpy()
        )
        assert omega.max() == pytest.approx(2e-3, abs=2e-4)
        assert omega[-1] == pytest.approx(0.0, abs=2e-4)

    def test_a_pulse_with_no_amplitude_is_refused(self):
        with pytest.raises(ConfigError):
            validate_scenario(scenario({"type": "torquePulse"}))
