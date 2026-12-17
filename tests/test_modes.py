#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""``[[spacecraft.fsw.modes]]``: named pointing modes sharing one control chain."""

from __future__ import annotations

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build import build_scenario
from bskforge.errors import ConfigError, ModeError
from bskforge.loader import validate_scenario
from tests.vehicles import wheeled_vehicle

R_ORBIT = 7.0e6
HOLD = [0.1, -0.05, 0.2]


def _modes() -> list[dict]:
    return [
        {"name": "sun_safe", "guidance": {"type": "sunSafePoint"}},
        {"name": "inertial_hold", "guidance": {"type": "inertial3D"}},
        {"name": "nadir", "guidance": {"type": "hillPoint"}},
        {"name": "track", "guidance": {"type": "vehiclePoint", "target": "deputy"}},
    ]


def _fsw(**overrides) -> dict:
    fsw = {
        "modes": _modes(),
        "default_mode": "inertial_hold",
        "estimator": {"type": "simpleNav"},
        "control": {"type": "mrpFeedback", "k": 1.0, "p": 20.0},
        "allocation": {"type": "rwMotorTorque"},
    }
    fsw.update(overrides)
    return fsw


def _doc(chief_fsw: dict | None = None) -> dict:
    return {
        "simulation": {
            "name": "modes",
            "duration": 1200.0,
            "dt": {"dynamics": 0.5, "fsw": 1.0},
        },
        "world": {"central_body": "earth"},
        "spacecraft": [
            wheeled_vehicle("chief", R_ORBIT, 0.0, chief_fsw or _fsw()),
            wheeled_vehicle("deputy", R_ORBIT, 300.0, {}),
        ],
    }


def _message(doc: dict) -> str:
    with pytest.raises(ConfigError) as caught:
        validate_scenario(doc)
    return str(caught.value)


class TestModeValidation:
    def test_modes_validate_with_a_default(self):
        config = validate_scenario(_doc())
        fsw = config.spacecraft[0].fsw
        assert fsw is not None
        assert [mode.name for mode in fsw.modes] == [
            "sun_safe",
            "inertial_hold",
            "nadir",
            "track",
        ]

    def test_repeated_mode_name_is_refused(self):
        fsw = _fsw(
            modes=[*_modes(), {"name": "nadir", "guidance": {"type": "hillPoint"}}]
        )
        assert "mode names ['nadir'] are used more than once" in _message(_doc(fsw))

    def test_missing_default_mode_is_refused(self):
        fsw = _fsw()
        del fsw["default_mode"]
        assert "default_mode is required with modes" in _message(_doc(fsw))

    def test_misspelt_default_mode_suggests_the_mode(self):
        message = _message(_doc(_fsw(default_mode="inertial_hld")))
        assert "did you mean 'inertial_hold'?" in message, message

    def test_guidance_and_modes_together_are_refused(self):
        fsw = _fsw(guidance={"type": "hillPoint"})
        assert "either [spacecraft.fsw.guidance] or" in _message(_doc(fsw))

    def test_modes_without_a_controller_are_refused(self):
        fsw = _fsw()
        del fsw["control"], fsw["allocation"]
        assert "declare [spacecraft.fsw.control]" in _message(_doc(fsw))

    def test_mode_guidance_targets_are_checked(self):
        modes = [
            {"name": "track", "guidance": {"type": "vehiclePoint", "target": "nobody"}}
        ]
        message = _message(_doc(_fsw(modes=modes, default_mode="track")))
        assert "vehiclePoint target 'nobody' is not a [[spacecraft]] name" in message

    def test_misspelt_guidance_type_suggests_the_kind(self):
        modes = [{"name": "hold", "guidance": {"type": "inertial3d"}}]
        message = _message(_doc(_fsw(modes=modes, default_mode="hold")))
        assert "did you mean 'inertial3D'?" in message, message


def _flight():
    built = build_scenario(validate_scenario(_doc()))
    sim = built.context.sim
    sim.InitializeSimulation()
    return built, sim


def _fly(sim, until_s: float) -> None:
    sim.ConfigureStopTime(macros.sec2nano(until_s))
    sim.ExecuteSimulation()


def _sigma_bn(built) -> np.ndarray:
    return np.array(built.context.bundles["chief"].sc.scStateOutMsg.read().sigma_BN)


def _error_deg(built) -> float:
    sigma = np.array(built.modes("chief").guidance_msg.read().sigma_BR)
    return float(np.degrees(4.0 * np.arctan(np.linalg.norm(sigma))))


class TestModeSwitching:
    def test_default_mode_is_active_at_start(self):
        built, _ = _flight()
        modes = built.modes("chief")
        assert modes.active == "inertial_hold"
        assert modes.names == ["sun_safe", "inertial_hold", "nadir", "track"]

    def test_inertial_hold_converges_to_a_commanded_attitude(self):
        built, sim = _flight()
        _fly(sim, 10.0)
        built.modes("chief").select("inertial_hold", sigma_R0N=HOLD)
        _fly(sim, 400.0)
        angle = np.degrees(rbk.MRP2PRV(rbk.subMRP(_sigma_bn(built), np.array(HOLD))))
        assert np.linalg.norm(angle) < 0.5, f"attitude off the hold by {angle} deg"
        assert built.modes("chief").values("inertial_hold") == {"sigma_R0N": HOLD}

    def test_switch_moves_the_reference_the_controller_follows(self):
        built, sim = _flight()
        modes = built.modes("chief")
        modes.select("inertial_hold", sigma_R0N=HOLD)
        _fly(sim, 300.0)
        assert _error_deg(built) < 0.5
        modes.select("nadir")
        _fly(sim, 301.0)
        assert modes.active == "nadir"
        assert modes.switches == 1, "re-selecting the active mode is not a switch"
        assert modes.reference_msg is modes.mode("nadir").out_msg
        assert _error_deg(built) > 10.0, (
            "a nadir reference differs from the inertial hold"
        )
        _fly(sim, 800.0)
        assert _error_deg(built) < 1.0, (
            "the controller converges on the nadir reference"
        )

    def test_sun_safe_feeds_its_own_error_to_the_controller(self):
        built, sim = _flight()
        modes = built.modes("chief")
        modes.select("sun_safe")
        assert modes.reference_msg is None
        assert modes.guidance_msg is modes.mode("sun_safe").out_msg
        _fly(sim, 500.0)
        assert _error_deg(built) < 1.0

    def test_vehicle_point_target_must_be_another_vehicle(self):
        built, _ = _flight()
        modes = built.modes("chief")
        with pytest.raises(
            ModeError, match="'chief' is not a vehicle this mode can point at"
        ):
            modes.select("track", target="chief")
        modes.select("track", target="deputy")
        assert modes.values("track") == {"target": "deputy"}

    def test_unknown_mode_suggests_the_mode(self):
        built, _ = _flight()
        with pytest.raises(ModeError, match="did you mean 'nadir'"):
            built.modes("chief").select("nadr")

    def test_unknown_parameter_suggests_the_parameter_and_changes_nothing(self):
        built, _ = _flight()
        modes = built.modes("chief")
        with pytest.raises(ModeError, match="did you mean 'sigma_R0N'"):
            modes.select("inertial_hold", sigma_RN=HOLD)
        with pytest.raises(
            ModeError, match=r"no parameter 'sigma_R0N'.*parameters: none"
        ):
            modes.select("nadir", sigma_R0N=HOLD)
        assert modes.active == "inertial_hold"
        assert modes.switches == 0

    def test_bad_vector_is_refused(self):
        built, _ = _flight()
        with pytest.raises(ModeError, match="expected 3 finite numbers"):
            built.modes("chief").set_parameters("inertial_hold", sigma_R0N=[0.1, 0.2])

    def test_a_vehicle_without_modes_has_none(self):
        built, _ = _flight()
        with pytest.raises(ModeError, match="declares no"):
            built.modes("deputy")
        with pytest.raises(ModeError, match="did you mean 'chief'"):
            built.modes("chef")


@pytest.mark.parametrize(
    "extra",
    [
        {"control": {"type": "rateServo", "max_rate": 0.02}},
        {
            "deadband": {
                "inner_att_deg": 0.1,
                "outer_att_deg": 0.5,
                "inner_rate_dps": 0.01,
                "outer_rate_dps": 0.05,
            }
        },
    ],
    ids=["rate_servo", "deadband"],
)
def test_every_error_reader_follows_the_switch(extra: dict):
    built = build_scenario(validate_scenario(_doc(_fsw(**extra))))
    sim = built.context.sim
    sim.InitializeSimulation()
    built.modes("chief").select("inertial_hold", sigma_R0N=HOLD)
    _fly(sim, 800.0)
    angle = np.degrees(rbk.MRP2PRV(rbk.subMRP(_sigma_bn(built), np.array(HOLD))))
    assert np.linalg.norm(angle) < 1.0, f"attitude off the hold by {angle} deg"
