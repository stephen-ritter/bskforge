"""MuJoCo lags, hinge arrays and thruster arms."""

from __future__ import annotations

import copy
import re
import sys
from pathlib import Path

import numpy as np
import pytest

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner
from tests.test_mujoco import R0, V0, run, scenario, vectors, wheeled

ARMS = str(Path(__file__).parent / "data" / "mujoco_thruster_arms.xml")
HINGES = [
    (f"arm_{n}_{body}", f"arm_{n}_{joint}")
    for n in (1, 2)
    for body, joint in (
        ("boom", "roll"),
        ("boom", "pitch"),
        ("tip", "yaw"),
        ("tip", "tilt"),
    )
]
TARGETS = [0.0, 0.6, 0.4, 0.0, 0.0, -0.6, 0.4, 0.0]
HUB_TORQUES = ["hub_tx", "hub_ty", "hub_tz"]


def at(frame, seconds: float) -> int:
    """Index of the first sample at or after ``seconds``."""
    return int(np.searchsorted(frame["time"].to_numpy(), seconds - 1e-9))


def orbit(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, dv=(0, 0, 0)) -> dict:
    """A circular orbit state, offset by ``dx, dy, dz`` [m] and ``dv`` [m/s]."""
    return {
        "type": "rv",
        "rv": {
            "position": [R0 + dx, dy, dz],
            "velocity": [dv[0], V0 + dv[1], dv[2]],
        },
    }


def armed(duration: float, **scene) -> dict:
    """The thruster-arm model: the hub on a circular orbit, the station 10 m off."""
    base = {
        "name": "arms",
        "model": ARMS,
        "sites": ["hub_centre", "station_centre"],
        "bodies": [
            {"name": "hub", "orbit": orbit()},
            {"name": "station", "orbit": orbit(dz=10.0)},
        ],
    }
    base.update(scene)
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.01, "fsw": 0.01}},
        "mujoco": [base],
    }


def joint_array(**changes) -> dict:
    """Every hinge of the arm model moved at 1 s."""
    array = {
        "joints": [{"body": b, "joint": j, "max_torque": 5.0} for b, j in HINGES],
        "moves": [{"at": 1.0, "angles": TARGETS}],
        "reference": {"profile": "quintic", "duration_s": 10.0},
        "stiffness": 4.0,
        "damping": 4.0,
    }
    array.update(changes)
    return array


def test_an_actuator_lag_follows_a_step_as_a_second_order_response() -> None:
    """A unit step through a 2 rad/s lag is under a tenth at 0.25 s and 1 at 10 s."""
    lag = {"natural_frequency": 2.0, "damping": 0.7}
    doc = scenario(10.0, actuators=[{"name": "push", "points": [[0, 1.0]], "lag": lag}])
    push = run(doc)["arm.push"]
    value = push["input"].to_numpy()
    assert value[at(push, 0.25)] < 0.1, value[at(push, 0.25)]
    assert value[-1] == pytest.approx(1.0, abs=1e-3), value[-1]


def test_an_orbit_control_lag_delays_the_applied_force() -> None:
    """Over 20 s a slow lag applies a quarter of the commanded force at most."""
    control = {
        "body": "deputy",
        "relative_to": "bus",
        "offsets": {"e": 0.0005},
        "kp": [1e5, 1e5, 0.0, 0.0, 10.0, 10.0],
        "lag": {"natural_frequency": 0.05},
    }
    frames = run(wheeled(20.0, orbit_control=[control]))
    commanded = vectors(frames["sat.deputy_control_force"], "forceRequestInertial")
    applied = vectors(frames["sat.deputy_applied_force"], "force_S")
    ratio = np.linalg.norm(applied[-1]) / np.linalg.norm(commanded[-1])
    assert 0.0 < ratio < 0.3, f"applied over commanded {ratio:.3g}"


def test_a_joint_array_moves_every_hinge_along_its_reference() -> None:
    """Every hinge reaches its target; the quintic is halfway at its midpoint."""
    doc = armed(
        20.0,
        joints=[{"body": b, "name": j} for b, j in HINGES],
        joint_array=joint_array(),
    )
    frames = run(doc)
    for (_, joint), target in zip(HINGES, TARGETS, strict=True):
        final = frames[f"arms.{joint}"]["state"].to_numpy()[-1]
        assert final == pytest.approx(target, abs=1e-3), f"{joint} at {final}"
    reference = frames["arms.joint_reference"]
    midpoint = reference["states[1]"].to_numpy()[at(reference, 6.0)]
    assert midpoint == pytest.approx(0.3, abs=1e-3), midpoint
    assert "arms.arm_1_pitch_torque" in frames, sorted(frames)


def test_hub_torques_cancel_the_reaction_of_the_moving_arms() -> None:
    """jointMotionCompensator keeps the hub's rate under a thousandth of its spin."""

    def hub_rate(**changes) -> float:
        frames = run(armed(20.0, joint_array=joint_array(**changes)))
        omega = vectors(frames["arms.hub_centre"], "omega_BN_B")
        return float(np.abs(omega).max())

    free = hub_rate()
    held = hub_rate(hub_torques=[{"body": "hub", "actuators": HUB_TORQUES}])
    assert free > 1e-3, f"free hub rate {free:.3g}"
    assert held < free * 1e-3, f"held hub rate {held:.3g} against {free:.3g}"


def test_a_step_reference_drives_the_hinges_to_their_targets() -> None:
    """Without a profile the reference jumps at the move and the hinges follow."""
    doc = armed(
        20.0,
        joints=[{"body": "arm_2_boom", "name": "arm_2_pitch"}],
        joint_array=joint_array(reference={"profile": "step"}),
    )
    frames = run(doc)
    reference = frames["arms.joint_reference"]
    jumped = reference["states[5]"].to_numpy()[at(reference, 1.0)]
    assert jumped == pytest.approx(-0.6), jumped
    final = frames["arms.arm_2_pitch"]["state"].to_numpy()[-1]
    assert final == pytest.approx(-0.6, abs=1e-3), final


def arm(n: int, base_x: float, dcm: list[list[float]]) -> dict:
    """One four-hinge arm of the model, its kinematics and its thruster."""
    boom, tip = f"arm_{n}_boom", f"arm_{n}_tip"
    return {
        "joints": [
            {
                "body": boom,
                "joint": f"arm_{n}_roll",
                "max_torque": 5.0,
                "position_P": [base_x, 0.0, 0.0],
                "axis_P": [1.0, 0.0, 0.0],
                "dcm_C0P": dcm,
            },
            {
                "body": boom,
                "joint": f"arm_{n}_pitch",
                "max_torque": 5.0,
                "axis_P": [0.0, 1.0, 0.0],
            },
            {
                "body": tip,
                "joint": f"arm_{n}_yaw",
                "max_torque": 5.0,
                "position_P": [0.9, 0.0, 0.0],
                "axis_P": [0.0, 0.0, 1.0],
            },
            {
                "body": tip,
                "joint": f"arm_{n}_tilt",
                "max_torque": 5.0,
                "axis_P": [0.0, 1.0, 0.0],
            },
        ],
        "masses": [
            {"joint": 1, "mass": 6.0, "com_P": [0.45, 0.0, 0.0]},
            {"joint": 3, "mass": 1.5, "com_P": [0.06, 0.0, 0.0]},
        ],
        "thruster": {
            "actuator": f"thrust_{n}",
            "force": 2.0,
            "position_P": [0.12, 0.0, 0.0],
            "direction_P": [-1.0, 0.0, 0.0],
        },
    }


def thruster_arms(**changes) -> dict:
    """Critically damped gains for the 315 kg vehicle and its 85 kg·m² hub."""
    inertia = [61.0, 74.0, 85.0]
    mass = 315.0
    p_position = 2 * mass / 25
    p_attitude = 2 * inertia[2] / 15
    arms = {
        "hub": "hub",
        "hub_mass": 300.0,
        "inertia": inertia,
        "relative_to": "station",
        "offset_N": [0.0, 0.0, -10.0],
        "k_position": p_position**2 / (4 * mass),
        "p_position": p_position,
        "k_attitude": p_attitude**2 / (4 * inertia[2]),
        "p_attitude": p_attitude,
        "stiffness": float(np.pi**2),
        "damping": float(3 * np.pi),
        "hub_torques": HUB_TORQUES,
        "arms": [
            arm(1, 0.7, [[1, 0, 0], [0, 1, 0], [0, 0, 1]]),
            arm(2, -0.7, [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]),
        ],
    }
    arms.update(changes)
    return arms


def flight(duration: float = 60.0, **changes) -> dict:
    """The hub 1.95 m from its point and 0.21 MRP off its attitude, both turning."""
    offset = [1.5, -1.0, 0.75]
    doc = armed(duration, thruster_arms=thruster_arms(**changes))
    doc["mujoco"][0]["bodies"][0] = {
        "name": "hub",
        "orbit": orbit(*offset, dv=(5e-3, -5e-3, 5e-3)),
        "sigma_BN": [0.15, -0.1, 0.1],
        "omega_BN_B": [0.01, -0.01, 0.005],
    }
    return doc


@pytest.fixture(scope="module")
def flown() -> dict:
    """Streams of one 60 s thruster-arm flight."""
    return run(flight())


def position_error(frames: dict, seconds: float) -> float:
    """Distance of the vehicle from its point at ``seconds``."""
    vehicle = frames["arms.arms_vehicle"]
    station = frames["arms.station_centre"]
    r = vectors(vehicle)[at(vehicle, seconds)]
    point = vectors(station)[at(station, seconds)] + [0.0, 0.0, -10.0]
    return float(np.linalg.norm(r - point))


def test_thruster_arms_close_on_their_point(flown) -> None:
    """Over 60 s the vehicle closes from 1.95 m to under 0.6 m of its point."""
    start, end = position_error(flown, 0.0), position_error(flown, 60.0)
    assert start == pytest.approx(1.95, abs=0.01), start
    assert end < 0.6, f"{end:.3g} m off after 60 s"


def test_thruster_arms_turn_the_hub_toward_its_attitude(flown) -> None:
    """The attitude error falls from 0.21 to under 0.16 MRP."""
    sigma = vectors(flown["arms.arms_attitude_error"], "sigma_BR")
    start, end = np.linalg.norm(sigma[0]), np.linalg.norm(sigma[-1])
    assert start == pytest.approx(0.206, abs=1e-3), start
    assert end < 0.16, f"attitude error {end:.3g} after 60 s"


def test_thruster_arms_move_fire_and_coast_in_turn(flown) -> None:
    """Every mode occurs, and thrust is only ever zero or within the limit."""
    modes = set(flown["arms.arms_mode"]["input"].to_numpy().tolist())
    assert modes == {0.0, 1.0, 2.0}, modes
    for n in (1, 2):
        thrust = flown[f"arms.thrust_{n}"]["input"].to_numpy()
        assert thrust.max() == pytest.approx(2.0), f"thrust_{n} peak {thrust.max()}"
        assert set(np.round(thrust, 9)) <= {0.0, 2.0}, f"thrust_{n} levels"
    on_times = flown["arms.arms_on_times"]["OnTimeRequest[0]"].to_numpy()
    assert on_times.min() >= 0.0 and on_times.max() <= 10.0, on_times.max()


ARRAY_REFUSALS = [
    (
        lambda s: s.update(
            joint_array=joint_array(moves=[{"at": 0.0, "angles": [0.1, 0.2]}])
        ),
        "gives 2 angles for 8 joints",
    ),
    (
        lambda s: s.update(joint_array=joint_array(), thruster_arms=thruster_arms()),
        "joint_array and thruster_arms both drive every hinge",
    ),
    (
        lambda s: s.update(
            thruster_arms=thruster_arms(),
            attitude_control={
                "body": "hub",
                "inertia": [1.0, 1.0, 1.0],
                "wheels": [
                    {
                        "body": "arm_1_boom",
                        "joint": "arm_1_roll",
                        "axis_B": [1, 0, 0],
                        "js": 1.0,
                        "max_torque": 1.0,
                    }
                ],
            },
        ),
        "both hold the hub's attitude",
    ),
    (
        lambda s: s.update(
            joint_array=joint_array(
                joints=[{"body": "arm_1_boom", "joint": "arm_1_roll", "max_torque": 1}]
                * 2,
                moves=[],
            )
        ),
        "joints repeat",
    ),
    (
        lambda s: s.update(
            joint_array=joint_array(),
            joint_profiles=[
                {
                    "body": "arm_1_boom",
                    "joint": "arm_1_roll",
                    "points": [[0, 0], [1, 1]],
                }
            ],
        ),
        "driven by the joint array too",
    ),
]


@pytest.mark.parametrize(("change", "message"), ARRAY_REFUSALS)
def test_an_inconsistent_joint_array_is_refused(change, message) -> None:
    """Each inconsistency is refused with a message that names it."""
    doc = copy.deepcopy(armed(1.0))
    change(doc["mujoco"][0])
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(doc)


def test_a_thruster_index_past_its_arm_is_refused() -> None:
    """A thruster on hinge 4 of a four-hinge arm is refused."""
    arms = thruster_arms()
    arms["arms"][0]["thruster"]["joint"] = 4
    with pytest.raises(ConfigError, match="arm joint index 4 is past its 4 joints"):
        validate_scenario(armed(1.0, thruster_arms=arms))


def reordered() -> dict:
    """The joint array with its first two bodies swapped."""
    order = HINGES[2:4] + HINGES[0:2] + HINGES[4:]
    joints = [{"body": b, "joint": j, "max_torque": 5.0} for b, j in order]
    return {"joint_array": joint_array(joints=joints)}


@pytest.mark.parametrize(
    ("scene", "message"),
    [
        (reordered(), "joints must come in model order"),
        (
            {
                "joint_array": joint_array(
                    hub_torques=[{"body": "arm_1_boom", "actuators": HUB_TORQUES}]
                )
            },
            "hub_torques body 'arm_1_boom' is not a free body",
        ),
        (
            {"thruster_arms": thruster_arms(relative_to="hub")},
            "relative_to 'hub' must be another free body",
        ),
        (
            {"thruster_arms": thruster_arms(period_s=0.015)},
            "must be a whole number of FSW steps",
        ),
    ],
)
def test_a_joint_array_the_model_cannot_carry_fails_the_build(scene, message) -> None:
    """A layout the modules cannot use fails the build with what is wrong."""
    with pytest.raises(BuildError, match=re.escape(message)):
        ScenarioRunner(validate_scenario(armed(1.0, **scene))).build()


def test_thruster_arms_without_scipy_name_the_extra(monkeypatch) -> None:
    """Without SciPy the build names bskforge[arms]."""
    monkeypatch.setitem(sys.modules, "scipy", None)
    with pytest.raises(BuildError, match=re.escape("install bskforge[arms]")):
        ScenarioRunner(validate_scenario(flight(1.0))).build()
