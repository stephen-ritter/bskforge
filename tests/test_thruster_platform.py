"""A gimballed thruster aimed through the centre of mass: ``thruster_platform``."""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

HUB_CM = np.array([0.1, 0.05, 1.2])
#: The hub's 1000 kg and the platform's two 10 kg stages at the body origin.
VEHICLE_CM = HUB_CM * 1000.0 / 1020.0


def axis(direction: list[float]) -> dict:
    """One 10 kg platform stage turning about ``direction``."""
    return {
        "mass_kg": 10.0,
        "inertia_kg_m2": [2, 0, 0, 0, 3, 0, 0, 0, 4],
        "axis_S": direction,
        "stiffness_Nm_per_rad": 2.0,
        "damping_Nm_s_per_rad": 6.0,
    }


def vehicle(
    platform: dict | None = None, wheel_inertia: float = 0.1, **fsw: Any
) -> dict:
    """A 1000 kg bus whose 0.27 N thruster sits on a two-axis platform."""
    return {
        "name": "sc",
        "hub": {
            "mass": 1000.0,
            "inertia": {"ixx": 1000, "iyy": 800, "izz": 600},
            "r_BcB_B": HUB_CM.tolist(),
        },
        "orbit": {
            "type": "rv",
            "rv": {"position": [7e6, 0.0, 0.0], "velocity": [0.0, 7546.0, 0.0]},
        },
        "bodies": [
            {
                "type": "spinningBodyTwoDOF",
                "name": "gimbal",
                "axes": [axis([1, 0, 0]), axis([0, 1, 0])],
            }
        ],
        "effectors": [
            {
                "type": "reactionWheels",
                "inertia": wheel_inertia,
                "wheels": [
                    {"direction_B": list(a), "initial_speed": 100.0}
                    for a in np.identity(3)
                ],
            },
            {
                "type": "thrusters",
                "thrusters": [
                    {
                        "name": "sep",
                        "mount": "gimbal",
                        "direction_B": [0, 0, 1],
                        "position_B": [0, 0, 0],
                        "max_thrust": 0.27,
                        "params": {"steadyIsp": 1600.0},
                    }
                ],
            },
        ],
        "fsw": {
            "guidance": {"type": "inertial3D"},
            "estimator": {"type": "simpleNav"},
            "control": {"type": "mrpFeedback", "k": 9.0, "p": 275.0},
            "allocation": {"type": "rwMotorTorque"},
            "mass_properties": "live",
            "thruster_platform": {"body": "gimbal", "thruster": "sep"}
            | (platform or {}),
        }
        | fsw,
    }


def fly(sc: dict, duration: float) -> dict:
    """Run the vehicle for ``duration`` seconds."""
    doc = {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.5, "fsw": 1.0}},
        "spacecraft": [sc],
    }
    return ScenarioRunner(validate_scenario(doc)).run().frames


def miss(frames: dict, row: int) -> float:
    """Distance from the thrust line to the vehicle's centre of mass [m]."""
    config = frames["sc.platform_thruster"].iloc[row]
    r = np.array([config[f"rThrust_B[{i}]"] for i in range(3)])
    t = np.array([config[f"tHatThrust_B[{i}]"] for i in range(3)])
    return float(np.linalg.norm(np.cross(VEHICLE_CM - r, t)))


def test_the_platform_turns_the_thrust_through_the_centre_of_mass() -> None:
    """The thrust line starts 0.11 m off the centre of mass and closes on it."""
    frames = fly(vehicle(), 300.0)
    assert miss(frames, 0) > 0.1, f"the thrust starts {miss(frames, 0):.4f} m off"
    assert miss(frames, -1) < 1e-3, f"the thrust ends {miss(frames, -1):.4f} m off"
    assert "sc.platform_reference_1" in frames
    assert "sc.platform_heading" in frames


def test_the_platform_aims_through_the_estimated_centre_of_mass() -> None:
    """From a first guess on the platform axis, the estimate pulls the thrust in."""
    sc = vehicle(
        {
            "cm_estimation": {
                "initial_cm_B": [0.0, 0.0, 1.0],
                "attitude_tolerance": 1e-4,
            }
        },
        wheel_inertia=1.0,
        mass_properties="configured",
    )
    sc["fsw"]["control"].update({"ki": 1e-3, "integral_limit": 0.2})
    frames = fly(sc, 900.0)
    assert miss(frames, -1) < 0.01, f"the thrust ends {miss(frames, -1):.4f} m off"
    assert "sc.cm_estimate" in frames


def wheel_momentum(frames: dict) -> float:
    """The wheels' momentum magnitude at the end of the run [N*m*s]."""
    speeds = frames["sc.rw_speeds"].iloc[-1]
    return float(np.linalg.norm([speeds[f"wheelSpeeds[{i}]"] for i in range(3)])) * 0.1


def test_a_momentum_gain_offsets_the_thrust_to_unload_the_wheels() -> None:
    """With k the wheels end with less momentum than when thrust is centred."""
    centred = wheel_momentum(fly(vehicle(), 1200.0))
    dumping = wheel_momentum(fly(vehicle({"k": 2e-3}), 1200.0))
    assert dumping < 0.85 * centred, (
        f"wheel momentum {dumping:.3f} N*m*s with k, {centred:.3f} without"
    )


def test_scheduled_motors_turn_one_axis_then_the_other() -> None:
    """Under the "first" schedule the second axis waits, locked, for the switch."""
    sc = vehicle(
        {"motors": {"kp": 0.5, "kd": 3.0, "schedule": "first", "switch_s": 150.0}}
    )
    for stage in sc["bodies"][0]["axes"]:
        stage["stiffness_Nm_per_rad"] = stage["damping_Nm_s_per_rad"] = 0.0
    frames = fly(sc, 400.0)

    def angle(axis: int, at: float) -> float:
        body = frames[f"sc.body_gimbal_{axis}"]
        row = int(np.argmin(np.abs(body["time"].to_numpy() - at)))
        return float(body["theta"].iloc[row])

    assert abs(angle(1, 140.0)) > 0.03, "the first axis has not turned"
    assert angle(2, 140.0) == pytest.approx(0.0, abs=1e-4), "the second axis moved"
    assert abs(angle(2, 400.0)) > 0.05, "the second axis never turned"
    assert miss(frames, -1) < 1e-3, f"the thrust ends {miss(frames, -1):.4f} m off"
    assert "sc.platform_motor_torque" in frames


def _refused(sc: dict, message: str) -> None:
    with pytest.raises(ConfigError, match=message):
        validate_scenario({"spacecraft": [sc]})


def test_a_thruster_mounts_only_on_a_two_axis_body() -> None:
    """A mount names one of the vehicle's spinningBodyTwoDOF bodies."""
    sc = vehicle()
    sc["effectors"][1]["thrusters"][0]["mount"] = "boom"
    _refused(sc, "mount 'boom' is not one of its spinningBodyTwoDOF bodies")


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"body": "boom"}, "body 'boom' is not a spinningBodyTwoDOF"),
        ({"thruster": "main"}, "thruster 'main' is not mounted on 'gimbal'"),
        ({"k": 1e-3, "wheels": False}, "momentum dumping .* reads reaction wheels"),
        ({"live": False}, 'set mass_properties = "live" or declare cm_estimation'),
        ({"cm_estimation": {}}, "declare control type mrpFeedback with ki > 0"),
        ({"angle_ref": True}, "drop its angle_ref_deg"),
    ],
    ids=["body", "thruster", "wheels", "live", "integral", "angle-ref"],
)
def test_a_platform_the_vehicle_cannot_fly_is_refused(
    change: dict, message: str
) -> None:
    """Each refusal names what the platform is missing."""
    change = dict(change)
    wheels = change.pop("wheels", True)
    live = change.pop("live", True)
    angle_ref = change.pop("angle_ref", False)
    sc = vehicle(change)
    if not wheels:
        sc["effectors"].pop(0)
        sc["fsw"].pop("allocation")
    if not live:
        sc["fsw"]["mass_properties"] = "configured"
    if angle_ref:
        sc["bodies"][0]["axes"][0]["angle_ref_deg"] = 5.0
    _refused(sc, message)
