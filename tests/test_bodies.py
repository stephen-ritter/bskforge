#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Articulated bodies: each body type reaches the state its springs, locks, motors or
profiles set, exchanges momentum with the bus, and rejects inconsistent tables.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from bskforge.build import build_scenario
from bskforge.build.bodies import part_classes
from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

DURATION_S = 120.0


def stage(**fields) -> dict:
    """A 10 kg stage with unit inertia."""
    return {"mass_kg": 10.0, "inertia_kg_m2": [1.0, 1.0, 1.0], **fields}


def panel(**fields) -> dict:
    """A 5 kg panel on a damped spring hinge."""
    return {
        "mass_kg": 5.0,
        "com_distance_m": 0.5,
        "inertia_kg_m2": [0.5, 0.5, 0.5],
        "stiffness_Nm_per_rad": 10.0,
        "damping_Nm_s_per_rad": 1.0,
        **fields,
    }


SPRUNG = {"stiffness_Nm_per_rad": 5.0, "damping_Nm_s_per_rad": 5.0}
SLID = {"stiffness_N_per_m": 20.0, "damping_N_s_per_m": 10.0}

BODIES = [
    {
        "type": "spinningBodyOneDOF",
        "name": "wheel",
        "axis": stage(axis_S=[0.0, 0.0, 1.0], location=[0.5, 0.0, 0.0]),
        "motor": {"kp_Nm_per_rad": 5.0, "kd_Nm_s_per_rad": 10.0, "angle_deg": 30.0},
    },
    {
        "type": "spinningBodyTwoDOF",
        "name": "gimbal",
        "axes": [
            stage(axis_S=[1.0, 0.0, 0.0], angle_ref_deg=10.0, **SPRUNG),
            stage(
                axis_S=[0.0, 1.0, 0.0],
                location=[0, 0, 0.3],
                locked=True,
                angle_init_deg=4.0,
            ),
        ],
    },
    {
        "type": "spinningBodyNDOF",
        "name": "arm",
        "axes": [
            stage(axis_S=[0.0, 0.0, 1.0], angle_ref_deg=20.0, **SPRUNG),
            stage(location=[1.0, 0.0, 0.0], axis_S=[0.0, 1.0, 0.0]),
            stage(location=[1.0, 0.0, 0.0], axis_S=[0.0, 1.0, 0.0], locked=True),
        ],
    },
    {
        "type": "linearTranslationOneDOF",
        "name": "boom",
        "axis": stage(axis_P=[1.0, 0.0, 0.0], offset_ref_m=0.2, **SLID),
    },
    {
        "type": "linearTranslationNDOF",
        "name": "mast",
        "axes": [
            stage(offset_ref_m=0.1, **SLID),
            stage(offset_init_m=0.1, locked=True),
        ],
    },
    {
        "type": "dualHingedRigidBody",
        "name": "wing",
        "hinge_spacing_m": 1.0,
        "panels": [panel(angle_init_deg=5.0), panel()],
    },
    {
        "type": "nHingedRigidBody",
        "name": "fold",
        "panels": [panel(angle_init_deg=5.0), panel(), panel()],
    },
    {
        "type": "prescribedMotion",
        "name": "drive",
        "mass_kg": 10.0,
        "inertia_kg_m2": [1.0, 1.0, 1.0],
        "mount_location_B": [0.0, 0.5, 0.0],
        "rotation": {"angle_ref_deg": 45.0, "max_accel_dps2": 1.0},
        "translation": {"offset_ref_m": 0.3, "max_accel_m_s2": 0.01},
    },
    {
        "type": "prescribedMotion",
        "name": "tilt",
        "mass_kg": 10.0,
        "inertia_kg_m2": [1.0, 1.0, 1.0],
        "rotation": {
            "type": "rotation2DOF",
            "axis1_M": [0.0, 0.0, 1.0],
            "axis2_P1": [1.0, 0.0, 0.0],
            "angle1_ref_deg": 30.0,
            "angle2_ref_deg": 0.0,
            "max_accel_dps2": 1.0,
        },
    },
]

HINGES = [
    {
        "name": "array",
        "mass_kg": 20.0,
        "com_distance_m": 1.0,
        "motor": {
            "kp_Nm_per_rad": 20.0,
            "kd_Nm_s_per_rad": 40.0,
            "profile": {
                "start_s": 5.0,
                "end_s": 40.0,
                "start_deg": 0.0,
                "end_deg": 60.0,
            },
        },
    },
    {
        "name": "flap",
        "mass_kg": 5.0,
        "com_distance_m": 0.5,
        "motor": {
            "kp_Nm_per_rad": 5.0,
            "kd_Nm_s_per_rad": 10.0,
            "ki_Nm_per_rad_s": 0.5,
            "angle_deg": -20.0,
        },
    },
]


def document(bodies: list[dict], hinges: list[dict] | None = None) -> dict:
    """One 500 kg bus carrying ``bodies`` and ``hinges``."""
    return {
        "simulation": {"duration": DURATION_S, "dt": {"dynamics": 0.05, "fsw": 0.5}},
        "spacecraft": [
            {
                "name": "sc1",
                "hub": {
                    "mass": 500.0,
                    "inertia": {"ixx": 100.0, "iyy": 90.0, "izz": 80.0},
                },
                "orbit": {"type": "elements", "elements": {"a": 7000e3}},
                "bodies": bodies,
                "hinge": hinges or [],
            }
        ],
    }


@pytest.fixture(scope="module")
def frames() -> dict:
    """Every body and both hinge motors, flown together once."""
    run = ScenarioRunner(validate_scenario(document(BODIES, HINGES)))
    return run.run(duration=DURATION_S).frames


def final(frames: dict, stream: str, column: str) -> float:
    """The last recorded value of ``column`` in ``stream``."""
    return float(frames[f"sc1.{stream}"][column].iloc[-1])


@pytest.mark.parametrize(
    ("stream", "column", "expected"),
    [
        ("body_wheel", "theta", math.radians(30.0)),
        ("body_gimbal_1", "theta", math.radians(10.0)),
        ("body_gimbal_2", "theta", math.radians(4.0)),
        ("body_arm_1", "theta", math.radians(20.0)),
        ("body_arm_3", "theta", 0.0),
        ("body_boom", "rho", 0.2),
        ("body_mast_1", "rho", 0.1),
        ("body_mast_2", "rho", 0.1),
        ("body_drive_angle", "theta", math.radians(45.0)),
        ("body_drive_offset", "rho", 0.3),
        ("body_drive_rotation", "sigma_PM[2]", math.tan(math.radians(45.0) / 4)),
        ("body_drive_translation", "r_PM_M[0]", 0.3),
        ("body_tilt_rotation", "sigma_PM[2]", math.tan(math.radians(30.0) / 4)),
        ("hinge_array", "theta", math.radians(60.0)),
        ("hinge_flap", "theta", math.radians(-20.0)),
    ],
)
def test_each_body_reaches_the_state_it_is_driven_to(
    frames: dict, stream: str, column: str, expected: float
) -> None:
    """Springs with a reference, locks, motors and profiles each end where they aim."""
    got = final(frames, stream, column)
    assert got == pytest.approx(expected, abs=2e-3), f"{stream}.{column} ended at {got}"


def test_a_linear_profile_ramps_the_hinge_between_its_ends(frames: dict) -> None:
    """Halfway through the ramp the hinge is near halfway between the end angles."""
    array = frames["sc1.hinge_array"]
    mid = array.iloc[(array["time"] - 22.5).abs().argmin()]
    assert mid["theta"] == pytest.approx(math.radians(30.0), abs=math.radians(4.0)), (
        f"hinge at {math.degrees(mid['theta']):.1f} deg mid-ramp, expected near 30"
    )


def test_damped_folded_panels_settle(frames: dict) -> None:
    """The damped folded chain released at 5 deg has decayed by the end of the run."""
    fold = frames["sc1.body_fold_1"]["theta"].to_numpy()
    assert abs(fold[-1]) < 0.5 * math.radians(5.0), f"fold_1 ended at {fold[-1]} rad"


def test_a_motor_slew_turns_the_bus_the_other_way() -> None:
    """Driving a stage about z turns a free bus about z in the opposite sense."""
    run = ScenarioRunner(validate_scenario(document([BODIES[0]])))
    state = run.run(duration=10.0).frames["sc1.state"]
    rate = state["omega_BN_B[2]"].to_numpy()
    assert np.min(rate) < -1e-5, f"bus rate about z never went negative: {rate.min()}"


def test_bodies_and_their_motors_are_tagged_for_module_wiring() -> None:
    """Each body, profiler and motor is registered under ``<vehicle>_<name>[_role]``."""
    tags = build_scenario(validate_scenario(document(BODIES, HINGES))).context
    for tag in (
        "sc1_wheel",
        "sc1_wheel_motor",
        "sc1_drive_rotation",
        "sc1_drive_translation",
        "sc1_tilt_rotation",
        "sc1_array_motor",
        "sc1_array_profile",
        "sc1_flap_motor",
    ):
        assert tag in tags.modules_by_tag, f"{tag} is not registered"


@pytest.mark.parametrize(
    ("body", "message"),
    [
        (
            {**BODIES[0], "motor": {"kp_Nm_per_rad": 1.0}},
            "exactly one of angle_deg, profile or track_sun",
        ),
        (
            {
                **BODIES[0],
                "motor": {
                    "kp_Nm_per_rad": 1.0,
                    "ki_Nm_per_rad_s": 0.1,
                    "max_torque_Nm": 1.0,
                    "angle_deg": 0.0,
                },
            },
            "max_torque_Nm needs hingedRigidBodyMotor",
        ),
        ({**BODIES[1], "axes": [stage()] * 3}, "at most 2"),
        ({**BODIES[3], "axis": stage(inertia_kg_m2=[1.0, 1.0])}, "inertia must be"),
        ({**BODIES[3], "axis": stage(inertia_kg_m2=[1.0, 0.0, 1.0])}, "positive"),
        ({**BODIES[3], "name": "array"}, "duplicate component names"),
    ],
)
def test_inconsistent_body_tables_are_refused(body: dict, message: str) -> None:
    """A body table that cannot fly fails validation with a message naming the fault."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(document([body], HINGES))


def test_part_classes_name_the_class_of_every_tagged_part() -> None:
    """Each part ``part_classes`` lists is built under that tag with that class."""
    config = validate_scenario(document(BODIES, HINGES))
    built = build_scenario(config).context.modules_by_tag
    parts = part_classes(config.spacecraft[0])
    assert set(parts) >= {"wheel", "wheel_motor", "array_profile", "tilt_rotation"}
    for name, path in parts.items():
        module = built[f"sc1_{name}"]
        assert f"{type(module).__module__}.{type(module).__name__}" == path, name
