"""MuJoCo scenes: initial states, actuators, joint profiles, drag, welds, dampers."""

from __future__ import annotations

import copy
import re
from pathlib import Path

import numpy as np
import pytest

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MODEL = str(Path(__file__).parent / "data" / "mujoco_arm.xml")
R0 = 6.778e6
V0 = 7668.6


def rv(dx: float = 0.0, dz: float = 0.0) -> dict:
    """A circular orbit state, offset along x and z [m]."""
    return {
        "type": "rv",
        "rv": {"position": [R0 + dx, 0.0, dz], "velocity": [0.0, V0, 0.0]},
    }


def scenario(duration: float = 20.0, **scene) -> dict:
    """The arm model with its two free bodies 10 m apart."""
    base = {
        "name": "arm",
        "model": MODEL,
        "bodies": [
            {"name": "hub", "orbit": rv()},
            {"name": "target", "orbit": rv(10.0)},
        ],
    }
    base.update(scene)
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.05, "fsw": 1.0}},
        "mujoco": [base],
    }


def run(doc: dict) -> dict:
    """Run ``doc`` and return its streams."""
    return ScenarioRunner(validate_scenario(doc)).run().frames


def vectors(frame, name: str = "r_BN_N") -> np.ndarray:
    """The three components of ``name``, one row per sample."""
    return frame[[f"{name}[{i}]" for i in range(3)]].to_numpy(float)


def test_free_bodies_start_on_their_orbits_and_fall_under_gravity() -> None:
    """The hub starts on its orbit and follows two-body motion over 20 s."""
    frames = run(scenario(sites=["hub_centre"]))
    hub = vectors(frames["arm.hub_centre"])
    assert np.allclose(hub[0], [R0, 0.0, 0.0], atol=1e-6), hub[0]
    mu = 3.986004415e14
    n = np.sqrt(mu / R0**3)
    expected = R0 * np.array([np.cos(n * 20.0), np.sin(n * 20.0), 0.0])
    assert np.linalg.norm(hub[-1] - expected) < 1.0, f"hub at {hub[-1]}"
    assert "arm.com" in frames, sorted(frames)


def test_a_joint_starts_where_it_is_set_and_follows_its_profile() -> None:
    """A PID-driven shoulder starts at 0.1 rad and settles on the 1 rad profile."""
    doc = scenario(
        joints=[{"body": "arm", "name": "shoulder", "position": 0.1}],
        joint_profiles=[
            {
                "body": "arm",
                "joint": "shoulder",
                "points": [[0.0, 0.1], [10.0, 1.0]],
                "kp": 50.0,
                "kd": 30.0,
            }
        ],
    )
    shoulder = run(doc)["arm.shoulder"]["state"].to_numpy()
    assert shoulder[0] == pytest.approx(0.1), shoulder[0]
    assert shoulder[-1] == pytest.approx(1.0, abs=0.01), shoulder[-1]


def test_a_prescribed_joint_holds_to_its_profile() -> None:
    """A prescribed shoulder is at the profile's midpoint halfway through."""
    doc = scenario(
        integrator="rkf45",
        tolerance=1e-6,
        joints=[{"body": "arm", "name": "shoulder"}],
        joint_profiles=[
            {
                "body": "arm",
                "joint": "shoulder",
                "points": [[0.0, 0.0], [20.0, 0.5]],
                "control": "prescribed",
            }
        ],
    )
    frame = run(doc)["arm.shoulder"]
    halfway = np.interp(10.0, frame["time"], frame["state"])
    assert halfway == pytest.approx(0.25, abs=0.005), halfway


def test_an_actuator_input_ramps_and_saturates() -> None:
    """The push ramps toward 10 N and is held at its 5 N limit."""
    doc = scenario(
        actuators=[{"name": "push", "points": [[0, 0.0], [5, 10.0]], "max": 5.0}]
    )
    push = run(doc)["arm.push"]
    early = np.interp(1.0, push["time"], push["input"])
    assert early == pytest.approx(2.0, abs=1e-6), early
    assert push["input"].to_numpy()[-1] == pytest.approx(5.0), push["input"].max()


def test_a_weld_closes_the_gap_once_switched_on() -> None:
    """The dock weld leaves a 5 cm gap open, then closes it after 10 s."""
    doc = scenario(
        integrator="rkf45",
        tolerance=1e-6,
        bodies=[
            {"name": "hub", "orbit": rv()},
            {"name": "target", "orbit": rv(0.55, -1.0)},
        ],
        equalities=[{"name": "dock", "switches": [[10.0, True]]}],
        sites=["thruster", "target_port"],
    )
    frames = run(doc)
    gap = np.linalg.norm(
        vectors(frames["arm.thruster"]) - vectors(frames["arm.target_port"]), axis=1
    )
    times = frames["arm.thruster"]["time"].to_numpy()
    assert gap[times < 10.0].min() == pytest.approx(0.05, abs=1e-3), gap[:5]
    assert gap[-1] < 1e-3, f"final gap {gap[-1]:.3g} m"


def test_a_damper_slows_a_gimbal() -> None:
    """twoHingeDamper takes most of a gimbal's spin out in 20 s."""

    def spin(dampers: list[dict]) -> float:
        doc = scenario(
            joints=[
                {"body": "gimbal_outer", "name": "phi", "velocity": 0.5},
                {"body": "gimbal_inner", "name": "theta"},
            ],
            dampers=dampers,
        )
        frame = run(doc)["arm.phi"]
        return float(np.diff(frame["state"].to_numpy()[-3:]).mean() / 0.05)

    damper = {
        "phi_body": "gimbal_outer",
        "phi_joint": "phi",
        "theta_body": "gimbal_inner",
        "theta_joint": "theta",
        "damping": 5.0,
    }
    free, damped = abs(spin([])), abs(spin([damper]))
    assert damped < 0.2 * free, f"damped rate {damped:.3g}, free rate {free:.3g}"


def drag_scene(**drag) -> dict:
    """The hub low enough for the exponential atmosphere to drag it."""
    doc = scenario(
        duration=10.0,
        bodies=[
            {"name": "hub", "orbit": rv(-200e3)},
            {"name": "target", "orbit": rv(10.0 - 200e3)},
        ],
        drag=[{"body": "hub", "area": 4.0, **drag}],
    )
    doc["environment"] = {"atmosphere": {"type": "exponential"}}
    return doc


def test_drag_is_half_rho_v_squared_cd_a() -> None:
    """The cannonball force matches the atmosphere's density at the hub."""
    frames = run(drag_scene())
    density = frames["arm.hub_density"]["neutralDensity"].to_numpy()[-1]
    force = np.linalg.norm(vectors(frames["arm.hub_drag"], "force_S")[-1])
    speed = V0
    expected = 0.5 * density * speed**2 * 2.2 * 4.0
    assert density > 0, "no density at the hub"
    assert force == pytest.approx(expected, rel=0.01), (force, expected)


@pytest.mark.parametrize(
    ("integrator", "noise"),
    [
        ("sosra", {"density_noise": "additive", "density_sigma": 0.3}),
        ("sriw1", {"density_noise": "igbm", "density_sigma": 0.3}),
        ("sosra", {"drag_coeff_sigma": 0.3}),
    ],
)
def test_noisy_drag_runs_on_a_stochastic_integrator(integrator, noise) -> None:
    """Each kind of drag noise moves the force off its noiseless value."""
    doc = drag_scene(**noise)
    doc["mujoco"][0]["integrator"] = integrator
    noisy = np.linalg.norm(vectors(run(doc)["arm.hub_drag"], "force_S"), axis=1)
    plain = np.linalg.norm(
        vectors(run(drag_scene())["arm.hub_drag"], "force_S"), axis=1
    )
    assert np.all(np.isfinite(noisy)), noisy
    assert not np.allclose(noisy[1:], plain[1:], rtol=1e-6), "the noise left the force"


def test_reaction_forces_and_the_mass_matrix_stream() -> None:
    """The optional system streams appear under the scene's name."""
    frames = run(scenario(duration=2.0, reaction_forces=True, mass_matrix=True))
    assert {"arm.reaction_forces", "arm.mass_matrix"} <= set(frames), sorted(frames)


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda s: s.update(integrator="sosra"), "no drag is noisy"),
        (
            lambda s: s.update(
                drag=[{"body": "hub", "area": 1.0, "density_noise": "igbm"}],
                integrator="sosra",
            ),
            'use "sriw1"',
        ),
        (
            lambda s: s.update(
                drag=[{"body": "hub", "area": 1.0, "density_noise": "additive"}]
            ),
            "noisy drag needs",
        ),
        (lambda s: s.update(sites=["tip", "tip"]), "sites repeat"),
        (
            lambda s: s.update(equalities=[{"name": "dock"}]),
            'use integrator = "rkf45"',
        ),
        (
            lambda s: s.update(
                joint_profiles=[
                    {"body": "arm", "joint": "shoulder", "points": [[5, 0], [1, 1]]}
                ]
            ),
            "times must rise",
        ),
        (lambda s: s.update(name="sc"), "share a [[spacecraft]] name"),
    ],
)
def test_a_scene_refuses_an_inconsistent_table(change, message) -> None:
    """Each inconsistency is refused with a message that names it."""
    doc = copy.deepcopy(scenario())
    doc["spacecraft"] = [{"name": "sc"}]
    doc["environment"] = {"atmosphere": {"type": "exponential"}}
    change(doc["mujoco"][0])
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(doc)


def test_drag_without_an_atmosphere_is_refused() -> None:
    """Drag reads [environment.atmosphere]."""
    doc = scenario(drag=[{"body": "hub", "area": 1.0}])
    with pytest.raises(ConfigError, match=re.escape("[environment.atmosphere]")):
        validate_scenario(doc)


@pytest.mark.parametrize(
    ("scene", "message"),
    [
        ({"sites": ["nowhere"]}, "no site 'nowhere'"),
        ({"actuators": [{"name": "nothing", "points": [[0, 1.0]]}]}, "no actuator"),
        ({"bodies": [{"name": "arm", "orbit": rv()}]}, "free body"),
        ({"model": "missing.xml"}, "cannot load"),
    ],
)
def test_a_scene_names_what_the_model_lacks(scene, message) -> None:
    """A name the model does not hold fails the build with that name."""
    with pytest.raises(BuildError, match=re.escape(message)):
        ScenarioRunner(validate_scenario(scenario(**scene))).build()


WHEELS = str(Path(__file__).parent / "data" / "mujoco_wheels.xml")


def wheeled(duration: float, **scene) -> dict:
    """A wheeled bus and a deputy, both on a slightly eccentric orbit."""
    elements = {"a": 7.0e6, "e": 0.001, "i": 30.0}
    orbit = {"type": "elements", "elements": elements}
    deputy = {"type": "elements", "elements": {**elements, "trueAnomaly": 0.01}}
    base = {
        "name": "sat",
        "model": WHEELS,
        "bodies": [
            {
                "name": "bus",
                "orbit": orbit,
                "sigma_BN": [0.1, 0.2, -0.3],
                "omega_BN_B": [0.001, -0.01, 0.03],
            },
            {"name": "deputy", "orbit": deputy},
        ],
    }
    base.update(scene)
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.1, "fsw": 0.1}},
        "mujoco": [base],
    }


def attitude_control() -> dict:
    """mrpFeedback on the bus's three wheels."""
    wheels = [
        {
            "body": f"rw{i}",
            "joint": f"rw{i}_spin",
            "axis_B": axis,
            "js": 0.159,
            "max_torque": 0.2,
        }
        for i, axis in ((1, [1, 0, 0]), (2, [0, 1, 0]), (3, [0, 0, 1]))
    ]
    return {"body": "bus", "inertia": [900.0, 800.0, 600.0], "wheels": wheels}


def test_wheels_hold_the_bus_to_its_reference_attitude() -> None:
    """The wheels take the bus from 0.37 MRP off its reference to below 0.001."""
    frames = run(wheeled(600.0, attitude_control=attitude_control()))
    error = np.linalg.norm(vectors(frames["sat.attitude_error"], "sigma_BR"), axis=1)
    assert error[0] > 0.3, f"initial error {error[0]:.3g}"
    assert error[-1] < 1e-3, f"final error {error[-1]:.3g}"
    torque = frames["sat.rw1_spin_torque"]["input"].to_numpy()
    assert np.abs(torque).max() == pytest.approx(0.2), "rw1 never reaches its limit"


def test_a_torque_at_a_site_holds_the_bus_like_the_wheels_do() -> None:
    """A site frame turned from the body's still gets the body torque."""
    model = Path(MODEL).with_name("mujoco_wheels.xml").read_text()
    assert 'site name="hub_frame"' in model, "the model lost its turned site"
    control = attitude_control()
    del control["wheels"]
    control |= {"site": "hub_frame", "sigma_SB": [0.0, 0.0, 0.41421356]}
    frames = run(wheeled(600.0, attitude_control=control))
    error = np.linalg.norm(vectors(frames["sat.attitude_error"], "sigma_BR"), axis=1)
    assert error[0] > 0.3, f"initial error {error[0]:.3g}"
    assert error[-1] < 1e-3, f"final error {error[-1]:.3g}"
    assert "sat.hub_frame_torque" in frames, sorted(frames)


def test_attitude_control_takes_wheels_or_a_site() -> None:
    control = attitude_control() | {"site": "hub_frame"}
    with pytest.raises(ConfigError, match="with wheels or at a site; give one"):
        validate_scenario(wheeled(10.0, attitude_control=control))


def test_orbit_control_steers_toward_the_offset_elements() -> None:
    """The deputy's eccentricity climbs toward the bus's plus 0.0005."""
    control = {
        "body": "deputy",
        "relative_to": "bus",
        "offsets": {"e": 0.0005},
        "kp": [1e5, 1e5, 0.0, 0.0, 10.0, 10.0],
    }
    frames = run(wheeled(3000.0, orbit_control=[control]))
    eccentricity = frames["sat.deputy_elements"]["e"].to_numpy()
    assert eccentricity[-1] - eccentricity[0] > 2e-5, eccentricity[[0, -1]]
    force = vectors(frames["sat.deputy_control_force"], "forceRequestInertial")
    assert np.linalg.norm(force, axis=1).max() > 0, "no control force"


def test_orbit_control_takes_a_target_or_a_body() -> None:
    """An orbit control with neither target nor relative_to is refused."""
    doc = wheeled(10.0, orbit_control=[{"body": "deputy", "kp": [1.0] * 6}])
    with pytest.raises(ConfigError, match="give a target or relative_to"):
        validate_scenario(doc)
