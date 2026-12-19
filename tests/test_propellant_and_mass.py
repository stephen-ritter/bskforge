#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Propellant and mass: slosh, thrust dynamics, live mass, gyros and joints."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros

from bskforge.build.context import DYN_TASK
from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

ORBIT = {
    "type": "rv",
    "rv": {"position": [7e6, 0.0, 0.0], "velocity": [0.0, 7546.0, 0.0]},
}


def craft(name: str = "sc1", **fields: Any) -> dict:
    """A 500 kg bus on a circular orbit."""
    vehicle = {
        "name": name,
        "hub": {"mass": 500.0, "inertia": {"ixx": 900.0, "iyy": 800.0, "izz": 600.0}},
        "orbit": ORBIT,
    }
    vehicle.update(fields)
    return vehicle


def thrusters(tank: dict | None = None, **fields: Any) -> dict:
    """One 22 N thruster firing along +z through the center of mass."""
    effector = {
        "type": "thrusters",
        "thrusters": [
            {
                "name": "main",
                "direction_B": [0, 0, 1],
                "position_B": [0, 0, -1],
                "max_thrust": 22.0,
                "params": {"steadyIsp": 220.0},
            }
        ],
    }
    if tank is not None:
        effector["fuel_tank"] = tank
    effector.update(fields)
    return effector


def fly(
    doc: dict,
    seconds: float,
    watch: Callable[[Any], dict[str, Any]],
    fire: Callable[[Any], None] | None = None,
) -> dict[str, Any]:
    """Build ``doc``, record the messages ``watch`` names, and run ``seconds``."""
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    if fire is not None:
        fire(ctx)
    recorders = {}
    for key, msg in watch(ctx).items():
        recorders[key] = msg.recorder()
        ctx.sim.AddModelToTask(DYN_TASK, recorders[key])
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
    ctx.sim.ExecuteSimulation()
    return recorders


def fire_for(seconds: float) -> Callable[[Any], None]:
    """Command the vehicle's thruster on for ``seconds`` from the start."""
    from Basilisk.architecture import messaging

    def _fire(ctx: Any) -> None:
        cmd = messaging.THRArrayOnTimeCmdMsg().write(
            messaging.THRArrayOnTimeCmdMsgPayload(OnTimeRequest=[seconds])  # ty: ignore
        )
        ctx.bundles["sc1"].thruster.effector.cmdsInMsg.subscribeTo(cmd)
        ctx.bundles["sc1"].held.append(cmd)

    return _fire


# --- slosh ------------------------------------------------------------------
def spring(c: float) -> dict:
    return {
        "type": "spring",
        "mass": 20.0,
        "k": 50.0,
        "c": c,
        "rho_init": 0.05,
        "position_B": [0.0, 0.0, 0.5],
        "direction_B": [1, 0, 0],
    }


@pytest.mark.parametrize("damping", [0.0, 20.0])
def test_a_displaced_spring_slosh_rocks_the_bus_until_damping_settles_it(
    damping: float,
) -> None:
    """The slosh mass trades momentum with the bus; damping drains the motion."""
    tank = {"fuel_mass": 60.0, "slosh": [spring(damping)]}
    doc = {
        "simulation": {"dt": {"dynamics": 0.05}},
        "spacecraft": [craft(effectors=[thrusters(tank)])],
    }
    rec = fly(doc, 60.0, lambda ctx: {"state": ctx.bundles["sc1"].sc.scStateOutMsg})
    rate = np.abs(rec["state"].omega_BN_B[:, 1])
    early, late = rate[: len(rate) // 5].max(), rate[-len(rate) // 5 :].max()
    assert early > 1e-5, f"the slosh did not move the bus: peak rate {early:g} rad/s"
    if damping:
        assert late < 0.1 * early, f"damped slosh still rocks: {late:g} vs {early:g}"
    else:
        assert late > 0.5 * early, f"undamped slosh died out: {late:g} vs {early:g}"


def test_slosh_masses_add_to_the_vehicle_mass() -> None:
    """Hub, propellant and each slosh mass sum to the vehicle mass."""
    pendulum = {"type": "pendulum", "mass": 15.0, "length": 0.3, "damping": 0.1}
    tank = {"fuel_mass": 60.0, "slosh": [spring(1.0), pendulum]}
    doc = {"spacecraft": [craft(effectors=[thrusters(tank)])]}
    rec = fly(doc, 1.0, lambda ctx: {"mass": ctx.bundles["sc1"].sc.scMassOutMsg})
    assert rec["mass"].massSC[-1] == pytest.approx(500 + 60 + 20 + 15), rec[
        "mass"
    ].massSC


# --- thrust dynamics --------------------------------------------------------
@pytest.mark.parametrize("dynamics", ["instant", "firstOrder"])
def test_first_order_thrust_rises_where_instant_thrust_steps(dynamics: str) -> None:
    """A firstOrder set ramps toward peak thrust; an instant one is at peak at once."""
    effector = thrusters(dynamics=dynamics)
    if dynamics == "firstOrder":
        effector["thrusters"][0]["cutoff_frequency"] = 2.0
    doc = {"spacecraft": [craft(effectors=[effector])]}
    rec = fly(
        doc,
        5.0,
        lambda ctx: {"thrust": ctx.bundles["sc1"].thruster.effector.thrusterOutMsgs[0]},
        fire=fire_for(10.0),
    )
    thrust = rec["thrust"].thrustForce
    early = thrust[3]  # 0.3 s into the burn
    if dynamics == "firstOrder":
        assert 0.2 * 22.0 < early < 0.8 * 22.0, f"thrust at 0.3 s: {early:g} N"
    else:
        assert early == pytest.approx(22.0), f"thrust at 0.3 s: {early:g} N"
    assert thrust[-1] == pytest.approx(22.0, rel=0.01), f"thrust at 5 s: {thrust[-1]:g}"


def test_an_instant_thruster_set_refuses_a_cutoff_frequency() -> None:
    """A rise rate only means something to a firstOrder set."""
    effector = thrusters()
    effector["thrusters"][0]["cutoff_frequency"] = 2.0
    with pytest.raises(ConfigError, match="firstOrder"):
        validate_scenario({"spacecraft": [craft(effectors=[effector])]})


# --- live mass properties ---------------------------------------------------
@pytest.mark.parametrize("source", ["configured", "live"])
def test_live_mass_properties_follow_the_draining_fuel(source: str) -> None:
    """Live FSW mass tracks hub plus fuel as it burns; configured keeps the hub's."""
    doc = {
        "simulation": {"dt": {"fsw": 0.1}},
        "spacecraft": [
            craft(
                effectors=[thrusters({"fuel_mass": 60.0})],
                fsw={"mass_properties": source},
            )
        ],
    }
    rec = fly(
        doc,
        20.0,
        lambda ctx: {"config": ctx.bundles["sc1"].veh_config_msg},
        fire=fire_for(30.0),
    )
    mass = rec["config"].massSC
    if source == "configured":
        assert set(mass) == {500.0}, f"configured mass moved: {mass[0]} .. {mass[-1]}"
        return
    assert mass[0] == pytest.approx(560.0), f"vehicle mass at start {mass[0]}"
    burned = 22.0 / (220.0 * 9.80665) * 19.0
    assert mass[-1] == pytest.approx(560.0 - burned, abs=0.02), (
        f"mass at 20 s {mass[-1]}"
    )


# --- control moment gyros ---------------------------------------------------
def pyramid(beta_deg: float = 54.75) -> list[dict]:
    """Four gyros in a pyramid, gimbal axes tilted ``beta_deg`` from +z."""
    beta = np.radians(beta_deg)
    gyros = []
    for k in range(4):
        az = k * np.pi / 2
        gyros.append(
            {
                "gimbal_axis_B": [
                    np.sin(beta) * np.cos(az),
                    np.sin(beta) * np.sin(az),
                    np.cos(beta),
                ],
                "spin_axis_B": [-np.sin(az), np.cos(az), 0.0],
            }
        )
    return gyros


def test_cmg_steering_brings_the_attitude_to_its_reference() -> None:
    """mrpFeedback through gyro steering drives a 0.37 MRP error below 1e-3."""
    vehicle = craft(
        attitude={
            "initial": {
                "sigma_BN": [0.1, 0.2, -0.3],
                "omega_BN_B": [0.001, -0.01, 0.03],
            }
        },
        effectors=[{"type": "cmgs", "devices": pyramid()}],
        fsw={
            "guidance": {"type": "inertial3D"},
            "control": {"type": "mrpFeedback", "k": 35.0, "p": 600.0},
            "allocation": {"type": "cmgSteering"},
        },
    )
    doc = {"simulation": {"duration": 400.0}, "spacecraft": [vehicle]}
    result = ScenarioRunner(validate_scenario(doc)).run()
    state = result.frames["sc1.cmg_states"]
    sigma = np.asarray(
        result.built.context.bundles["sc1"].sc.scStateOutMsg.read().sigma_BN
    )
    assert np.linalg.norm(sigma) < 1e-3, f"final attitude {sigma}"
    gimbals = [c for c in state.columns if c.startswith("gimbalAngles")][:4]
    assert state[gimbals].abs().to_numpy().max() > np.radians(5), (
        "the gimbals never moved"
    )


def test_a_gyro_spin_axis_must_be_perpendicular_to_its_gimbal() -> None:
    """A spin axis along the gimbal axis is refused."""
    bad = {"gimbal_axis_B": [0, 0, 1], "spin_axis_B": [0, 0.1, 1]}
    with pytest.raises(ConfigError, match="perpendicular"):
        validate_scenario(
            {"spacecraft": [craft(effectors=[{"type": "cmgs", "devices": [bad]}])]}
        )


def test_cmg_steering_needs_a_gyro_set() -> None:
    """The allocation is refused on a vehicle without a cmgs effector."""
    vehicle = craft(
        fsw={
            "guidance": {"type": "inertial3D"},
            "control": {"type": "mrpFeedback"},
            "allocation": {"type": "cmgSteering"},
        }
    )
    with pytest.raises(ConfigError, match="no cmgs effector"):
        validate_scenario({"spacecraft": [vehicle]})


# --- joints -----------------------------------------------------------------
def docked(spin: float = 0.01) -> dict:
    """A spinning bus and a 200 kg module joined 1.5 m apart along x."""
    parent = craft(
        "bus",
        attitude={
            "initial": {"sigma_BN": [0.1, 0.0, 0.0], "omega_BN_B": [0.0, 0.0, spin]}
        },
    )
    child = {
        "name": "module",
        "hub": {"mass": 200.0, "inertia": {"ixx": 100.0, "iyy": 100.0, "izz": 100.0}},
    }
    joint = {
        "name": "dock",
        "parent": "bus",
        "child": "module",
        "parent_point_B": [1.0, 0.0, 0.0],
        "child_point_B": [-0.5, 0.0, 0.0],
        "sigma_child_parent": [0.0, 0.0, 0.2],
    }
    return {
        "simulation": {"dt": {"dynamics": 0.1}},
        "spacecraft": [parent, child],
        "constraints": [joint],
    }


def test_the_joint_places_the_child_at_its_port() -> None:
    """The child starts with its port on the parent's and the held relative attitude."""
    ctx = ScenarioRunner(validate_scenario(docked())).build().context
    bus, module = ctx.bundles["bus"].sc.hub, ctx.bundles["module"].sc.hub
    dcm_bn = rbk.MRP2C(np.ravel(bus.sigma_BNInit))
    dcm_mn = rbk.MRP2C(np.ravel(module.sigma_BNInit))
    port_bus = np.ravel(bus.r_CN_NInit) + dcm_bn.T @ [1.0, 0.0, 0.0]
    port_module = np.ravel(module.r_CN_NInit) + dcm_mn.T @ [-0.5, 0.0, 0.0]
    assert np.allclose(port_bus, port_module, atol=1e-9), f"{port_bus} != {port_module}"
    relative = rbk.C2MRP(dcm_mn @ dcm_bn.T)
    assert np.allclose(relative, [0.0, 0.0, 0.2]), f"relative attitude {relative}"


def test_a_joint_holds_a_spinning_pair_together() -> None:
    """The pair spins as one: the bus-to-module distance holds its starting value."""
    rec = fly(
        docked(),
        60.0,
        lambda ctx: {
            "bus": ctx.bundles["bus"].sc.scStateOutMsg,
            "module": ctx.bundles["module"].sc.scStateOutMsg,
        },
    )
    gap = np.linalg.norm(rec["module"].r_BN_N - rec["bus"].r_BN_N, axis=1)
    assert np.isfinite(gap).all(), "the joined integration diverged"
    assert np.abs(gap - gap[0]).max() < 1e-4, f"gap {gap.min()} .. {gap.max()} m"
    first, last = (rec["module"].r_BN_N - rec["bus"].r_BN_N)[[0, -1]]
    turned = np.arccos(
        np.dot(first, last) / (np.linalg.norm(first) * np.linalg.norm(last))
    )
    assert turned > 0.3, f"the pair turned {turned:.2f} rad in 60 s"


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda d: d["spacecraft"].reverse(), "before child"),
        (lambda d: d["spacecraft"][1].update(orbit=ORBIT), "remove its orbit"),
        (lambda d: d["constraints"][0].update(child="bus"), "the same"),
    ],
)
def test_a_joint_the_build_cannot_place_is_refused(
    change: Callable[[dict], None], message: str
) -> None:
    """The parent is solved first, the child is placed only by the joint."""
    doc = docked()
    change(doc)
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)


def gap_between(rec: dict[str, Any]) -> np.ndarray:
    """Bus-to-module distance at each sample [m]."""
    return np.linalg.norm(rec["module"].r_BN_N - rec["bus"].r_BN_N, axis=1)


def pair(ctx: Any) -> dict[str, Any]:
    return {
        "bus": ctx.bundles["bus"].sc.scStateOutMsg,
        "module": ctx.bundles["module"].sc.scStateOutMsg,
    }


def test_a_joint_lets_go_at_its_release_time() -> None:
    """Held until 30 s, then the spinning pair separates."""
    doc = docked(spin=0.05)
    doc["constraints"][0]["release_at_s"] = 30.0
    gap = gap_between(fly(doc, 90.0, pair))
    held, after = gap[:290], gap[-1]
    assert np.abs(held - held[0]).max() < 1e-4, f"gap before release {held.max()}"
    assert after > held[0] + 1.0, f"gap 60 s after release {after:g} m"


def test_a_status_command_releases_the_joint() -> None:
    """``deviceStatus = 0`` on the release module lets go; ``1`` keeps it held."""
    from Basilisk.architecture import messaging

    status = messaging.DeviceStatusMsg().write(
        messaging.DeviceStatusMsgPayload(deviceStatus=1)
    )
    ctx = ScenarioRunner(validate_scenario(docked(spin=0.05))).build().context
    ctx.modules_by_tag["dock_release"].statusInMsg.subscribeTo(status)
    rec = {key: msg.recorder() for key, msg in pair(ctx).items()}
    for recorder in rec.values():
        ctx.sim.AddModelToTask(DYN_TASK, recorder)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(30.0))
    ctx.sim.ExecuteSimulation()
    status.write(messaging.DeviceStatusMsgPayload(deviceStatus=0))
    ctx.sim.ConfigureStopTime(macros.sec2nano(90.0))
    ctx.sim.ExecuteSimulation()
    gap = gap_between(rec)
    assert np.abs(gap[:290] - gap[0]).max() < 1e-4, (
        "the joint let go before the command"
    )
    assert gap[-1] > gap[0] + 1.0, f"gap 60 s after the command {gap[-1]:g} m"


def test_basilisk_still_applies_joint_loads_whatever_its_status_says() -> None:
    """Basilisk ignores ``effectorStatusInMsg`` in the loads, so release uses gains.

    When this fails, the installed Basilisk honors the status: release through
    ``effectorStatusInMsg`` in ``JointRelease`` and drop ``RELEASED_GAIN``.
    """
    from Basilisk.architecture import messaging

    ctx = ScenarioRunner(validate_scenario(docked(spin=0.05))).build().context
    off = messaging.DeviceStatusMsg().write(
        messaging.DeviceStatusMsgPayload(deviceStatus=0)
    )
    ctx.modules_by_tag["dock"].effectorStatusInMsg.subscribeTo(off)
    ctx.bundles["bus"].held.append(off)
    rec = {key: msg.recorder() for key, msg in pair(ctx).items()}
    for recorder in rec.values():
        ctx.sim.AddModelToTask(DYN_TASK, recorder)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(60.0))
    ctx.sim.ExecuteSimulation()
    gap = gap_between(rec)
    assert np.abs(gap - gap[0]).max() < 1e-3, (
        f"a joint switched off by status drifted to {gap[-1]:g} m: Basilisk honors "
        "effectorStatusInMsg; release through it instead of RELEASED_GAIN"
    )
