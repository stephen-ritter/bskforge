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
from Basilisk.architecture import messaging, sysModel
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
            messaging.THRArrayOnTimeCmdMsgPayload(OnTimeRequest=[seconds])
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


class _Pulser(sysModel.SysModel):
    """An FSW model that commands one 0.3 s pulse per FSW step for 10 s."""

    def __init__(self) -> None:
        super().__init__()
        self.out = messaging.THRArrayOnTimeCmdMsg()

    def UpdateState(self, CurrentSimNanos: int) -> None:
        payload = messaging.THRArrayOnTimeCmdMsgPayload()
        on = 0.3 if CurrentSimNanos < macros.sec2nano(10.0) else 0.0
        payload.OnTimeRequest = [on]
        self.out.write(payload, CurrentSimNanos, self.moduleID)


def test_pulses_from_flight_software_deliver_their_on_time() -> None:
    """Ten 0.3 s pulses from the FSW task give the hub 3 s of thrust."""
    doc = {
        "simulation": {"dt": {"dynamics": 0.1, "fsw": 1.0}},
        "spacecraft": [craft(effectors=[thrusters()])],
    }

    def pulse(ctx: Any) -> None:
        pulser = _Pulser()
        ctx.add_fsw(pulser)
        ctx.bundles["sc1"].thruster.effector.cmdsInMsg.subscribeTo(pulser.out)
        ctx.bundles["sc1"].held.append(pulser)

    rec = fly(
        doc,
        15.0,
        lambda ctx: {"state": ctx.bundles["sc1"].sc.scStateOutMsg},
        fire=pulse,
    )
    on_time = (rec["state"].v_BN_N[-1][2] - rec["state"].v_BN_N[0][2]) * 500.0 / 22.0
    assert on_time == pytest.approx(3.0, rel=0.03), (
        f"ten 0.3 s pulses delivered {on_time:.3f} s of thrust, expected 3.0 s"
    )


@pytest.mark.parametrize("on_s", [0.02, 0.05, 0.13, 5.0 / 6.0, 1.0])
def test_a_pulse_delivers_its_impulse_wherever_in_a_step_it_ends(on_s: float) -> None:
    """At 0.1 s steps the hub gains F*t/m and the tank loses F*t/(Isp*g0)."""
    doc = {
        "simulation": {"dt": {"dynamics": 0.1}},
        "spacecraft": [craft(effectors=[thrusters({"fuel_mass": 60.0})])],
    }

    def fuel_and_speed(seconds: float) -> tuple[float, float]:
        rec = fly(
            doc,
            3.0,
            lambda ctx: {
                "state": ctx.bundles["sc1"].sc.scStateOutMsg,
                "tank": ctx.bundles["sc1"].thruster.tank.fuelTankOutMsg,
            },
            fire=fire_for(seconds),
        )
        speed = rec["state"].v_BN_N[-1][2] - rec["state"].v_BN_N[0][2]
        return 60.0 - rec["tank"].fuelMass[-1], speed

    fuel, speed = fuel_and_speed(on_s)
    impulse = 22.0 * on_s
    assert fuel == pytest.approx(impulse / (220.0 * 9.80665), rel=1e-4), f"{fuel:g} kg"
    assert speed == pytest.approx(impulse / 560.0, rel=1e-3), f"{speed:g} m/s"


def test_a_docked_pair_gets_a_short_pulses_whole_impulse() -> None:
    """The joined vehicles' variable-step integrator does not change the impulse."""
    doc = docked()
    doc["spacecraft"][0]["attitude"] = {"initial": {"sigma_BN": [0.0, 0.0, 0.0]}}
    doc["spacecraft"][0]["effectors"] = [thrusters()]
    name = doc["spacecraft"][0]["name"]

    def speed(seconds: float) -> np.ndarray:
        def fire(ctx: Any) -> None:
            cmd = messaging.THRArrayOnTimeCmdMsg().write(
                messaging.THRArrayOnTimeCmdMsgPayload(OnTimeRequest=[seconds])
            )
            ctx.bundles[name].thruster.effector.cmdsInMsg.subscribeTo(cmd)
            ctx.bundles[name].held.append(cmd)

        rec = fly(doc, 3.0, pair, fire=fire)
        masses = [sc["hub"]["mass"] for sc in doc["spacecraft"]]
        ends = [rec[key].v_CN_N[-1] for key in ("bus", "module")]
        return sum(m * v for m, v in zip(masses, ends, strict=True))

    gained = np.linalg.norm(speed(0.05) - speed(0.0))
    assert gained == pytest.approx(22.0 * 0.05, rel=1e-2), f"{gained:g} N s"


def test_blowdown_thrust_falls_as_the_tank_drains() -> None:
    """A full 60 kg tank gives 11 N of the 22 N thruster on this curve."""
    effector = thrusters({"fuel_mass": 60.0})
    effector["thrusters"][0]["params"]["thrBlowDownCoeff"] = [22.0 / 60.0, -11.0]
    doc = {"spacecraft": [craft(effectors=[effector])]}
    rec = fly(
        doc,
        5.0,
        lambda ctx: {"thrust": ctx.bundles["sc1"].thruster.effector.thrusterOutMsgs[0]},
        fire=fire_for(10.0),
    )
    factor = rec["thrust"].thrustBlowDownFactor
    assert factor[-1] == pytest.approx(0.5, abs=0.01), f"factor {factor[-1]:g}"


def test_first_order_thrust_refuses_blowdown() -> None:
    effector = thrusters(dynamics="firstOrder")
    effector["thrusters"][0]["params"]["thrBlowDownCoeff"] = [1.0]
    with pytest.raises(ConfigError, match="blowdown params need"):
        validate_scenario({"spacecraft": [craft(effectors=[effector])]})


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


def test_a_release_acts_in_the_step_it_is_due() -> None:
    """The step that reaches 30 s flies open; the one before it flies held."""
    doc = docked(spin=0.05)
    doc["constraints"][0]["release_at_s"] = 30.0
    gap = gap_between(fly(doc, 31.0, pair))
    change = np.abs(gap - gap[290])
    assert change[299] < 1e-7, f"gap moved {change[299]:g} m before the release"
    assert change[300] > 1e-6, f"gap moved {change[300]:g} m in the release step"


def test_a_status_command_releases_the_joint() -> None:
    """``deviceStatus = 0`` on the joint's switch lets go; ``1`` keeps it held."""
    from Basilisk.architecture import messaging

    status = messaging.DeviceStatusMsg().write(
        messaging.DeviceStatusMsgPayload(deviceStatus=1)
    )
    ctx = ScenarioRunner(validate_scenario(docked(spin=0.05))).build().context
    ctx.modules_by_tag["dock_switch"].statusInMsg.subscribeTo(status)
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


# --- docking ----------------------------------------------------------------
def rendezvous(**joint: Any) -> dict:
    """A chaser 30 m behind a station, flying to dock at the station's +x port."""
    speed = float(np.sqrt(3.986004418e14 / 7e6))
    station = {
        "name": "station",
        "hub": {
            "mass": 2000.0,
            "inertia": {"ixx": 3000.0, "iyy": 3000.0, "izz": 2000.0},
        },
        "orbit": {
            "type": "rv",
            "rv": {"position": [7e6, 0, 0], "velocity": [0, speed, 0]},
        },
    }
    chaser = {
        "name": "chaser",
        "hub": {"mass": 200.0, "inertia": {"ixx": 100.0, "iyy": 100.0, "izz": 80.0}},
        "orbit": {
            "type": "rv",
            "rv": {"position": [7e6 + 5.0, -30.0, 0], "velocity": [0, speed, 0]},
        },
        "attitude": {"initial": {"sigma_BN": [0.05, -0.03, 0.02]}},
        "fsw": {
            "estimator": {"type": "simpleNav"},
            "guidance": {"type": "dockAlign", "constraint": "dock"},
            "control": {"type": "mrpFeedback", "k": 2.0, "p": 40.0},
            "translation": {
                "type": "dock",
                "constraint": "dock",
                "standoff_m": 10.0,
                "approach_at_s": 400.0,
            },
        },
    }
    dock = {
        "name": "dock",
        "parent": "station",
        "child": "chaser",
        "parent_point_B": [2.0, 0.0, 0.0],
        "child_point_B": [-1.0, 0.0, 0.0],
        "docked": False,
        "capture": {},
    }
    dock.update(joint)
    return {
        "simulation": {"dt": {"dynamics": 0.1, "fsw": 0.5}},
        "spacecraft": [station, chaser],
        "formations": [
            {"name": "pair", "members": ["station", "chaser"], "relative_to": "station"}
        ],
        "constraints": [dock],
    }


def flown_switch(doc: dict, steps: list[tuple[float, int | None]]) -> Any:
    """Run ``doc`` through ``(time, status)`` steps; return the joint's switch."""
    from Basilisk.architecture import messaging

    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    switch = ctx.modules_by_tag["dock_switch"]
    status = messaging.DeviceStatusMsg()
    switch.statusInMsg.subscribeTo(status)
    ctx.bundles["station"].held.append(status)
    ctx.sim.InitializeSimulation()
    for seconds, value in steps:
        if value is not None:
            status.write(messaging.DeviceStatusMsgPayload(deviceStatus=value))
        ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
        ctx.sim.ExecuteSimulation()
    return switch


def test_a_chaser_flies_to_the_port_and_the_joint_captures_it() -> None:
    """Standoff by 400 s, closing at 2 cm/s, captured as the ports meet, then held."""
    switch = flown_switch(rendezvous(), [(1000.0, None)])
    kinds = [kind for _, kind in switch.events]
    assert kinds == ["capture"], f"events {switch.events}"
    captured_at = switch.events[0][0]
    assert 850.0 < captured_at < 950.0, f"captured at {captured_at:g} s"
    assert switch.docked
    assert switch.measures["distance_m"] < 1e-3, switch.measures


def test_a_released_chaser_backs_out_and_docks_again_when_re_armed() -> None:
    """Release at 1000 s backs the chaser out to its standoff; re-arming re-docks it."""
    switch = flown_switch(
        rendezvous(), [(1000.0, 1), (1400.0, 0), (1500.0, None), (2200.0, 1)]
    )
    kinds = [kind for _, kind in switch.events]
    assert kinds == ["capture", "release", "capture"], f"events {switch.events}"
    released, again = switch.events[1][0], switch.events[2][0]
    assert again - released > 400.0, f"re-docked {again - released:g} s after release"


def test_a_disarmed_joint_holds_the_chaser_at_its_standoff() -> None:
    """With capture disarmed from the start the chaser waits 10 m out."""
    switch = flown_switch(rendezvous(), [(1000.0, 0)])
    assert switch.events == [], f"events {switch.events}"
    assert switch.measures["distance_m"] == pytest.approx(10.0, abs=0.05)


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda d: d["constraints"][0].pop("capture"), "closes only on capture"),
        (lambda d: d["spacecraft"][1].pop("orbit"), "needs its own orbit"),
        (lambda d: d.pop("formations"), "needs a \\[\\[formations\\]\\]"),
        (
            lambda d: d["spacecraft"][1]["fsw"]["translation"].update(
                constraint="hatch"
            ),
            "not a \\[\\[constraints\\]\\] name",
        ),
    ],
)
def test_a_docking_the_scenario_cannot_fly_is_refused(
    change: Callable[[dict], None], message: str
) -> None:
    """An open joint needs capture and the chaser's orbit; dock needs its frame."""
    doc = rendezvous()
    change(doc)
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)


def pulsed_rendezvous(**translation: Any) -> dict:
    """The rendezvous flown on sixteen 2 N thrusters in four quads about the hub."""
    doc = rendezvous()
    chaser = doc["spacecraft"][1]
    thrusters = []
    for place, axes in (
        ([0.0, 0.5, 0.0], (0, 2)),
        ([0.0, -0.5, 0.0], (0, 2)),
        ([0.0, 0.0, 0.5], (0, 1)),
        ([0.0, 0.0, -0.5], (0, 1)),
    ):
        for axis in axes:
            for side in (1.0, -1.0):
                direction = [0.0, 0.0, 0.0]
                direction[axis] = side
                thrusters.append(
                    {
                        "position_B": place,
                        "direction_B": direction,
                        "max_thrust": 2.0,
                        "min_on_time": 0.02,
                    }
                )
    chaser["effectors"] = [
        {
            "type": "reactionWheels",
            "inertia": 0.05,
            "wheels": [
                {"direction_B": axis, "max_speed": 628.0, "max_torque": 0.5}
                for axis in np.eye(3).tolist()
            ],
        },
        {"type": "thrusters", "thrusters": thrusters, "fuel_tank": {"fuel_mass": 5.0}},
    ]
    chaser["fsw"]["allocation"] = {"type": "rwMotorTorque"}
    chaser["fsw"]["translation"].update(
        {"authority": "pulses", "closing_speed": 0.04, **translation}
    )
    return doc


def flown_on_pulses(doc: dict, seconds: float) -> tuple[Any, Any, Any]:
    """Run ``doc``; return its joint's switch, the on-times and the chaser's bundle."""
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    chaser = ctx.bundles["chaser"]
    assert chaser.thruster is not None, "the chaser has no thruster set"
    fired = chaser.thruster.cmd_src_msg.recorder()
    ctx.sim.AddModelToTask("fswTask", fired, ModelPriority=-1000)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
    ctx.sim.ExecuteSimulation()
    return ctx.modules_by_tag["dock_switch"], fired, chaser


def test_a_chaser_docks_on_its_thrusters() -> None:
    """Captured at the closing speed's time on short pulses, with fuel spent."""
    switch, fired, chaser = flown_on_pulses(pulsed_rendezvous(), 800.0)
    assert [kind for _, kind in switch.events] == ["capture"], switch.events
    assert 620.0 < switch.events[0][0] < 700.0, switch.events
    written = np.unique(fired.timesWritten(), return_index=True)[1]
    pulses = np.asarray(fired.OnTimeRequest)[written]
    assert (pulses[pulses > 0.0] >= 0.02).all(), "a pulse is under the minimum on-time"
    burning = pulses.max(axis=1).sum()
    assert burning < 0.1 * 800.0, f"the set fired for {burning:.0f} s of 800"
    left = chaser.thruster.tank.fuelTankOutMsg.read().fuelMass
    assert 4.5 < left < 5.0, f"{left:.3f} kg left of 5"


def test_a_pulse_lands_where_the_orbit_equations_say() -> None:
    """A coast from the transfer's velocity reaches its aim point on a curved path."""
    from bskforge.build.docking_pulses import coast_matrices

    rate, t = 1.078e-3, 300.0
    start, aim = np.array([0.0, -60.0, 0.0]), np.array([0.0, -10.0, 0.0])
    by_place, by_speed = coast_matrices(rate, t)
    velocity = np.linalg.solve(by_speed, aim - by_place @ start)
    assert np.allclose(by_place @ start + by_speed @ velocity, aim)
    half_place, half_speed = coast_matrices(rate, t / 2)
    middle = half_place @ start + half_speed @ velocity
    assert abs(middle[0]) > 2.0, f"the path runs straight: {middle}"


def test_on_times_split_a_force_with_no_moment() -> None:
    """Two offset thrusters share a push; a share under the floor is not fired."""
    from bskforge.build.docking_pulses import on_times

    force = np.array([[2.0, 2.0, -2.0], [0.0] * 3, [0.0] * 3])
    moment = np.array([[0.0] * 3, [0.0] * 3, [-1.0, 1.0, 0.0]])
    wrenches, floors = np.vstack((force, moment)), np.full(3, 0.02)
    push = np.array([4.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert np.allclose(on_times(wrenches, push, floors), [1.0, 1.0, 0.0])
    assert not on_times(wrenches, push * 0.01, floors).any()


def test_a_chaser_that_passes_the_port_backs_out_to_try_again() -> None:
    """With a capture tolerance it cannot meet, the chaser returns to its standoff."""
    doc = pulsed_rendezvous(standoff_m=5.0)
    doc["constraints"][0]["capture"] = {"distance_m": 1e-6}
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    pulses = ctx.modules_by_tag["chaser_dockPulses"]
    ctx.sim.InitializeSimulation()
    phases = []
    for seconds in range(10, 1000, 10):
        ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
        ctx.sim.ExecuteSimulation()
        if not phases or phases[-1] != pulses.phase:
            phases.append(pulses.phase)
    assert phases[:5] == ["transfer", "hold", "close", "transfer", "hold"], phases


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda c: c["effectors"].pop(1), "declare a thrusters effector"),
        (lambda c: c["effectors"][1]["thrusters"].__delitem__(slice(1, 16)), "push"),
        (
            lambda c: c["effectors"][1]["thrusters"][0].pop("min_on_time"),
            "min_on_time",
        ),
        (lambda c: c["fsw"]["translation"].update(period=0.7), "whole number"),
    ],
)
def test_a_pulsed_docking_the_set_cannot_fly_is_refused(
    change: Callable[[dict], None], message: str
) -> None:
    """Pulses need sized thrusters that push every way, on the FSW's steps."""
    doc = pulsed_rendezvous()
    change(doc["spacecraft"][1])
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)


def test_the_docking_example_records_the_capture_in_its_status_stream() -> None:
    """``dock.status`` reads 0 on approach and 1 from the capture on."""
    from pathlib import Path

    from bskforge.loader import load_scenario

    example = Path(__file__).resolve().parent.parent / "examples" / "docking.toml"
    status = ScenarioRunner(load_scenario(example)).run().frames["dock.status"]
    docked = status.loc[status["deviceStatus"] > 0, "time"]
    assert not docked.empty, "the example never docked"
    assert 850.0 < docked.iloc[0] < 950.0, f"docked at {docked.iloc[0]:g} s"
    assert status["deviceStatus"].iloc[-1] == 1, "the joint let go"


def joint_loads(doc: dict, seconds: float) -> tuple[Any, Any, Any]:
    """Run ``doc``; return the joint's switch and its load and peak recorders."""
    from bskforge.build.context import RECORDER_PRIORITY

    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    switch = ctx.modules_by_tag["dock_switch"]
    load, peak = switch.loadOutMsg.recorder(), switch.peakLoadOutMsg.recorder()
    for recorder in (load, peak):
        ctx.sim.AddModelToTask(DYN_TASK, recorder, ModelPriority=RECORDER_PRIORITY)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
    ctx.sim.ExecuteSimulation()
    return switch, load, peak


def test_a_joint_reports_the_force_that_holds_a_spinning_stack() -> None:
    """The load on the child is its mass times the acceleration it is carried at."""
    doc = docked(spin=0.05)
    switch, load, _ = joint_loads(doc, 60.0)
    parent, child = switch.parent_msg.read(), switch.child_msg.read()
    masses = [craft["hub"]["mass"] for craft in doc["spacecraft"]]
    apart = np.subtract(child.r_CN_N, parent.r_CN_N)
    rate = np.linalg.norm(parent.omega_BN_B)
    arm = np.linalg.norm(apart) * masses[0] / sum(masses)
    expected = masses[1] * rate**2 * arm
    force = load.Fc_N[-1]
    assert np.linalg.norm(force) == pytest.approx(expected, rel=0.01)
    assert np.dot(force, apart) < 0.0, f"the joint pushes the child away: {force}"


def test_the_peak_load_counts_the_instant_of_capture() -> None:
    """The peak is the spring and damper force on the gap the joint closed over."""
    doc = rendezvous()
    switch, load, peak = joint_loads(doc, 950.0)
    captured = int(np.argmax(load.times() >= round(switch.events[0][0] * 1e9)))
    gap = np.linalg.norm(load.psi_N[captured - 1])
    spring = switch.joint.alpha**2 * gap
    damper = 2.0 * switch.joint.beta * 0.05
    held = np.linalg.norm(peak.Fc_N, axis=1)
    steps = np.linalg.norm(load.Fc_N, axis=1)
    assert held[:captured].max() == 0.0, "an open joint reports a peak"
    assert held[-1] == pytest.approx(spring, abs=damper)
    assert held[-1] > steps.max(), f"peak {held[-1]:g} N, step loads {steps.max():g} N"
    assert steps[-1] < 0.01 * held[-1], f"load {steps[-1]:g} N long after capture"


def test_the_peak_load_starts_over_at_the_next_capture() -> None:
    """The peak outlasts a release and is replaced when the joint closes."""
    switch = flown_switch(rendezvous(), [(1000.0, 1), (1400.0, 0)])
    assert switch.loadOutMsg.read().Fc_N == [0.0, 0.0, 0.0], "an open joint pulls"
    first = switch.peakLoadOutMsg.read().Fc_N
    assert np.linalg.norm(first) > 0.0, "the release cleared the peak"
    switch = flown_switch(
        rendezvous(), [(1000.0, 1), (1400.0, 0), (1500.0, None), (2200.0, 1)]
    )
    assert len(switch.events) == 3, f"events {switch.events}"
    second = switch.peakLoadOutMsg.read().Fc_N
    assert second != first, "the second capture kept the first one's peak"
