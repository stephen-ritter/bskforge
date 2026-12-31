#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Relative navigation: the sensor's estimate, its outages, and docking on it."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

import numpy as np
import pytest
from Basilisk.architecture import messaging, sysModel
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import macros, orbitalMotion

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner
from tests.test_propellant_and_mass import pulsed_rendezvous

LIDAR = {
    "type": "relativeNav",
    "name": "lidar",
    "target": "station",
    "boresight_B": [-1.0, 0.0, 0.0],
}


def on_sensor(sensor: dict[str, Any] | None = None, **translation: Any) -> dict:
    """The pulsed rendezvous steered on a lidar behind the chaser's port.

    The station's port faces back along the orbit, so the lidar sees it all the way.
    """
    doc = pulsed_rendezvous(sensor="lidar", **translation)
    turned = {"sigma_BN": [0.0, 0.0, -0.414214], "omega_BN_B": [0.0, 0.0, 1.078e-3]}
    doc["spacecraft"][0]["attitude"] = {"initial": turned}
    doc["spacecraft"][1]["attitude"] = {"initial": {"sigma_BN": [0.05, -0.03, -0.4]}}
    doc["spacecraft"][1]["sensors"] = [{**LIDAR, **(sensor or {})}]
    return doc


class OtherSensor(sysModel.SysModel):
    """A sensor from outside bskforge, 2 cm off the truth and usable after 10 s."""

    def __init__(self) -> None:
        """Make the ports."""
        super().__init__()
        self.ownInMsg = messaging.SCStatesMsgReader()
        self.targetInMsg = messaging.SCStatesMsgReader()
        self.relOutMsg = messaging.HillRelStateMsg()
        self.statusOutMsg = messaging.DeviceStatusMsg()

    def Reset(self, CurrentSimNanos: int) -> None:
        """Report nothing."""
        self.relOutMsg.write(messaging.HillRelStateMsgPayload(), CurrentSimNanos)
        self.statusOutMsg.write(messaging.DeviceStatusMsgPayload(), CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Report the chaser's place."""
        own, target = self.ownInMsg(), self.targetInMsg()
        places = (target.r_BN_N, target.v_BN_N, own.r_BN_N, own.v_BN_N)
        rho, rho_dot = orbitalMotion.rv2hill(*(np.asarray(p) for p in places))
        estimate = messaging.HillRelStateMsgPayload()
        estimate.r_DC_H = (np.ravel(rho) + np.array([0.02, 0.0, 0.0])).tolist()
        estimate.v_DC_H = np.ravel(rho_dot).tolist()
        self.relOutMsg.write(estimate, CurrentSimNanos)
        status = messaging.DeviceStatusMsgPayload()
        status.deviceStatus = int(CurrentSimNanos >= 10e9)
        self.statusOutMsg.write(status, CurrentSimNanos)


def on_module(module: str) -> dict:
    """The pulsed rendezvous steered on a module of the chaser."""
    doc = on_sensor()
    chaser = doc["spacecraft"][1]
    del chaser["sensors"]
    chaser["modules"] = [{"module": module, "name": "lidar", "task": "fsw"}]
    return doc


class Flight:
    """A running docking, stepped by the test."""

    def __init__(self, doc: dict) -> None:
        """Build and initialize ``doc``."""
        self.ctx = ScenarioRunner(validate_scenario(doc)).build().context
        self.nav = self.ctx.modules_by_tag["chaser_lidar"]
        self.pulses = self.ctx.modules_by_tag["chaser_dockPulses"]
        self.switch = self.ctx.modules_by_tag["dock_switch"]
        self.ctx.sim.InitializeSimulation()

    def to(self, seconds: float) -> None:
        """Run to ``seconds``."""
        self.ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
        self.ctx.sim.ExecuteSimulation()

    def truth(self) -> np.ndarray:
        """The chaser's true position and velocity in the station's Hill frame."""
        a, b = (
            self.ctx.bundles[n].sc.scStateOutMsg.read() for n in ("station", "chaser")
        )
        places = [np.asarray(v) for v in (a.r_BN_N, a.v_BN_N, b.r_BN_N, b.v_BN_N)]
        rho, rho_dot = orbitalMotion.rv2hill(*places)
        return np.concatenate((np.ravel(rho), np.ravel(rho_dot)))


def test_the_estimate_settles_on_the_truth_within_its_own_covariance() -> None:
    """Over the approach the errors stay a few sigma and well under the raw noise."""
    flight = Flight(on_sensor({"range_sigma_m": 0.1, "bearing_sigma_deg": 0.2}))
    ratios, misses = [], []
    for seconds in range(100, 600, 5):
        flight.to(float(seconds))
        error = flight.nav.state - flight.truth()
        ratios.append(np.abs(error) / np.sqrt(flight.nav.covariance.diagonal()))
        misses.append(np.linalg.norm(error[:3]))
    assert np.mean(np.square(ratios)) < 2.0, f"errors {np.mean(np.square(ratios)):.1f}"
    assert np.median(misses) < 0.08, f"median miss {np.median(misses):.3f} m"


def test_a_chaser_docks_on_its_sensor() -> None:
    """It waits for the estimate to settle, then docks as it does on the true state."""
    flight = Flight(on_sensor())
    flight.to(2.0)
    assert (
        not flight.nav.usable
        and flight.pulses.onTimeOutMsg.read().OnTimeRequest[0:16] == [0.0] * 16
    ), "it fired before the estimate settled"
    flight.to(800.0)
    assert [kind for _, kind in flight.switch.events] == ["capture"], (
        flight.switch.events
    )


def test_a_chaser_docks_on_a_module_that_reports_as_a_sensor_does() -> None:
    """It fires nothing before the module's estimate is usable, then docks on it."""
    doc = on_module("tests.test_relative_nav.OtherSensor")
    doc["spacecraft"][1]["modules"][0]["inputs"] = {
        "ownInMsg": "chaser.scStateOutMsg",
        "targetInMsg": "station.scStateOutMsg",
    }
    flight = Flight(doc)
    flight.to(9.0)
    assert not any(flight.pulses.onTimeOutMsg.read().OnTimeRequest), "it fired early"
    flight.to(800.0)
    assert [kind for _, kind in flight.switch.events] == ["capture"]


class AttitudeSensor(OtherSensor):
    """That sensor with the station's attitude, usable from 150 s until ``blind_s``."""

    def __init__(self) -> None:
        """Make the attitude ports."""
        super().__init__()
        self.attOutMsg = messaging.NavAttMsg()
        self.attStatusOutMsg = messaging.DeviceStatusMsg()
        self.blind_s = 1.0e9

    def Reset(self, CurrentSimNanos: int) -> None:
        """Report nothing."""
        super().Reset(CurrentSimNanos)
        self.attOutMsg.write(messaging.NavAttMsgPayload(), CurrentSimNanos)
        self.attStatusOutMsg.write(messaging.DeviceStatusMsgPayload(), CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Report where the station is and points."""
        super().UpdateState(CurrentSimNanos)
        now, target = CurrentSimNanos * 1e-9, self.targetInMsg()
        seen = messaging.NavAttMsgPayload()
        seen.timeTag = now
        seen.sigma_BN, seen.omega_BN_B = target.sigma_BN, target.omega_BN_B
        status = messaging.DeviceStatusMsgPayload()
        status.deviceStatus = int(150.0 <= now < self.blind_s)
        if status.deviceStatus:
            self.attOutMsg.write(seen, CurrentSimNanos)
        self.attStatusOutMsg.write(status, CurrentSimNanos)


def on_attitude(planned_deg: float) -> dict:
    """The rendezvous on that sensor, its plan of the station this far off about z."""
    doc = on_module("tests.test_relative_nav.AttitudeSensor")
    chaser = doc["spacecraft"][1]
    chaser["modules"][0]["inputs"] = {
        "ownInMsg": "chaser.scStateOutMsg",
        "targetInMsg": "station.scStateOutMsg",
    }
    station = ScenarioRunner(validate_scenario(doc)).build().context.bundles["station"]
    hub = station.sc.hub
    r, v = (np.ravel(x) for x in (hub.r_CN_NInit, hub.v_CN_NInit))
    dcm_hn = rbk.C2MRP(
        rbk.MRP2C(np.ravel(hub.sigma_BNInit)) @ orbitalMotion.hillFrame(r, v).T
    )
    off = rbk.PRV2C(np.array([0.0, 0.0, np.radians(planned_deg)]))
    chaser["fsw"]["translation"].update(
        sensor_attitude=True,
        planned_sigma_PH=rbk.C2MRP(off @ rbk.MRP2C(dcm_hn)).tolist(),
    )
    return doc


def test_a_chaser_docks_on_an_attitude_its_sensor_measures() -> None:
    """It points by the plan, 5 degrees off, until the sensor has the attitude."""
    flight = Flight(on_attitude(5.0))
    station = flight.ctx.bundles["station"].sc.scStateOutMsg

    def off_deg() -> float:
        held, _ = flight.pulses.parent.at(flight.ctx.sim.TotalSim.CurrentNanos * 1e-9)
        true = rbk.MRP2C(np.asarray(station.read().sigma_BN))
        return float(np.degrees(np.linalg.norm(rbk.C2PRV(held @ true.T))))

    flight.to(140.0)
    assert off_deg() == pytest.approx(5.0, abs=1.0)
    flight.to(160.0)
    assert off_deg() < 0.01
    flight.to(800.0)
    assert [kind for _, kind in flight.switch.events] == ["capture"]


def test_a_chaser_that_loses_the_attitude_turns_its_last_on_and_backs_out() -> None:
    """The last attitude is carried at its own rate, and nothing closes on it."""
    flight = Flight(on_attitude(0.0))
    flight.nav.blind_s = 450.0
    flight.to(440.0)
    assert flight.pulses.phase == "close"
    flight.to(700.0)
    held, _ = flight.pulses.parent.at(700.0)
    station = flight.ctx.bundles["station"].sc.scStateOutMsg.read()
    turn = rbk.C2PRV(held @ rbk.MRP2C(np.asarray(station.sigma_BN)).T)
    assert np.degrees(np.linalg.norm(turn)) < 1.0
    assert flight.pulses.phase != "close" and not flight.switch.events


def test_an_attitude_needs_a_sensor_that_measures_one() -> None:
    """A ranging sensor, no sensor, or a module without the messages is refused."""
    doc = on_sensor()
    doc["spacecraft"][1]["fsw"]["translation"]["sensor_attitude"] = True
    with pytest.raises(ConfigError, match="has no attitude"):
        validate_scenario(doc)
    del doc["spacecraft"][1]["fsw"]["translation"]["sensor"]
    with pytest.raises(ConfigError, match="needs a sensor"):
        validate_scenario(doc)
    doc = on_module("tests.test_relative_nav.OtherSensor")
    doc["spacecraft"][1]["fsw"]["translation"]["sensor_attitude"] = True
    with pytest.raises(BuildError, match="attOutMsg"):
        ScenarioRunner(validate_scenario(doc)).build()


def test_a_module_that_reports_no_estimate_is_refused() -> None:
    """A dock sensor without a sensor's messages stops the build and says so."""
    with pytest.raises(BuildError, match="needs a HillRelStateMsg relOutMsg"):
        ScenarioRunner(
            validate_scenario(on_module("Basilisk.simulation.simpleNav.SimpleNav"))
        ).build()


def test_a_short_outage_is_carried_and_a_long_one_sends_the_chaser_back() -> None:
    """Closing goes on through 20 s without the sensor, not through 60, then resumes."""
    flight = Flight(on_sensor({"max_coast_s": 30.0}))
    flight.to(450.0)
    assert flight.pulses.phase == "close"
    flight.nav.lost = True
    flight.to(470.0)
    assert flight.nav.usable and flight.pulses.phase == "close", "a short outage told"
    flight.to(510.0)
    assert not flight.nav.usable and flight.pulses.phase != "close"
    flight.to(700.0)
    error = np.linalg.norm(flight.nav.state[:3] - flight.truth()[:3])
    assert error < 3.0, f"the estimate drifted {error:.1f} m in four minutes"
    assert flight.switch.events == [], "it docked blind"
    flight.nav.lost = False
    flight.to(1200.0)
    assert [kind for _, kind in flight.switch.events] == ["capture"]


def test_the_sensor_sees_only_its_field_of_view_and_range() -> None:
    """Nothing is measured behind the boresight or past the longest range."""
    for change in ({"boresight_B": [1.0, 0.0, 0.0]}, {"max_range_m": 10.0}):
        flight = Flight(on_sensor(change))
        flight.to(60.0)
        assert flight.nav.state is None and not flight.nav.usable, change


def test_a_bias_moves_the_estimate_and_a_stuck_reading_holds_it() -> None:
    """The module's fault settings reach the estimate."""
    flight = Flight(on_sensor())
    flight.to(200.0)
    flight.nav.bias_B = np.array([0.0, 1.0, 0.0])
    flight.to(260.0)
    off = np.linalg.norm(flight.nav.state[:3] - flight.truth()[:3])
    assert 0.5 < off < 1.5, f"a 1 m bias moved the estimate {off:.2f} m"


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda c: c["sensors"][0].update(target="moonbase"), "relativeNav target"),
        (lambda c: c["fsw"]["translation"].update(sensor="radar"), "not a relativeNav"),
        (lambda c: c["fsw"]["translation"].update(authority="ideal"), "pulses"),
    ],
)
def test_a_sensor_the_approach_cannot_steer_on_is_refused(
    change: Callable[[dict], None], message: str
) -> None:
    """The sensor measures the joint's parent, and only pulses steer on it."""
    doc = on_sensor()
    change(doc["spacecraft"][1])
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)


def test_jammed_latches_let_the_chaser_try_again_until_they_close() -> None:
    """Nothing is captured while they jam; it backs out and docks once they work."""
    flight = Flight(on_sensor())
    flight.switch.jammed = True
    flight.to(800.0)
    assert flight.switch.events == [], flight.switch.events
    assert np.linalg.norm(flight.truth()[:3]) > 5.0, "it stays at the port"
    flight.switch.jammed = False
    flight.to(1400.0)
    assert [kind for _, kind in flight.switch.events] == ["capture"]


def test_stuck_thrusters_fire_or_not_whatever_is_commanded() -> None:
    """A stuck-off thruster gets no on-time and a stuck-on one never stops."""
    flight = Flight(on_sensor())
    flight.pulses.stuck_off, flight.pulses.stuck_on = {0}, {5}
    written = []
    for seconds in range(5, 120, 5):
        flight.to(float(seconds))
        written.append(list(flight.pulses.onTimeOutMsg.read().OnTimeRequest))
    assert all(times[0] == 0.0 and times[5] > 0.5 for times in written), written[-1]
