#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Navigation errors: what they add, who reads them, and docking on them."""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import orbitalMotion

from bskforge.build.navigation import orbit_from
from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from tests.test_relative_nav import Flight, on_attitude, on_sensor

MODEST = {
    "attitude_offset_deg": [0.1, 0.1, -0.1],
    "attitude_drift_deg": 0.05,
    "attitude_jitter_deg": 0.02,
    "rate_noise_degps": 0.005,
    "accel_scale": 0.01,
    "accel_noise_mps": 1.0e-4,
    "position_drift_m": 15.0,
    "velocity_drift_mps": 0.01,
}


def with_errors(errors: dict[str, Any] | None) -> dict:
    """The docking on a sensor, its chaser's navigation with ``errors``."""
    doc = on_sensor()
    estimator: dict[str, Any] = {"type": "simpleNav"}
    if errors is not None:
        estimator["errors"] = errors
    doc["spacecraft"][1]["fsw"]["estimator"] = estimator
    return doc


def attitude_errors(flight: Flight, seconds: range) -> np.ndarray:
    """The navigation's attitude error at each second, a rotation vector [deg]."""
    nav = flight.ctx.modules_by_tag["chaser_nav"]
    found = []
    for second in seconds:
        flight.to(float(second))
        true = flight.ctx.bundles["chaser"].sc.scStateOutMsg.read().sigma_BN
        known = nav.attOutMsg.read().sigma_BN
        turn = rbk.MRP2C(np.array(known)) @ rbk.MRP2C(np.array(true)).T
        found.append(np.degrees(rbk.C2PRV(turn)))
    return np.array(found)


def test_errors_of_zero_leave_the_flight_as_it_is() -> None:
    """The chaser reads its navigation and flies as it does on its true state."""
    plain, zeroed = Flight(with_errors(None)), Flight(with_errors({}))
    for flight in (plain, zeroed):
        flight.to(300.0)
    apart = np.linalg.norm((plain.truth() - zeroed.truth())[:3])
    assert apart < 0.02, f"the two flights are {apart:.3f} m apart"


def test_an_offset_turns_the_attitude_and_jitter_spreads_it() -> None:
    """The mean error is the offset and the spread the jitter."""
    errors = {"attitude_offset_deg": [0.5, 0.0, -1.0], "attitude_jitter_deg": 0.1}
    seen = attitude_errors(Flight(with_errors(errors)), range(1, 200))
    np.testing.assert_allclose(seen.mean(axis=0), [0.5, 0.0, -1.0], atol=0.03)
    np.testing.assert_allclose(seen.std(axis=0), 0.1, rtol=0.25)


def test_drift_moves_slowly_and_repeats_with_its_seed() -> None:
    """Steps are small beside the spread, and a run repeats."""
    errors = {"attitude_drift_deg": 1.0, "drift_time_s": 100.0}
    first, second = (
        attitude_errors(Flight(with_errors(errors)), range(1, 200)) for _ in range(2)
    )
    steps = np.diff(first, axis=0).std()
    assert steps < 0.25, f"a step of {steps:.2f} deg is no drift"
    assert first.std() > 0.3, f"spread {first.std():.2f} deg"
    np.testing.assert_array_equal(first, second)


def test_the_station_orbit_comes_from_the_chasers_own() -> None:
    """The orbit found from the chaser's state and its true place is the station's."""
    r1, v1 = np.array([7.0e6, 0.0, 0.0]), np.array([0.0, 6000.0, 4500.0])
    r2, v2 = r1 + np.array([5.0, -60.0, 3.0]), v1 + np.array([0.05, 0.02, -0.01])
    rho, rho_dot = (np.ravel(x) for x in orbitalMotion.rv2hill(r1, v1, r2, v2))
    r, v = orbit_from(r2, v2, rho, rho_dot)
    np.testing.assert_allclose(r, r1, atol=1e-2)
    np.testing.assert_allclose(v, v1, atol=1e-3)


def test_a_chaser_docks_on_modest_errors() -> None:
    """The joint captures though the chaser places itself metres off."""
    flight = Flight(with_errors(MODEST))
    flight.to(100.0)
    known = flight.pulses.child_msg.read()
    true = flight.ctx.bundles["chaser"].sc.scStateOutMsg.read()
    off = np.linalg.norm(np.array(known.r_BN_N) - np.array(true.r_BN_N))
    assert off > 1.0, f"the approach reads a position {off:.2f} m from the truth"
    flight.to(1500.0)
    assert flight.switch.docked, f"at {flight.switch.measures}"


def test_the_plan_of_the_station_is_laid_on_the_navigated_orbit() -> None:
    """From the first step the chaser points by the plan, on its own errored orbit."""
    doc = on_attitude(0.0)
    doc["spacecraft"][1]["fsw"]["estimator"] = {"type": "simpleNav", "errors": MODEST}
    flight = Flight(doc)
    station = flight.ctx.bundles["station"].sc.scStateOutMsg
    for second in (0.0, 100.0):
        flight.to(second)
        held, _ = flight.pulses.parent.at(second)
        true = rbk.MRP2C(np.asarray(station.read().sigma_BN))
        off = np.degrees(np.linalg.norm(rbk.C2PRV(held @ true.T)))
        assert off < 0.5, f"at {second:g} s the plan is {off:.2f} deg off"


def test_refuses_a_negative_sigma() -> None:
    """A sigma below zero is an error in the scenario."""
    with pytest.raises(ConfigError, match="attitude_jitter_deg"):
        validate_scenario(with_errors({"attitude_jitter_deg": -1.0}))
