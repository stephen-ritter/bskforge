#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Onboard data: storage, instruments, transmitters and their power."""

from __future__ import annotations

import math
from typing import Any

import pytest
from Basilisk.utilities import macros

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU_EARTH = 3.986004418e14
R_EARTH = 6378136.6
R_LEO = R_EARTH + 500e3


def sat(data: dict, **extra: Any) -> dict:
    """A vehicle in a 500 km equatorial orbit with ``data``."""
    speed = math.sqrt(MU_EARTH / R_LEO)
    return {
        "name": "sat",
        "orbit": {
            "type": "rv",
            "rv": {"position": [R_LEO, 0, 0], "velocity": [0, speed, 0]},
        },
        "data": data,
        **extra,
    }


def scenario(vehicle: dict, duration: float = 100.0, **root: Any) -> dict:
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 1.0, "fsw": 1.0}},
        "world": {"central_body": "earth"},
        "spacecraft": [vehicle],
        **root,
    }


def run(doc: dict) -> Any:
    return ScenarioRunner(validate_scenario(doc)).run()


def level_at(frames: dict, t: float) -> float:
    storage = frames["sat.storage"]
    return float(storage[storage["time"] == t]["storageLevel"].iloc[0])


def test_an_instrument_fills_storage_in_its_window_and_a_transmitter_drains_it():
    data = {
        "capacity_bits": 1e6,
        "initial_bits": 1000,
        "instrument": [
            {"name": "cam", "rate_bps": 1000, "windows": [{"start": 10, "stop": 40}]}
        ],
        "transmitter": [
            {"name": "radio", "rate_bps": 500, "windows": [{"start": 50, "stop": 90}]}
        ],
    }
    frames = run(scenario(sat(data))).frames
    seen = [level_at(frames, t) for t in (5.0, 45.0, 95.0)]
    assert seen == [1000.0, 31000.0, 11000.0], (
        "expected 1000 at start, +30 s x 1000 bit/s, then -40 s x 500 bit/s; "
        f"saw {seen}"
    )


def test_storage_stops_at_its_capacity():
    data = {"capacity_bits": 5000, "instrument": [{"name": "cam", "rate_bps": 1000}]}
    frames = run(scenario(sat(data), duration=20.0)).frames
    assert level_at(frames, 20.0) <= 5000.0, frames["sat.storage"].tail()


def test_partitions_keep_each_instruments_data_apart():
    data = {
        "capacity_bits": 1e6,
        "partitions": ["wide", "narrow"],
        "instrument": [
            {"name": "wide", "rate_bps": 100},
            {"name": "narrow", "rate_bps": 300},
        ],
    }
    frames = run(scenario(sat(data), duration=10.0)).frames
    last = frames["sat.storage"].iloc[-1]
    seen = (last["storedData[0]"], last["storedData[1]"])
    # Storage integrates from the first step, so 10 s holds 9 s of data.
    assert seen == (900.0, 2700.0), f"expected (900, 2700) bit, saw {seen}"


def test_a_switch_turns_an_instrument_off_mid_run():
    data = {"capacity_bits": 1e6, "instrument": [{"name": "cam", "rate_bps": 100}]}
    built = ScenarioRunner(validate_scenario(scenario(sat(data)))).build()
    ctx = built.context
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(10.0))
    ctx.sim.ExecuteSimulation()
    ctx.bundles["sat"].data.switches["cam"].set(False)
    ctx.sim.ConfigureStopTime(macros.sec2nano(30.0))
    ctx.sim.ExecuteSimulation()
    level = ctx.bundles["sat"].data.storage.storageUnitDataOutMsg.read().storageLevel
    assert level == pytest.approx(1000.0, abs=100.0), (
        f"expected ~10 s x 100 bit/s before the switch, saw {level}"
    )


def test_a_device_draws_its_power_only_while_on():
    data = {
        "capacity_bits": 1e6,
        "instrument": [
            {
                "name": "cam",
                "rate_bps": 100,
                "power_w": 50.0,
                "windows": [{"start": 0, "stop": 20}],
            }
        ],
    }
    power = {
        "battery": {"capacity_ws": 36000.0, "initial_fraction": 0.5},
        "array": {"area_m2": 1e-6},
        "loads": {"housekeeping_w": 10.0, "wheels": False},
    }
    built = ScenarioRunner(validate_scenario(scenario(sat(data, power=power)))).build()
    ctx = built.context
    battery = ctx.modules_by_tag["sat_battery"]
    ctx.sim.InitializeSimulation()
    charges = []
    for stop in (20.0, 40.0):
        ctx.sim.ConfigureStopTime(macros.sec2nano(stop))
        ctx.sim.ExecuteSimulation()
        charges.append(battery.batPowerOutMsg.read().storageLevel)
    spent_on, spent_off = 18000.0 - charges[0], charges[0] - charges[1]
    # Housekeeping draws 10 W throughout; the camera adds 50 W while on.
    assert spent_on - spent_off == pytest.approx(1000.0, rel=0.1), (
        f"expected the camera to cost 50 W x 20 s = 1000 J, saw "
        f"{spent_on:.1f} J on and {spent_off:.1f} J off"
    )


def test_a_ground_transmitter_sends_only_while_its_station_is_in_view():
    """The station under the vehicle sees it at first; the far side never does."""
    data = {
        "capacity_bits": 1e7,
        "initial_bits": 1e6,
        "transmitter": [
            {"name": "near_tx", "rate_bps": 1000, "stations": ["near"]},
            {"name": "far_tx", "rate_bps": 1000, "stations": ["far"]},
        ],
    }
    stations = [
        {"name": "near", "lat": 0.0, "long": 0.0, "min_elevation": 10.0},
        {"name": "far", "lat": 0.0, "long": 180.0, "min_elevation": 10.0},
    ]
    vehicle = sat(data, ground_stations=["near", "far"])
    frames = run(scenario(vehicle, duration=60.0, ground_station=stations)).frames
    near = frames["sat.near_tx"]["baudRate"]
    far = frames["sat.far_tx"]["baudRate"]
    assert (near.iloc[2:] < 0).all(), f"expected the near link sending, saw {near}"
    assert (far == 0).all(), f"expected the far link silent, saw {far.unique()}"


def test_a_mapping_instrument_writes_data_for_points_in_view():
    """Under a nadir cone, the sub-vehicle point gathers data and the far one none."""
    mapping = {
        "points": [{"lat": 0.0, "long": 0.0}, {"lat": 0.0, "long": 90.0}],
        "boresight_B": [-1.0, 0.0, 0.0],
        "half_angle_deg": 20.0,
    }
    data = {
        "capacity_bits": 1e6,
        "instrument": [{"name": "map", "type": "mapping", "rate_bps": 100}],
    }
    frames = run(scenario(sat(data, ground_mapping=mapping), duration=10.0)).frames
    last = frames["sat.storage"].iloc[-1]
    held = [v for k, v in last.items() if k.startswith("storedData[")]
    assert held[:1] == [pytest.approx(900.0, abs=100.0)] and len(held) == 1, (
        f"expected ~1000 bit for the point in view and nothing else, saw {held}"
    )


def test_a_transmitting_antenna_draws_its_base_and_transmit_power():
    link = {"station": "gs", "antenna": {"tx_power": 20.0}}
    power = {"loads": {"antennas": True, "antenna_base_w": 3.0}}
    vehicle = sat(
        {"capacity_bits": 1.0}, power=power, ground_stations=["gs"], link=[link]
    )
    station = {"name": "gs", "lat": 0.0, "long": 0.0, "antenna": {}}
    doc = scenario(vehicle, duration=2.0, ground_station=[station])
    built = run(doc).built
    load = built.context.modules_by_tag["sat_gs_tx_power"]
    draw = -load.nodePowerOutMsg.read().netPower
    assert draw == pytest.approx(23.0), f"expected 3 W + 20 W, saw {draw} W"


@pytest.mark.parametrize(
    ("data", "extra", "message"),
    [
        (
            {"capacity_bits": 10, "initial_bits": 20},
            {},
            "exceed capacity_bits",
        ),
        (
            {
                "capacity_bits": 10,
                "instrument": [{"name": "a", "rate_bps": 1}],
                "transmitter": [{"name": "a", "rate_bps": 1}],
            },
            {},
            "names repeat",
        ),
        (
            {
                "capacity_bits": 10,
                "partitions": ["x"],
                "instrument": [{"name": "a", "rate_bps": 1}],
            },
            {},
            "not one of the partitions",
        ),
        (
            {
                "capacity_bits": 10,
                "instrument": [{"name": "m", "type": "mapping", "rate_bps": 1}],
            },
            {},
            "there is none",
        ),
        (
            {
                "capacity_bits": 10,
                "instrument": [
                    {"name": "m", "type": "mapping", "rate_bps": 1, "on": False}
                ],
            },
            {},
            "no off state",
        ),
        (
            {
                "capacity_bits": 10,
                "transmitter": [{"name": "t", "rate_bps": 1, "stations": ["gs"]}],
            },
            {},
            "not in its ground_stations",
        ),
        (
            {
                "capacity_bits": 10,
                "instrument": [{"name": "a", "rate_bps": 1, "power_w": 5}],
            },
            {},
            "draw power_w",
        ),
        (
            {
                "capacity_bits": 10,
                "instrument": [
                    {"name": "a", "rate_bps": 1, "windows": [{"start": 5, "stop": 5}]}
                ],
            },
            {},
            "stops after it starts",
        ),
    ],
)
def test_data_refusals(data, extra, message):
    """Each malformed data setup is refused with the reason."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(scenario(sat(data, **extra)))
