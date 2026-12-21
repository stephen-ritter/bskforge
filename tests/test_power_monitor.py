#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""The bus power monitor: a second accumulator over the battery's power nodes.

It keeps its own running total from a chosen zero and reports
``storageCapacity = -1`` because it knows nothing about the battery.
"""

from __future__ import annotations

import pytest

from bskforge.export import frames_from_recorders
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

CAPACITY_J = 36_000.0
INITIAL_FRACTION = 0.8


def document(power: dict | None) -> dict:
    """One spacecraft with an optional power section."""
    craft = {
        "name": "sc1",
        "orbit": {
            "type": "rv",
            "rv": {
                "position": [7.0e6, 0.0, 0.0],
                "velocity": [0.0, 7546.1, 0.0],
            },
        },
    }
    if power is not None:
        craft["power"] = power
    return {
        "simulation": {"duration": 120.0},
        "world": {"sun": {"position": [1.496e11, 0.0, 0.0]}},
        "spacecraft": [craft],
    }


def budget(monitor: dict | None = None) -> dict:
    """A declared budget: a panel, a housekeeping load, an optional monitor."""
    power = {
        "battery": {"capacity_ws": CAPACITY_J, "initial_fraction": INITIAL_FRACTION},
        "loads": {"housekeeping_w": 12.0},
    }
    if monitor is not None:
        power["monitor"] = monitor
    return power


def fly_power(doc: dict, seconds: float) -> dict[str, dict[str, list[float]]]:
    """Run ``doc`` and return the battery's and monitor's reports."""
    built = ScenarioRunner(validate_scenario(doc)).build()
    context = built.context
    tags = {"battery": "sc1_battery", "monitor": "sc1_powerMonitor"}
    for key, tag in tags.items():
        module = context.modules_by_tag.get(tag)
        if module is not None:
            context.add_scenario_recorder(key, module.batPowerOutMsg)
    context.sim.ConfigureStopTime(int(seconds * 1e9))
    context.sim.InitializeSimulation()
    context.sim.ExecuteSimulation()
    specs = [spec for spec in context.scenario_recorders if spec.key in tags]
    return {
        key: {column: list(frame[column]) for column in frame.columns}
        for key, frame in frames_from_recorders(specs).items()
    }


def after_first_write(frames: dict) -> dict[str, dict[str, list[float]]]:
    """Drop samples taken before both modules wrote (capacity reads 0)."""
    battery, monitor = frames["battery"], frames["monitor"]
    keep = [
        index
        for index in range(len(battery["storageLevel"]))
        if battery["storageCapacity"][index] == CAPACITY_J
        and monitor["storageCapacity"][index] == -1.0
    ]
    return {
        key: {column: [values[i] for i in keep] for column, values in frame.items()}
        for key, frame in frames.items()
    }


class TestAbsentSection:
    def test_no_monitor_declared_builds_no_monitor(self):
        plain = ScenarioRunner(validate_scenario(document(budget()))).build()
        metered = ScenarioRunner(
            validate_scenario(document(budget({"name": "meter"})))
        ).build()
        assert "sc1_meter" in metered.context.modules_by_tag
        added = set(metered.context.modules_by_tag) - set(plain.context.modules_by_tag)
        assert added == {"sc1_meter"}

    def test_no_power_section_builds_neither(self):
        built = ScenarioRunner(validate_scenario(document(None))).build()
        assert not [tag for tag in built.context.modules_by_tag if "battery" in tag]
        assert not [tag for tag in built.context.modules_by_tag if "Monitor" in tag]


class TestMonitorReadings:
    def test_a_wheel_load_reaches_both_books(self):
        """Per-wheel load nodes feed both the battery and the monitor."""

        def wheels_cost(load_wheels: bool) -> float:
            power = budget({"initial_charge_J": 0.0})
            power["loads"]["wheels"] = load_wheels
            power["loads"]["wheel_base_w"] = 3.0
            craft = document(power)
            craft["spacecraft"][0]["effectors"] = [
                {
                    "type": "reactionWheels",
                    "inertia": 0.2,
                    "wheels": [
                        {"direction_B": [1.0, 0.0, 0.0]},
                        {"direction_B": [0.0, 1.0, 0.0]},
                        {"direction_B": [0.0, 0.0, 1.0]},
                    ],
                }
            ]
            frames = fly_power(craft, 20.0)
            return float(frames["monitor"]["currentNetPower"][-1])

        metered = wheels_cost(True)
        unmetered = wheels_cost(False)
        assert unmetered - metered == pytest.approx(9.0, abs=1e-9)

    def test_two_accumulators_differ_only_by_their_first_reading(self):
        frames = after_first_write(
            fly_power(document(budget({"initial_charge_J": 100.0})), 120.0)
        )
        battery, monitor = frames["battery"], frames["monitor"]
        start = CAPACITY_J * INITIAL_FRACTION - 100.0
        levels = [
            b - m
            for b, m in zip(
                battery["storageLevel"], monitor["storageLevel"], strict=True
            )
        ]
        assert max(abs(level - start) for level in levels) < 1e-6
        watts = [
            abs(b - m)
            for b, m in zip(
                battery["currentNetPower"], monitor["currentNetPower"], strict=True
            )
        ]
        assert max(watts[1:]) < 1e-12

    def test_a_monitor_counts_from_its_declared_level(self):
        high = after_first_write(
            fly_power(document(budget({"initial_charge_J": 250.0})), 20.0)
        )["monitor"]
        low = after_first_write(
            fly_power(document(budget({"initial_charge_J": 100.0})), 20.0)
        )["monitor"]
        gaps = [
            high_level - low_level
            for high_level, low_level in zip(
                high["storageLevel"], low["storageLevel"], strict=True
            )
        ]
        assert max(abs(gap - 150.0) for gap in gaps) < 1e-6

    def test_the_monitor_does_not_know_the_pack_size(self):
        frames = after_first_write(
            fly_power(document(budget({"initial_charge_J": 0.0})), 20.0)
        )
        assert set(frames["monitor"]["storageCapacity"]) == {-1.0}
        assert set(frames["battery"]["storageCapacity"]) == {CAPACITY_J}
