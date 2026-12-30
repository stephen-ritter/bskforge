#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Power build-phase tests: absent section, budget physics, read-only wiring."""

import numpy as np
import pytest

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner
from bskforge.schema.root import ScenarioConfig

# The sun sits at +X, 1 AU: a spacecraft near -X is in eclipse.


def power_scenario(space: dict) -> ScenarioConfig:
    """One spacecraft around Earth with ``space`` merged into its section."""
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
    craft.update(space)
    return validate_scenario(
        {
            "simulation": {"name": "power-test", "duration": 300.0},
            "world": {"sun": {"position": [1.496e11, 0.0, 0.0]}},
            "spacecraft": [craft],
        }
    )


def fly(config, seconds: float):
    """Build and run raw; return the context with final messages written."""
    built = ScenarioRunner(config).build()
    built.context.sim.ConfigureStopTime(int(seconds * 1e9))
    built.context.sim.InitializeSimulation()
    built.context.sim.ExecuteSimulation()
    return built.context


def battery_state(ctx):
    """(level_fraction, net_watts) from the battery's own last message."""
    msg = ctx.modules_by_tag["sc1_battery"].batPowerOutMsg.read()
    return msg.storageLevel / msg.storageCapacity, msg.currentNetPower


WHEELS = {
    "type": "reactionWheels",
    "inertia": 0.2,
    "wheels": [
        {"direction_B": [1.0, 0.0, 0.0]},
        {"direction_B": [0.0, 1.0, 0.0]},
        {"direction_B": [0.0, 0.0, 1.0]},
    ],
}


class TestAbsentSection:
    def test_omitted_power_builds_nothing(self):
        """Without ``[spacecraft.power]`` no power module is built."""
        built = ScenarioRunner(power_scenario({})).build()
        power_tags = [
            tag
            for tag in built.context.modules_by_tag
            if tag.endswith(("_battery", "_array", "_hk")) or "_rwp" in tag
        ]
        assert power_tags == []

    def test_default_power_section_builds_all_modules(self):
        """``[spacecraft.power]`` alone: battery, array, housekeeping, wheels."""
        config = power_scenario({"power": {}, "effectors": [WHEELS]})
        built = ScenarioRunner(config).build()
        mods = built.context.modules_by_tag
        for tag in ("sc1_battery", "sc1_array", "sc1_hk"):
            assert tag in mods, f"{tag} missing from a declared power section"
        rwp = sorted(tag for tag in mods if tag.startswith("sc1_rwp"))
        assert rwp == ["sc1_rwp0", "sc1_rwp1", "sc1_rwp2"]


class TestBudgetPhysics:
    def test_sunlit_panel_pays_for_the_bus(self):
        """A sun-facing panel charges the battery with positive net power."""
        config = power_scenario(
            {
                "power": {
                    "battery": {"capacity_ws": 36000.0, "initial_fraction": 0.5},
                    "array": {"nHat_B": [1.0, 0.0, 0.0]},
                },
                "effectors": [WHEELS],
            }
        )
        ctx = fly(config, 300.0)
        panel_w = ctx.modules_by_tag["sc1_array"].nodePowerOutMsg.read().netPower
        # 4 m^2 * 0.28 * ~1361 W/m^2 is ~1.5 kW.
        assert panel_w > 1000.0, f"sunlit panel earned only {panel_w} W"
        level, net = battery_state(ctx)
        assert net > 0.0, "sunlit bus reported a deficit"
        assert level > 0.9, f"battery did not charge in sunlight: {level}"

    def test_eclipse_spends_the_storage(self):
        """In eclipse the array produces nothing and the battery drains."""
        config = power_scenario(
            {
                "orbit": {
                    "type": "rv",
                    "rv": {
                        "position": [-7.0e6, 0.0, 0.0],
                        "velocity": [0.0, -7546.1, 0.0],
                    },
                },
                "power": {
                    "battery": {"capacity_ws": 36000.0, "initial_fraction": 0.5},
                    "loads": {"housekeeping_w": 12.0, "wheels": False},
                },
            }
        )
        ctx = fly(config, 300.0)
        panel_w = ctx.modules_by_tag["sc1_array"].nodePowerOutMsg.read().netPower
        assert abs(panel_w) < 1e-6, f"array earned {panel_w} W inside the shadow"
        level, net = battery_state(ctx)
        assert net == pytest.approx(-12.0, abs=1e-6)
        # 12 W for 300 s drains 3.6 kJ from 18 kJ of 36 kJ capacity.
        assert level == pytest.approx(0.4, abs=0.01), f"stored charge drifted: {level}"

    def test_wheels_are_a_second_load(self):
        """With wheels declared as loads, the same eclipse drains faster."""
        eclipse_power = {
            "battery": {"capacity_ws": 36000.0, "initial_fraction": 0.5},
            "loads": {"housekeeping_w": 12.0},
        }
        orbit = {
            "type": "rv",
            "rv": {"position": [-7.0e6, 0.0, 0.0], "velocity": [0.0, -7546.1, 0.0]},
        }
        with_wheels = fly(
            power_scenario(
                {"orbit": orbit, "power": eclipse_power, "effectors": [WHEELS]}
            ),
            300.0,
        )
        without = fly(
            power_scenario(
                {
                    "orbit": orbit,
                    "power": {
                        "battery": {
                            "capacity_ws": 36000.0,
                            "initial_fraction": 0.5,
                        },
                        "loads": {"housekeeping_w": 12.0, "wheels": False},
                    },
                }
            ),
            300.0,
        )
        spent_with = 0.5 - battery_state(with_wheels)[0]
        spent_without = 0.5 - battery_state(without)[0]
        # three 5 W wheel baselines on top of 12 W housekeeping.
        assert spent_with > 2.0 * spent_without, (spent_with, spent_without)


ECLIPSE_ORBIT = {
    "type": "rv",
    "rv": {"position": [-7.0e6, 0.0, 0.0], "velocity": [0.0, -7546.1, 0.0]},
}


class TestDeviceLoads:
    def test_each_device_is_a_tagged_sink_on_the_battery(self):
        """Two devices add their draw to the housekeeping load in eclipse."""
        config = power_scenario(
            {
                "orbit": ECLIPSE_ORBIT,
                "power": {
                    "battery": {"capacity_ws": 36000.0, "initial_fraction": 0.5},
                    "loads": {
                        "housekeeping_w": 12.0,
                        "wheels": False,
                        "devices": [
                            {"name": "camera", "power_w": 6.0},
                            {"name": "heater", "power_w": 2.0},
                        ],
                    },
                },
            }
        )
        ctx = fly(config, 60.0)
        camera = ctx.modules_by_tag["sc1_dev_camera"].nodePowerOutMsg.read()
        assert camera.netPower == pytest.approx(-6.0)
        _level, net = battery_state(ctx)
        assert net == pytest.approx(-20.0, abs=1e-6)

    def test_a_device_switched_off_draws_nothing(self):
        """``powerStatus = 0`` on a device sink removes its draw."""
        config = power_scenario(
            {
                "orbit": ECLIPSE_ORBIT,
                "power": {
                    "loads": {
                        "housekeeping_w": 12.0,
                        "wheels": False,
                        "devices": [{"name": "camera", "power_w": 6.0}],
                    },
                },
            }
        )
        built = ScenarioRunner(config).build()
        built.context.modules_by_tag["sc1_dev_camera"].powerStatus = 0
        built.context.sim.ConfigureStopTime(int(10e9))
        built.context.sim.InitializeSimulation()
        built.context.sim.ExecuteSimulation()
        _level, net = battery_state(built.context)
        assert net == pytest.approx(-12.0, abs=1e-6)

    def test_duplicate_device_names_are_refused(self):
        """Two devices with one name are refused before anything builds."""
        with pytest.raises(ConfigError, match="duplicate device names"):
            power_scenario(
                {
                    "power": {
                        "loads": {
                            "devices": [
                                {"name": "camera", "power_w": 6.0},
                                {"name": "camera", "power_w": 2.0},
                            ]
                        }
                    }
                }
            )


def with_module(module: str, **space) -> dict:
    """A vehicle whose battery feeds one module named ``scanner``."""
    return {
        "power": {"loads": {"housekeeping_w": 0.0, "modules": ["scanner"]}},
        "modules": [{"module": module, "name": "scanner", **space}],
    }


SINK = "Basilisk.simulation.simplePowerSink.SimplePowerSink"


class TestModuleLoads:
    """[spacecraft.power.loads] modules puts the vehicle's modules on its battery."""

    def test_a_module_that_draws_drains_the_battery_until_told_it_is_off(self):
        from Basilisk.architecture import messaging

        config = power_scenario(with_module(SINK, settings={"nodePowerOut": -20.0}))
        ctx = ScenarioRunner(config).build().context
        ctx.modules_by_tag["sc1_array"].panelEfficiency = 0.0
        told = messaging.DeviceStatusMsg()
        told.write(messaging.DeviceStatusMsgPayload(deviceStatus=1))
        ctx.modules_by_tag["sc1_scanner"].nodeStatusInMsg.subscribeTo(told)
        ctx.sim.InitializeSimulation()
        ctx.sim.ConfigureStopTime(int(100e9))
        ctx.sim.ExecuteSimulation()
        level, net = battery_state(ctx)
        assert net == pytest.approx(-20.0)
        told.write(messaging.DeviceStatusMsgPayload(deviceStatus=0))
        ctx.sim.ConfigureStopTime(int(200e9))
        ctx.sim.ExecuteSimulation()
        after, net = battery_state(ctx)
        assert net == 0.0
        assert after == pytest.approx(level, abs=1e-3)

    def test_the_monitor_counts_the_module_too(self):
        space = with_module(SINK, settings={"nodePowerOut": -20.0})
        space["power"]["monitor"] = {}
        ctx = fly(power_scenario(space), 10.0)
        monitor = ctx.modules_by_tag["sc1_powerMonitor"].batPowerOutMsg.read()
        assert monitor.currentNetPower == pytest.approx(battery_state(ctx)[1])

    def test_a_load_that_names_no_module_is_refused(self):
        space = with_module(SINK)
        space["power"]["loads"]["modules"] = ["scaner"]
        with pytest.raises(ConfigError, match="scanner"):
            power_scenario(space)

    def test_a_module_that_reports_no_draw_is_refused(self):
        config = power_scenario(with_module("Basilisk.simulation.simpleNav.SimpleNav"))
        with pytest.raises(BuildError, match="nodePowerOutMsg"):
            ScenarioRunner(config).build()


class TestReadOnly:
    # Derivatives written at the end of the first step; their t0 sample is
    # uninitialized memory, so it is excluded from the exact comparison.
    _UNWRITTEN_AT_T0 = ("omegaDot_BN_B", "nonConservativeAccelpntB_B")

    def test_power_watches_and_never_touches(self):
        """Adding a power section leaves the exported spacecraft state identical."""
        wheels = power_scenario({"effectors": [WHEELS]})
        charged = power_scenario({"effectors": [WHEELS], "power": {}})
        bare = ScenarioRunner(wheels).run(duration=120.0).frames["sc1.state"]
        lit = ScenarioRunner(charged).run(duration=120.0).frames["sc1.state"]
        assert lit.columns.tolist() == bare.columns.tolist()

        unwritten = [
            name
            for name in lit.columns
            if any(name.startswith(field) for field in self._UNWRITTEN_AT_T0)
        ]
        assert len(unwritten) == 6, (
            f"expected both derivative vectors, found {unwritten}"
        )
        compared = [name for name in lit.columns if name not in unwritten]
        assert np.array_equal(lit[compared].to_numpy(), bare[compared].to_numpy())

        # From the second sample on the derivatives must match exactly too.
        assert np.array_equal(
            lit[unwritten].to_numpy()[1:], bare[unwritten].to_numpy()[1:]
        )


class TestRefusals:
    def test_zero_panel_normal_refused_at_load(self):
        with pytest.raises(ConfigError, match="zero vector"):
            power_scenario({"power": {"array": {"nHat_B": [0.0, 0.0, 0.0]}}})

    def test_loads_that_load_nothing_refused(self):
        with pytest.raises(ConfigError, match="no load"):
            power_scenario(
                {"power": {"loads": {"housekeeping_w": 0.0, "wheels": False}}}
            )

    def test_unknown_power_key_refused(self):
        with pytest.raises(ConfigError, match="generator"):
            power_scenario({"power": {"generator": "rtg"}})
