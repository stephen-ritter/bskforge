#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Power build-phase tests: the absence law, the budget's physics, refusal."""

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner
from bskforge.schema.root import ScenarioConfig

# Sun is the fixed inertial point of every non-SPICE world; +X at 1 AU
# is the default, so "sunlit" means a craft near +X and "eclipsed" a
# craft near -X with the planet between it and the sun.


def power_scenario(space: dict) -> ScenarioConfig:
    """Validate one scenario: a single craft around Earth, ``space`` merged."""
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


class TestAbsenceLaw:
    def test_omitted_power_builds_nothing(self):
        """No ``[spacecraft.power]``: no battery, no array, no sink - nothing."""
        built = ScenarioRunner(power_scenario({})).build()
        power_tags = [
            tag
            for tag in built.context.modules_by_tag
            if tag.endswith(("_battery", "_array", "_hk")) or "_rwp" in tag
        ]
        assert power_tags == []

    def test_declared_default_plant_builds_its_family(self):
        """``[spacecraft.power]`` alone: battery, array, housekeeping, wheels."""
        config = power_scenario({"power": {}, "effectors": [WHEELS]})
        built = ScenarioRunner(config).build()
        mods = built.context.modules_by_tag
        for tag in ("sc1_battery", "sc1_array", "sc1_hk"):
            assert tag in mods, f"{tag} missing from a declared plant"
        rwp = sorted(tag for tag in mods if tag.startswith("sc1_rwp"))
        assert rwp == ["sc1_rwp0", "sc1_rwp1", "sc1_rwp2"]


class TestBudgetPhysics:
    def test_sunlit_panel_pays_for_the_bus(self):
        """Panel normal at the sun: the battery climbs and net power is up."""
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
        # 4 m^2 * 0.28 * ~1361 W/m^2 faces the sun dead-on: ~1.5 kW earned.
        assert panel_w > 1000.0, f"sunlit panel earned only {panel_w} W"
        level, net = battery_state(ctx)
        assert net > 0.0, "sunlit bus reported a deficit"
        assert level > 0.9, f"battery did not charge in sunlight: {level}"

    def test_eclipse_spends_the_storage(self):
        """Behind the planet: the array earns nothing and the tank drains."""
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
        # 12 W for 300 s is 3.6 kJ of an 18 kJ start: 0.8 fraction left.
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
        # three 5 W baselines against 12 W housekeeping: >2x the drain.
        assert spent_with > 2.0 * spent_without, (spent_with, spent_without)


class TestReadOnlyLaw:
    # Two of the exported fields are derivatives the dynamics writes at the END of
    # its first step: until then the message slot holds whatever the allocator left
    # there. Observed as 6.86e-310 - a denormal, not a number any law could be
    # about - and the reason this test failed one run in three, at random, on
    # scenarios that differ in nothing but whether a power section is watching.
    # Everything the simulation actually computed is still compared exactly; these
    # two columns at the first sample are the only cells exempted, and the loop
    # below proves they are identical from the second sample on, so the exemption
    # cannot hide a real difference.
    _UNWRITTEN_AT_T0 = ("omegaDot_BN_B", "nonConservativeAccelpntB_B")

    def test_power_watches_and_never_touches(self):
        """The same craft with and without a power section flies identical
        state: the budget reads the mission's messages and writes nothing
        back. Exact frame-for-frame equality, because a read-only graph
        cannot drift - and the comparison rides the yard's own recorder
        frames, the state as it is actually exported."""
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

        # From the step that writes them onward, the derivatives are state like any
        # other: equal exactly, or the power section moved the craft and said it
        # did not.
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
