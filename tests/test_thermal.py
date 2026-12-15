#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Thermal nodes and the thermometers that report them.

A node is plant: it warms under sunlight and dissipation and cools by
radiating. A gauge is an instrument on one node's message, and a gauge with
nothing declared reports the node exactly. The pair is the yard's standing
divide in miniature - what is true, and what the craft says.
"""

from __future__ import annotations

import numpy as np
import pytest
from Basilisk.utilities import macros

from bskforge.errors import BuildError, ConfigError
from bskforge.export import frames_from_recorders
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

NODE = {
    "name": "panel",
    "initial_temperature_C": 20.0,
    "mass_kg": 0.5,
    "specific_heat": 900.0,
    "area_m2": 0.04,
    "emissivity": 0.9,
    "absorptivity": 0.4,
    "normal_B": [1.0, 0.0, 0.0],
}

WHEELS = {
    "type": "reactionWheels",
    "inertia": 0.2,
    "wheels": [
        {"direction_B": [1.0, 0.0, 0.0]},
        {"direction_B": [0.0, 1.0, 0.0]},
        {"direction_B": [0.0, 0.0, 1.0]},
    ],
}


def document(thermal=None, wheels=False, slewing=False, allocating=False) -> dict:
    """One craft, optionally with wheels, a slew to fly and a thermal section.

    ``allocating`` routes the control law's torque through the wheel
    allocation stage; without it the torque acts on the hub directly and no
    wheel is commanded.
    """
    craft = {
        "name": "sc1",
        "orbit": {"type": "elements", "elements": {"a": 7000e3}},
    }
    if wheels:
        craft["effectors"] = [WHEELS]
    if slewing:
        craft["attitude"] = {"initial": {"sigma_BN": [0.3, 0.1, 0.05]}}
        craft["fsw"] = {
            "estimator": {"type": "simpleNav"},
            "guidance": {"type": "inertial3D", "sigma_R0N": [0.0, 0.0, 0.0]},
            "control": {"type": "mrpFeedback", "k": 0.35, "p": 0.25},
        }
        if allocating:
            craft["fsw"]["allocation"] = {"type": "rwMotorTorque"}
    if thermal is not None:
        craft["thermal"] = thermal
    return {"simulation": {"duration": 120.0}, "spacecraft": [craft]}


def fly(doc: dict, duration: float, read: dict[str, str]) -> dict[str, np.ndarray]:
    """Fly ``doc`` and return one recorded column of the series named in ``read``.

    Args:
        doc: Scenario document.
        duration: Flight time in seconds.
        read: Maps a series name to ``"tag.messageName"``, optionally with a
            trailing column (``"tag.msg[0].u_current"``). The column is
            ``"temperature"`` unless named: every thermal message carries it,
            the wheel config log does not.
    """
    built = ScenarioRunner(validate_scenario(doc)).build()
    context = built.context
    columns = {}
    for name, address in read.items():
        parts = address.split(".")
        tag, message = parts[0], parts[1]
        column = parts[2] if len(parts) > 2 else "temperature"
        if message.endswith("]") and "[" in message:
            head, index = message[:-1].split("[")
            message = getattr(context.modules_by_tag[tag], head, None)
            if message is None:
                raise KeyError(f"{tag} has no {head}")
            message = message[int(index)]
        else:
            message = getattr(context.modules_by_tag[tag], message)
        columns[name] = column
        context.add_scenario_recorder(name, message)
    context.sim.ConfigureStopTime(macros.sec2nano(duration))
    context.sim.InitializeSimulation()
    context.sim.ExecuteSimulation()
    specs = [spec for spec in context.scenario_recorders if spec.key in read]
    return {
        key: frame[columns[key]].to_numpy()
        for key, frame in frames_from_recorders(specs).items()
    }


def gauge(**fields) -> dict:
    """A gauge on the ``panel`` node carrying ``fields``."""
    return {"name": "therm", "reads": "panel", **fields}


def with_node(**node_fields) -> dict:
    """A thermal section with the default node, overridden by ``node_fields``."""
    return {"sensors": [{**NODE, **node_fields}]}


def node_and_gauge(**gauge_fields) -> dict:
    """A thermal section with the default node and one gauge on it."""
    section = with_node()
    section["gauges"] = [gauge(**gauge_fields)]
    return section


class TestAbsenceLaw:
    def test_no_thermal_section_builds_no_thermal_module(self):
        plain = ScenarioRunner(validate_scenario(document())).build()
        hot = ScenarioRunner(validate_scenario(document(thermal=with_node()))).build()
        thermal_tags = [
            tag
            for tag in hot.context.modules_by_tag
            if tag not in plain.context.modules_by_tag
        ]
        # The node itself, plus at most the shared shadow the node asks for.
        assert "sc1_panel" in thermal_tags
        assert set(thermal_tags) <= {"sc1_panel", "eclipse", "sun"}

    def test_a_measured_craft_is_read_only(self):
        """A gauge reports a node; the node never learns it is read."""
        bare = fly(
            document(thermal=with_node()),
            60.0,
            {"node": "sc1_panel.temperatureOutMsg"},
        )
        measured = fly(
            document(thermal=node_and_gauge(noise_sigma_C=5.0)),
            60.0,
            {"node": "sc1_panel.temperatureOutMsg"},
        )
        assert measured["node"] == pytest.approx(bare["node"], abs=1e-12)


class TestNodePhysics:
    def test_the_node_starts_where_it_was_declared(self):
        series = fly(
            document(thermal=with_node(initial_temperature_C=15.5)),
            10.0,
            {"node": "sc1_panel.temperatureOutMsg"},
        )["node"]
        assert series[1] == pytest.approx(15.5, abs=1e-6)

    def test_a_celsius_number_reaches_the_module_unchanged(self):
        """No offset is applied: Basilisk's thermal modules read Celsius."""
        series = fly(
            document(thermal=with_node(initial_temperature_C=-10.0)),
            10.0,
            {"node": "sc1_panel.temperatureOutMsg"},
        )["node"]
        assert series[1] == pytest.approx(-10.0, abs=1e-6)

    def test_the_declared_properties_land_on_the_node(self):
        built = ScenarioRunner(
            validate_scenario(document(thermal=with_node(mass_kg=1.25, area_m2=0.08)))
        ).build()
        node = built.context.modules_by_tag["sc1_panel"]
        assert node.sensorMass == pytest.approx(1.25)
        assert node.sensorArea == pytest.approx(0.08)
        assert node.sensorEmissivity == pytest.approx(0.9)
        assert np.array(node.nHat_B).flatten() == pytest.approx([1.0, 0.0, 0.0])


class TestGaugeLaws:
    def test_an_undeclared_instrument_reports_the_node_exactly(self):
        series = fly(
            document(thermal=node_and_gauge()),
            60.0,
            {
                "node": "sc1_panel.temperatureOutMsg",
                "gauge": "sc1_therm.tempOutMsg",
            },
        )
        assert series["gauge"] == pytest.approx(series["node"], abs=1e-9)

    def test_a_bias_shifts_every_reading(self):
        series = fly(
            document(thermal=node_and_gauge(bias_C=3.0)),
            60.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        # The first recorded sample precedes the instrument's first write.
        assert series["gauge"][1:] - series["node"][1:] == pytest.approx(3.0, abs=1e-6)

    def test_a_declared_sigma_shows_up_as_scatter(self):
        series = fly(
            document(thermal=node_and_gauge(noise_sigma_C=2.0)),
            300.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        error = series["gauge"] - series["node"]
        assert np.std(error) == pytest.approx(2.0, rel=0.35)
        assert abs(np.corrcoef(error[1:], error[:-1])[0, 1]) < 0.3

    def test_a_correlation_time_makes_the_error_remember(self):
        series = fly(
            document(
                thermal=node_and_gauge(noise_sigma_C=2.0, correlation_time_s=60.0)
            ),
            300.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        error = series["gauge"] - series["node"]
        assert np.std(error) == pytest.approx(2.0, rel=0.35)
        assert np.corrcoef(error[1:], error[:-1])[0, 1] > 0.5

    def test_a_walk_limit_bounds_the_error(self):
        series = fly(
            document(thermal=node_and_gauge(noise_sigma_C=8.0, walk_limit_C=5.0)),
            300.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        assert np.max(np.abs(series["gauge"] - series["node"])) <= 5.0 + 1e-9

    def test_a_stuck_probe_reports_one_number(self):
        series = fly(
            document(
                thermal=node_and_gauge(fault_state="stuck_value", stuck_value_C=35.0)
            ),
            60.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        assert np.all(series["gauge"][1:] == pytest.approx(35.0))
        assert series["node"][-1] != pytest.approx(35.0)

    def test_a_frozen_probe_stops_following_the_node(self):
        series = fly(
            document(thermal=node_and_gauge(fault_state="stuck_current")),
            120.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        assert np.ptp(series["gauge"]) < 1e-9
        assert np.ptp(series["node"]) > 0.0

    def test_a_spiking_probe_multiplies_what_it_sees(self):
        series = fly(
            document(
                thermal=node_and_gauge(
                    fault_state="spiking", spike_probability=1.0, spike_amount=2.0
                )
            ),
            60.0,
            {"node": "sc1_panel.temperatureOutMsg", "gauge": "sc1_therm.tempOutMsg"},
        )
        assert series["gauge"][1:] == pytest.approx(2.0 * series["node"][1:], rel=1e-9)

    def test_one_seed_reports_one_realization(self):
        doc = document(thermal=node_and_gauge(noise_sigma_C=2.0, rng_seed=4242))
        first = fly(doc, 60.0, {"gauge": "sc1_therm.tempOutMsg"})["gauge"]
        second = fly(doc, 60.0, {"gauge": "sc1_therm.tempOutMsg"})["gauge"]
        other = fly(
            document(thermal=node_and_gauge(noise_sigma_C=2.0, rng_seed=99)),
            60.0,
            {"gauge": "sc1_therm.tempOutMsg"},
        )["gauge"]
        assert first == pytest.approx(second, abs=1e-12)
        assert not np.allclose(first, other)

    def test_a_gauge_on_nothing_is_refused(self):
        with pytest.raises(ConfigError, match="not on this craft"):
            validate_scenario(document(thermal={"gauges": [gauge()]}))

    def test_a_correlation_time_without_a_sigma_is_refused(self):
        with pytest.raises(ConfigError, match="needs noise_sigma_C"):
            validate_scenario(document(thermal=node_and_gauge(correlation_time_s=30.0)))


class TestMotorNode:
    def motor_section(self, **fields) -> dict:
        motor = {"wheel": "RW0", "efficiency": 0.6, "heat_capacity_J_per_C": 12.0}
        motor.update(fields)
        return {"motors": [motor]}

    def test_a_commanded_wheel_warms_its_motor(self):
        """The heat is the allocation stage's commanded torque times wheel rate."""
        doc = document(
            thermal=self.motor_section(), wheels=True, slewing=True, allocating=True
        )
        books = fly(
            doc,
            120.0,
            {
                "motor": "sc1_RW0_motor.temperatureOutMsg",
                "log": "sc1_rwEff.rwOutMsgs[0].u_current",
            },
        )
        assert np.abs(books["log"]).max() > 0.0, "the allocation commanded nothing"
        assert np.isfinite(books["motor"]).all()
        assert books["motor"][-1] > books["motor"][1]

    def test_a_motor_reads_ambient_when_nothing_was_commanded(self):
        """A control law driving the hub commands no wheel torque at all.

        ``motorThermal`` heats on ``Omega * u_current``, and ``u_current`` is
        the torque the wheel was told to produce, so a craft without an
        allocation reports ambient forever. That reading is the truth about
        the vehicle, not a broken node -- and it is why a motor gauge on a
        hub-driven craft grades a tautology.
        """
        doc = document(thermal=self.motor_section(), wheels=True, slewing=True)
        books = fly(
            doc,
            120.0,
            {
                "motor": "sc1_RW0_motor.temperatureOutMsg",
                "log": "sc1_rwEff.rwOutMsgs[0].u_current",
            },
        )
        assert np.abs(books["log"]).max() == pytest.approx(0.0)
        assert books["motor"][1:] == pytest.approx(20.0, abs=1e-9)

    def test_the_declared_motor_properties_land(self):
        built = ScenarioRunner(
            validate_scenario(document(thermal=self.motor_section(), wheels=True))
        ).build()
        motor = built.context.modules_by_tag["sc1_RW0_motor"]
        assert motor.efficiency == pytest.approx(0.6)
        assert motor.motorHeatCapacity == pytest.approx(12.0)
        assert motor.ambientThermalResistance == pytest.approx(8.0)

    def test_a_motor_on_a_wheel_this_craft_lacks_is_refused(self):
        with pytest.raises(BuildError, match="this craft has"):
            ScenarioRunner(
                validate_scenario(
                    document(thermal={"motors": [{"wheel": "RW9"}]}, wheels=True)
                )
            ).build()

    def test_a_motor_without_wheels_is_refused(self):
        with pytest.raises(BuildError, match="needs reaction wheels"):
            ScenarioRunner(
                validate_scenario(document(thermal={"motors": [{"wheel": "RW0"}]}))
            ).build()
