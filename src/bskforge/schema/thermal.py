#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Thermal state and the thermometers that read it: ``[spacecraft.thermal]``.

Two kinds of thing live here and the difference is the point. A *node* is
plant: a body-mounted panel that heats under sunlight and radiates to deep
space, or a reaction-wheel motor that warms as its own losses accumulate. A
*gauge* is an instrument: it reads one node through the node's own message
and reports a number that may be noisy, biased, stuck or spiking. A node
without a gauge is a truth the operator never sees; a gauge without a node
names something that does not exist and is refused.

Omitted means no thermal modules at all — no node, no thermometer — so a
scenario that never speaks of degrees keeps the graph, the cadence and the
digests it had before thermal existed.

Temperatures are Celsius because that is what Basilisk's thermal modules
declare: the payload says ``[Celsius]``, the nodes say ``[C]``, and the gauge's
bias, noise and stuck value say ``[C]``. The declared number is handed over
unchanged; RF fields are kelvin, and every field name carries its scale.

``sensorThermal`` radiates ``emissivity * sigma * area * T**4`` against the
number it is given, so a node at 0 deg C radiates nothing: a node is a
temperature state with a gauge on it, not a thermal balance. ``motorThermal``
sheds heat through a resistance, where a Celsius degree and a kelvin are the
same size.

Sigmas are the stationary one-sigma of the reported error, the same convention
the sensors use: with ``correlation_time_s`` the error remembers, without it
the error is redrawn every call. Basilisk's own ``senNoiseStd`` is the per-call
innovation, so the builder converts.
"""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3

GAUGE_FAULTS = ("nominal", "stuck_current", "stuck_value", "spiking")


class ThermalNodeConfig(PassthroughModel):
    """A body-mounted thermal node: ``[[spacecraft.thermal.sensors]]``.

    The node integrates absorbed sunlight and dissipated power against
    radiated heat, so it warms in sun and cools in eclipse without anyone
    writing a curve.

    Attributes:
        name: Node name; the gauge's ``reads`` refers to it.
        initial_temperature_C: Temperature at t=0.
        mass_kg: Node mass.
        specific_heat: Specific heat [J/(kg*K)].
        area_m2: Radiating area.
        emissivity: Infra-red emissivity, in [0, 1].
        absorptivity: Solar absorptivity, in [0, 1].
        normal_B: Surface normal in the body frame; sets what the sun sees.
        dissipated_power_W: Internal heat source.
    """

    name: str
    initial_temperature_C: float = Field(20.0, gt=-273.15, description="T_0 [deg C]")
    mass_kg: float = Field(0.5, gt=0, description="sensorMass [kg]")
    specific_heat: float = Field(900.0, gt=0, description="sensorSpecificHeat [J/kg/K]")
    area_m2: float = Field(0.04, gt=0, description="sensorArea [m^2]")
    emissivity: float = Field(0.90, gt=0, le=1, description="sensorEmissivity [-]")
    absorptivity: float = Field(0.40, gt=0, le=1, description="sensorAbsorptivity [-]")
    normal_B: Vec3 = [1.0, 0.0, 0.0]
    dissipated_power_W: float = Field(0.0, ge=0, description="sensorPowerDraw [W]")


class MotorThermalConfig(PassthroughModel):
    """One wheel's motor heat: ``[[spacecraft.thermal.motors]]``.

    The node heats on the wheel's rate times the torque it was *commanded*
    (``u_current``), so it is warm only when the control law routes through a
    wheel allocation stage. A law that drives the hub directly commands no
    wheel, and the node reads ambient forever: correct for that vehicle, and a
    gauge on it grades a tautology.

    Attributes:
        wheel: Label of the wheel whose state message drives this node; a
            vehicle with no wheel of that name is refused.
        ambient_temperature_C: Temperature the motor sheds heat toward.
        ambient_thermal_resistance_C_per_W: Conduction path to ambient.
        heat_capacity_J_per_C: Motor heat capacity.
        efficiency: Motor efficiency; the losses are what heats it.
        initial_temperature_C: Temperature at t=0.
    """

    wheel: str
    ambient_temperature_C: float = Field(
        20.0, gt=-273.15, description="ambientTemperature [deg C]"
    )
    ambient_thermal_resistance_C_per_W: float = Field(
        8.0, gt=0, description="ambientThermalResistance [deg C/W]"
    )
    heat_capacity_J_per_C: float = Field(
        20.0, gt=0, description="motorHeatCapacity [J/deg C]"
    )
    efficiency: float = Field(0.75, gt=0, lt=1, description="efficiency [-]")
    initial_temperature_C: float = Field(
        20.0, gt=-273.15, description="currentTemperature [deg C]"
    )


class TemperatureGaugeConfig(PassthroughModel):
    """A thermometer reporting one node: ``[[spacecraft.thermal.gauges]]``.

    Attributes:
        name: Gauge ModelTag suffix; unique within the vehicle.
        reads: Name of the node this gauge is attached to.
        noise_sigma_C: Stationary one-sigma of the reported error [deg C].
        correlation_time_s: How long the error remembers [s]; without it the
            error is redrawn every call.
        bias_C: Fixed offset added to every reading [deg C].
        walk_limit_C: Clamp on the error magnitude [deg C]; unset means unbounded.
        fault_state: ``nominal``, ``stuck_current`` (frozen at the reading
            when the fault was raised), ``stuck_value`` or ``spiking``.
        stuck_value_C: Reported value under ``"stuck_value"``.
        spike_probability: Chance per call of a spike under ``"spiking"``.
        spike_amount: Factor the reading is multiplied by under ``"spiking"``.
        rng_seed: Error-process RNG seed; two gauges sharing a seed report
            the same error realization.
    """

    name: str
    reads: str
    noise_sigma_C: float | None = Field(None, ge=0, description="senNoiseStd [deg C]")
    correlation_time_s: float | None = Field(None, gt=0)
    bias_C: float = Field(0.0, description="senBias [deg C]")
    walk_limit_C: float | None = Field(None, description="walkBounds [deg C]")
    fault_state: str = Field("nominal")
    stuck_value_C: float | None = Field(None)
    spike_probability: float | None = Field(None, ge=0, le=1)
    spike_amount: float | None = Field(None, gt=0)
    rng_seed: int | None = None

    @model_validator(mode="after")
    def _check_faults(self) -> TemperatureGaugeConfig:
        if self.fault_state not in GAUGE_FAULTS:
            raise ValueError(
                f"temperature gauge {self.name!r}: fault_state must be one of "
                + ", ".join(f"``{f}``" for f in GAUGE_FAULTS)
            )
        if self.correlation_time_s is not None and self.noise_sigma_C is None:
            raise ValueError(
                f"temperature gauge {self.name!r}: correlation_time_s needs "
                "noise_sigma_C; nothing is remembered about an error that "
                "was never declared"
            )
        if self.fault_state == "stuck_value" and self.stuck_value_C is None:
            raise ValueError(
                f"temperature gauge {self.name!r}: stuck_value needs stuck_value_C"
            )
        if self.fault_state == "spiking" and self.spike_amount is None:
            raise ValueError(
                f"temperature gauge {self.name!r}: spiking needs spike_amount"
            )
        return self


class ThermalSection(ScenarioModel):
    """``[spacecraft.thermal]``: what gets hot and what reports it.

    Attributes:
        sensors: Body-mounted thermal nodes.
        motors: Reaction-wheel motor nodes.
        gauges: Thermometers, each reading one node by name.
    """

    sensors: list[ThermalNodeConfig] = Field(default_factory=list)
    motors: list[MotorThermalConfig] = Field(default_factory=list)
    gauges: list[TemperatureGaugeConfig] = Field(default_factory=list)

    @model_validator(mode="after")
    def _check_gauges(self) -> ThermalSection:
        nodes = [node.name for node in self.sensors]
        nodes += [motor.wheel for motor in self.motors]
        for gauge in self.gauges:
            if gauge.reads not in nodes:
                raise ValueError(
                    f"temperature gauge {gauge.reads!r} reads a node that is "
                    f"not on this craft; declared nodes: {sorted(nodes)}"
                )
        dupes = {n for n in nodes if nodes.count(n) > 1}
        if dupes:
            raise ValueError(f"duplicate thermal node names: {sorted(dupes)}")
        return self


__all__ = [
    "GAUGE_FAULTS",
    "MotorThermalConfig",
    "TemperatureGaugeConfig",
    "ThermalNodeConfig",
    "ThermalSection",
]
