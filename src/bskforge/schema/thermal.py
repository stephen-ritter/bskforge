#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Thermal nodes and temperature gauges: ``[spacecraft.thermal]``.

A node is simulated thermal state (a panel or a wheel motor); a gauge is a
thermometer reading one node with optional noise and faults. Temperatures are
Celsius, as in Basilisk's thermal modules. Gauge sigmas are the stationary
one-sigma of the reported error; the builder converts to ``senNoiseStd``.
"""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3

GAUGE_FAULTS = ("nominal", "stuck_current", "stuck_value", "spiking")


class ThermalNodeConfig(PassthroughModel):
    """A body-mounted thermal node: ``[[spacecraft.thermal.sensors]]``.

    Integrates absorbed sunlight and dissipated power against radiated heat.

    Attributes:
        name: Node name; a gauge's ``reads`` refers to it.
        normal_B: Surface normal in the body frame.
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

    Heats from the wheel's commanded torque, so it stays at ambient unless the
    control torque is allocated to the wheels.

    Attributes:
        wheel: Label of the wheel whose state message drives this node.
        efficiency: Motor efficiency; the losses heat the motor.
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
        reads: Name of the node this gauge reads.
        noise_sigma_C: Stationary one-sigma of the reported error [deg C].
        correlation_time_s: Error correlation time; without it the error is
            redrawn every call.
        walk_limit_C: Clamp on the error magnitude; unset means unbounded.
        fault_state: ``nominal``, ``stuck_current``, ``stuck_value`` or
            ``spiking``.
        stuck_value_C: Reported value under ``"stuck_value"``.
        spike_probability: Chance per call of a spike under ``"spiking"``.
        spike_amount: Reading multiplier under ``"spiking"``.
        rng_seed: Error-process RNG seed.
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
    """``[spacecraft.thermal]``: thermal nodes and the gauges that read them.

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
