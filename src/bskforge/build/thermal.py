#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Thermal build phase: nodes that get hot, and the gauges that report them.

A node is plant. ``sensorThermal`` integrates absorbed sunlight and
dissipated power against radiation to deep space; ``motorThermal`` warms as
a wheel's own losses accumulate. Both publish a plain ``TemperatureMsg``, so
nothing here needs to know what a thermometer is.

A gauge is ``tempMeasurement``: it reads one node's message and writes a
report that may carry noise, a bias, a clamp, or a fault. The gauge's error
model is Basilisk's; the conversion from a declared stationary sigma to the
per-call innovation is shared with the sensors, so one datasheet number means
the same thing on an IMU and on a thermometer.

Absence law: no ``[spacecraft.thermal]``, no module. A craft that never
speaks of degrees keeps the dynamics task it had before thermal existed.
"""

from __future__ import annotations

from typing import Any

from Basilisk.simulation import motorThermal, sensorThermal, tempMeasurement

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import ensure_eclipse_msg
from bskforge.build.registry import apply_params
from bskforge.build.sensors import _markov_step
from bskforge.errors import BuildError
from bskforge.schema.thermal import (
    MotorThermalConfig,
    TemperatureGaugeConfig,
    ThermalNodeConfig,
)

# Nodes before gauges: within one tick a thermometer reports the temperature
# its node actually reached this tick, not the one it read last tick.
_NODE_PRIORITY = 40
_GAUGE_PRIORITY = 30

# tempMeasurement's own enum, mirrored: the wheel exports no constants.
_FAULTS = {"nominal": 0, "stuck_current": 1, "stuck_value": 2, "spiking": 3}


def build_thermal(ctx: SimContext) -> None:
    """Build every thermal node and thermometer of each vehicle declaring one.

    Args:
        ctx: Build context, with hubs, environment and effectors already
            built: a node needs the hub state and the sun, a motor node needs
            the wheel's own state message.
    """
    for bundle in ctx.bundles.values():
        section = bundle.config.thermal
        if section is None:
            continue
        sources: dict[str, Any] = {}
        for node in section.sensors:
            sources[node.name] = _build_node(ctx, bundle, node)
        for motor in section.motors:
            sources[motor.wheel] = _build_motor(ctx, bundle, motor)
        for gauge in section.gauges:
            _build_gauge(ctx, bundle, gauge, sources[gauge.reads])


def _build_node(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: ThermalNodeConfig
) -> object:
    """Attach one body-mounted thermal node to the hub."""
    node = sensorThermal.SensorThermal()
    node.ModelTag = f"{bundle.config.name}_{cfg.name}"
    node.T_0 = cfg.initial_temperature_C
    node.sensorMass = cfg.mass_kg
    node.sensorSpecificHeat = cfg.specific_heat
    node.sensorArea = cfg.area_m2
    node.sensorEmissivity = cfg.emissivity
    node.sensorAbsorptivity = cfg.absorptivity
    node.nHat_B = list(cfg.normal_B)
    node.sensorPowerDraw = cfg.dissipated_power_W
    node.stateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    node.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    node.sunEclipseInMsg.subscribeTo(ensure_eclipse_msg(ctx, bundle))
    apply_params(node, cfg.params, f"thermal node {node.ModelTag!r}")
    ctx.add_dyn(node, priority=_NODE_PRIORITY)
    ctx.register_tag(node.ModelTag, node)
    return node


def _build_motor(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: MotorThermalConfig
) -> object:
    """Attach one wheel-motor thermal node to that wheel's state message."""
    if bundle.rw is None:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: a motor thermal node needs "
            "reaction wheels; none are fitted"
        )
    labels = list(bundle.rw.factory.rwList.keys())
    if cfg.wheel not in labels:
        raise BuildError(
            f"spacecraft {bundle.config.name!r}: motor thermal node names "
            f"wheel {cfg.wheel!r}; this craft has {labels}"
        )
    motor = motorThermal.MotorThermal()
    motor.ModelTag = f"{bundle.config.name}_{cfg.wheel}_motor"
    motor.ambientTemperature = cfg.ambient_temperature_C
    motor.ambientThermalResistance = cfg.ambient_thermal_resistance_C_per_W
    motor.motorHeatCapacity = cfg.heat_capacity_J_per_C
    motor.efficiency = cfg.efficiency
    motor.currentTemperature = cfg.initial_temperature_C
    motor.rwStateInMsg.subscribeTo(
        bundle.rw.effector.rwOutMsgs[labels.index(cfg.wheel)]
    )
    apply_params(motor, cfg.params, f"thermal node {motor.ModelTag!r}")
    ctx.add_dyn(motor, priority=_NODE_PRIORITY)
    ctx.register_tag(motor.ModelTag, motor)
    return motor


def _build_gauge(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: TemperatureGaugeConfig,
    source: Any,
) -> None:
    """Attach one thermometer to one node's message."""
    gauge = tempMeasurement.TempMeasurement()
    gauge.ModelTag = f"{bundle.config.name}_{cfg.name}"
    gauge.tempInMsg.subscribeTo(source.temperatureOutMsg)
    gauge.senBias = cfg.bias_C
    if cfg.noise_sigma_C is not None:
        dt = ctx.config.simulation.dt.dynamics
        phi, innovation = _markov_step(cfg.noise_sigma_C, cfg.correlation_time_s, dt)
        gauge.senNoiseStd = innovation
        if phi:
            gauge.setAMatrix([phi])
    if cfg.walk_limit_C is not None:
        gauge.walkBounds = cfg.walk_limit_C
    gauge.faultState = _FAULTS[cfg.fault_state]
    if cfg.stuck_value_C is not None:
        gauge.stuckValue = cfg.stuck_value_C
    if cfg.spike_probability is not None:
        gauge.spikeProbability = cfg.spike_probability
    if cfg.spike_amount is not None:
        gauge.spikeAmount = cfg.spike_amount
    if cfg.rng_seed is not None:
        gauge.RNGSeed = int(cfg.rng_seed)
    apply_params(gauge, cfg.params, f"temperature gauge {gauge.ModelTag!r}")
    ctx.add_dyn(gauge, priority=_GAUGE_PRIORITY)
    ctx.register_tag(gauge.ModelTag, gauge)


__all__ = ["build_thermal"]
