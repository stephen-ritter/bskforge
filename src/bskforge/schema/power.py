#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Electrical power: ``[spacecraft.power]`` - the budget a mission keeps.

A declared power section turns the craft from an energetically free ideal
into a budget: one body-mounted solar array earns watts when the sun
shines on its normal and the planet does not shadow it, one battery stores
joules and reports its level, and two loads spend - a constant housekeeping
sink and, when the craft has reaction wheels, the wheels' own electrical
demand (baseline draw plus torque-times-rate through an efficiency, regen
on the way back down).

The law this section keeps is the yard's absence law: omitted means NO
power modules are built at all - no battery, no array, no sinks, no wheel
loads - so every scenario that never speaks of watts keeps the graph, the
cadence and the digests it had before power existed. And the law power
itself keeps: power is READ-ONLY against the dynamics. Nothing here caps
a torque, dims a sensor or stalls a tick; a dead battery changes what the
operator sees, never what the plant does. Enforcement - loads that refuse,
brownout modes - is a different, louder rung and is not smuggled in here.

Units are SI throughout: watts, joules, square metres. Basilisk's
``storageCapacity`` is joules, so the schema says joules; a scenario
author who thinks in W·h writes the multiplication in their own TOML
where a reader can see it.
"""

from __future__ import annotations

from pydantic import Field, field_validator, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3


class BatteryConfig(PassthroughModel):
    """The storage side: ``[spacecraft.power.battery]``.

    Attributes:
        capacity_ws: Full-charge energy capacity [J] (W·s). Basilisk's
            ``storageCapacity`` unit; name carries the unit so a W·h
            multiplication never rides unnamed.
        initial_fraction: Charge level at t=0 as a fraction of capacity
            (0.0 empty, 1.0 full).
    """

    capacity_ws: float = Field(36_000.0, gt=0, description="capacity [J]")
    initial_fraction: float = Field(0.8, ge=0, le=1, description="level at t=0 [-]")


class PowerMonitorConfig(PassthroughModel):
    """A second set of bus books: ``[spacecraft.power.monitor]``.

    A monitor sums the same nodes the battery integrates and keeps its own
    running total. It is not an instrument with a datasheet: it carries no
    error model of any kind, and it does not know the pack's size - its
    message reports ``storageCapacity = -1``, so a capacity number comes
    from the declared battery and never from this module.

    Attributes:
        name: ModelTag suffix for the monitor.
        initial_charge_J: Level the monitor starts counting from [J]. Two
            accumulators over one bus differ only by their first reading.
    """

    name: str = "powerMonitor"
    initial_charge_J: float = Field(0.0, description="storedCharge_Init [J]")


class ArrayConfig(PassthroughModel):
    """One body-mounted panel: ``[spacecraft.power.array]``.

    Attributes:
        nHat_B: Panel normal in the body frame; the build normalizes it,
            so any nonzero direction vector is legal.
        area_m2: Panel area [m^2].
        efficiency: Conversion efficiency (0..1].
    """

    nHat_B: Vec3 = [0.0, 0.0, 1.0]
    area_m2: float = Field(4.0, gt=0, description="panel area [m^2]")
    efficiency: float = Field(0.28, gt=0, le=1, description="conversion efficiency [-]")

    @field_validator("nHat_B")
    @classmethod
    def _normal_points_somewhere(cls, value: list[float]) -> list[float]:
        """Refuse the zero vector: there is no direction to guess."""
        if all(component == 0.0 for component in value):
            raise ValueError(
                "array nHat_B is the zero vector; a panel normal needs a direction"
            )
        return value


class LoadsConfig(ScenarioModel):
    """The spend side: ``[spacecraft.power.loads]``.

    Attributes:
        housekeeping_w: Constant bus load [W] for everything the yard does
            not model device-by-device (computers, heaters, the radios'
            standby). Modeled as one Basilisk ``SimplePowerSink``.
        wheels: When true and the craft has reaction wheels, each wheel
            gains a Basilisk ``ReactionWheelPower`` node: baseline draw
            plus electrical cost of torque through the electrical-to-
            mechanical efficiency, regeneration feeding the bus during
            spin-down. Ignored (silently, by design: the wheel-less power
            plant is a legitimate sensor bird) when the craft has none.
        wheel_base_w: Per-wheel baseline electronics draw [W].
        wheel_efficiency: Electrical-to-mechanical efficiency (0..1] for
            both directions - a motor's loss is a generator's loss.
    """

    housekeeping_w: float = Field(12.0, ge=0, description="constant bus load [W]")
    wheels: bool = True
    wheel_base_w: float = Field(5.0, ge=0, description="per-wheel baseline [W]")
    wheel_efficiency: float = Field(0.5, gt=0, le=1, description="elec<->mech [-]")

    @model_validator(mode="after")
    def _spend_needs_storage(self) -> LoadsConfig:
        """A load with no housekeeping and no wheels is an empty promise.

        The battery still makes sense alone (a plant that stores and
        reports); loads that load nothing are a typo about to be trusted,
        so refuse and name the fields.
        """
        if self.housekeeping_w == 0.0 and not self.wheels:
            raise ValueError(
                "loads: housekeeping_w = 0 AND wheels = false declares no load "
                "at all; drop [spacecraft.power.loads] or declare a spend"
            )
        return self


class PowerSection(ScenarioModel):
    """``[spacecraft.power]``: the electrical system of one craft.

    Every sub-block defaults, so ``[spacecraft.power]`` alone is a
    complete, boring power plant - 36 kJ battery at 80%, a 4 m^2 panel at
    28% along body +Z, 12 W of housekeeping, wheels as loads. A section
    present-but-defaulted is still a decision: it builds modules that
    absence does not build.

    Attributes:
        battery: Storage.
        array: One body-mounted panel (one per craft in this schema;
            multi-panel birds are a future row, not a future argument).
        loads: Housekeeping sink and wheel loads.
        monitor: An optional second accumulator over the same nodes.
            Omitted means no monitor module exists.
    """

    battery: BatteryConfig = BatteryConfig()
    array: ArrayConfig = ArrayConfig()
    loads: LoadsConfig = LoadsConfig()
    monitor: PowerMonitorConfig | None = None


__all__ = [
    "ArrayConfig",
    "BatteryConfig",
    "LoadsConfig",
    "PowerMonitorConfig",
    "PowerSection",
]
