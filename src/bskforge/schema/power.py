#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Electrical power: ``[spacecraft.power]``.

One body-mounted solar array, one battery, a housekeeping load, optional
reaction-wheel loads and named device loads. Power is observational: it never
limits torque or sensors, and nothing in bskforge switches a load. An absent
section builds no power modules. Units are SI (W, J, m^2).
"""

from __future__ import annotations

from pydantic import Field, field_validator, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3, duplicates


class BatteryConfig(PassthroughModel):
    """The storage side: ``[spacecraft.power.battery]``.

    Attributes:
        capacity_ws: Full-charge energy capacity [J] (Basilisk ``storageCapacity``).
        initial_fraction: Charge level at t=0 as a fraction of capacity.
    """

    capacity_ws: float = Field(36_000.0, gt=0, description="capacity [J]")
    initial_fraction: float = Field(0.8, ge=0, le=1, description="level at t=0 [-]")


class PowerMonitorConfig(PassthroughModel):
    """Independent energy accumulator over the bus: ``[spacecraft.power.monitor]``.

    Has no error model and reports ``storageCapacity = -1``.

    Attributes:
        name: ModelTag suffix for the monitor.
        initial_charge_J: Starting accumulated energy [J].
    """

    name: str = "powerMonitor"
    initial_charge_J: float = Field(0.0, description="storedCharge_Init [J]")


class ArrayConfig(PassthroughModel):
    """One body-mounted panel: ``[spacecraft.power.array]``.

    Attributes:
        nHat_B: Panel normal in the body frame; normalized at build time.
    """

    nHat_B: Vec3 = [0.0, 0.0, 1.0]
    area_m2: float = Field(4.0, gt=0, description="panel area [m^2]")
    efficiency: float = Field(0.28, gt=0, le=1, description="conversion efficiency [-]")

    @field_validator("nHat_B")
    @classmethod
    def _normal_points_somewhere(cls, value: list[float]) -> list[float]:
        """Reject the zero vector."""
        if all(component == 0.0 for component in value):
            raise ValueError(
                "array nHat_B is the zero vector; a panel normal needs a direction"
            )
        return value


class DeviceLoadConfig(PassthroughModel):
    """One named constant load: ``[[spacecraft.power.loads.devices]]``.

    Built as a ``SimplePowerSink`` tagged ``<vehicle>_dev_<name>``; its
    ``powerStatus`` switches it, and it starts on.

    Attributes:
        name: Device name, unique within the vehicle.
        power_w: Draw while on [W].
    """

    name: str = Field(pattern=r"^[a-z][a-z0-9_]*$")
    power_w: float = Field(gt=0, description="draw while on [W]")


class LoadsConfig(ScenarioModel):
    """Electrical loads: ``[spacecraft.power.loads]``.

    Attributes:
        housekeeping_w: Constant bus load for everything not modeled per
            device, built as one ``SimplePowerSink``.
        wheels: Add a ``ReactionWheelPower`` load per wheel, including
            regeneration; ignored when the vehicle has no wheels.
        wheel_efficiency: Electrical-to-mechanical efficiency, both directions.
        devices: Named constant loads, one ``SimplePowerSink`` each.
        antennas: Add an ``antennaPower`` load per vehicle antenna, drawing its
            transmit power while it transmits.
        antenna_base_w: Draw of each antenna on top of its transmit power [W].
        modules: Names of the vehicle's ``[[spacecraft.modules]]`` that draw power:
            each has a ``PowerNodeUsageMsg`` ``nodePowerOutMsg``, as every Basilisk
            power node does, and joins the battery's nodes.
    """

    housekeeping_w: float = Field(12.0, ge=0, description="constant bus load [W]")
    wheels: bool = True
    wheel_base_w: float = Field(5.0, ge=0, description="per-wheel baseline [W]")
    wheel_efficiency: float = Field(0.5, gt=0, le=1, description="elec<->mech [-]")
    devices: list[DeviceLoadConfig] = Field(default_factory=list)
    antennas: bool = False
    antenna_base_w: float = Field(0.0, ge=0, description="per-antenna base [W]")
    modules: list[str] = Field(default_factory=list, description="modules that draw")

    @model_validator(mode="after")
    def _require_a_load(self) -> LoadsConfig:
        """Reject a loads table that declares no load, or a device name twice."""
        declared = self.wheels or self.devices or self.modules
        if self.housekeeping_w == 0.0 and not declared:
            raise ValueError(
                "loads: housekeeping_w = 0, wheels = false and no devices declares "
                "no load at all; drop [spacecraft.power.loads] or declare a load"
            )
        if dupes := duplicates(device.name for device in self.devices):
            raise ValueError(f"loads: duplicate device names: {dupes}")
        if dupes := duplicates(self.modules):
            raise ValueError(f"loads: modules listed twice: {dupes}")
        return self


class PowerSection(ScenarioModel):
    """``[spacecraft.power]``: the electrical system of one vehicle.

    Every sub-table has defaults, so an empty ``[spacecraft.power]`` builds a
    complete power system.

    Attributes:
        array: One body-mounted panel.
        monitor: Optional second accumulator over the same nodes.
    """

    battery: BatteryConfig = BatteryConfig()
    array: ArrayConfig = ArrayConfig()
    loads: LoadsConfig = LoadsConfig()
    monitor: PowerMonitorConfig | None = None


__all__ = [
    "ArrayConfig",
    "BatteryConfig",
    "DeviceLoadConfig",
    "LoadsConfig",
    "PowerMonitorConfig",
    "PowerSection",
]
