#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Electrical power: ``[spacecraft.power]``.

One body-mounted solar array, one battery, a housekeeping load and optional
reaction-wheel loads. Power is observational: it never limits torque or
sensors. An absent section builds no power modules. Units are SI (W, J, m^2).
"""

from __future__ import annotations

from pydantic import Field, field_validator, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3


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


class LoadsConfig(ScenarioModel):
    """Electrical loads: ``[spacecraft.power.loads]``.

    Attributes:
        housekeeping_w: Constant bus load for everything not modeled per
            device, built as one ``SimplePowerSink``.
        wheels: Add a ``ReactionWheelPower`` load per wheel, including
            regeneration; ignored when the vehicle has no wheels.
        wheel_efficiency: Electrical-to-mechanical efficiency, both directions.
    """

    housekeeping_w: float = Field(12.0, ge=0, description="constant bus load [W]")
    wheels: bool = True
    wheel_base_w: float = Field(5.0, ge=0, description="per-wheel baseline [W]")
    wheel_efficiency: float = Field(0.5, gt=0, le=1, description="elec<->mech [-]")

    @model_validator(mode="after")
    def _spend_needs_storage(self) -> LoadsConfig:
        """Reject a loads table that declares no load."""
        if self.housekeeping_w == 0.0 and not self.wheels:
            raise ValueError(
                "loads: housekeeping_w = 0 AND wheels = false declares no load "
                "at all; drop [spacecraft.power.loads] or declare a spend"
            )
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
    "LoadsConfig",
    "PowerMonitorConfig",
    "PowerSection",
]
