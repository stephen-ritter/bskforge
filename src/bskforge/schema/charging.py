#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Spacecraft charging: ``[plasma]`` and ``[spacecraft.charging]``."""

from __future__ import annotations

from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3

#: Kp indices the Denton GEO tables carry.
KP_INDICES = tuple(f"{level}{step}" for level in range(10) for step in ("-", "o", "+"))[
    1:-1
]


class PlasmaYields(ScenarioModel):
    """Emission yields of the vehicles' surfaces, one per plasma energy bin.

    Attributes:
        see_electron: Secondary electrons per incident electron.
        see_ion: Secondary electrons per incident ion.
        backscattered: Backscattered electrons per incident electron.
    """

    see_electron: list[float]
    see_ion: list[float]
    backscattered: list[float]


class PlasmaSection(PassthroughModel):
    """GEO plasma: ``[plasma]``.

    ``dentonFluxModel`` gives the mean electron and ion flux at the first
    charged vehicle's local time, for one Kp index. With a ``potential =
    "equilibrium"`` vehicle, ``spacecraftChargingEquilibrium`` solves the two
    charged vehicles against it; ``params`` reach that module. The
    ``plasma.flux`` stream records the flux.

    Attributes:
        kp: Kp index, ``"0o"`` to ``"9o"`` in thirds (``"2+"``, ``"3-"``).
        data: Denton table set: all Kp, or the low, mid or high range.
        energies: Energy bins between 100 eV and 40 keV.
        yields: Emission yields, each with ``energies`` entries at least;
            unset means the surfaces emit nothing.
    """

    kp: str = "2+"
    data: Literal["all", "low", "mid", "high"] = "all"
    energies: int = Field(30, ge=2, le=100)
    yields: PlasmaYields | None = None

    @model_validator(mode="after")
    def _check(self) -> PlasmaSection:
        if self.kp not in KP_INDICES:
            raise ValueError(
                f"unknown Kp index {self.kp!r}; one of {', '.join(KP_INDICES)}"
            )
        if self.yields is not None:
            short = [
                name
                for name in ("see_electron", "see_ion", "backscattered")
                if len(getattr(self.yields, name)) < self.energies
            ]
            if short:
                raise ValueError(
                    f"yields {', '.join(short)} need {self.energies} entries, one "
                    "per energy bin"
                )
        return self


class ChargeSphere(ScenarioModel):
    """One sphere of a vehicle's multi-sphere charge model.

    Attributes:
        radius: Sphere radius [m].
        position_B: Sphere centre in the body frame [m].
    """

    radius: float = Field(gt=0, description="Sphere radius [m]")
    position_B: Vec3 = [0.0, 0.0, 0.0]


class VoltEstimateConfig(ScenarioModel):
    """``simpleVoltEstimator``: a measured potential that wanders about the truth.

    Attributes:
        sigma_v: One-sigma step of the error's random walk [V].
        bound_v: Largest error [V].
    """

    sigma_v: float = Field(gt=0)
    bound_v: float = Field(gt=0)


class ChargingConfig(ScenarioModel):
    """Electric charge of a vehicle: ``[spacecraft.charging]``.

    ``msmForceTorque`` places the vehicle's charge on its spheres and applies the
    electrostatic force and torque between every charged vehicle, of which a
    scenario has two or more. Streams:
    ``<vehicle>.potential``, ``<vehicle>.electrostatic_force`` and
    ``<vehicle>.electrostatic_torque``, and ``<vehicle>.potential_estimate``
    with ``estimate``.

    Attributes:
        spheres: Multi-sphere model of the vehicle.
        voltage: Fixed potential [V].
        potential: ``"fixed"`` holds ``voltage``; ``"equilibrium"`` solves the
            potential against ``[plasma]``.
        sunlit_area: Sunlit area emitting photoelectrons [m^2]; unset keeps
            Basilisk's default.
        estimate: A measured potential.
    """

    spheres: list[ChargeSphere] = Field(min_length=1)
    potential: Literal["fixed", "equilibrium"] = "fixed"
    voltage: float | None = None
    sunlit_area: float | None = Field(None, gt=0)
    estimate: VoltEstimateConfig | None = None

    @model_validator(mode="after")
    def _check(self) -> ChargingConfig:
        if (self.potential == "fixed") != (self.voltage is not None):
            raise ValueError(
                'a fixed potential takes a voltage; "equilibrium" solves its own'
            )
        if self.sunlit_area is not None and self.potential != "equilibrium":
            raise ValueError("sunlit_area feeds an equilibrium potential")
        return self
