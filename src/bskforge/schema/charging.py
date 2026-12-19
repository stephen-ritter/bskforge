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


class ThermalPlasma(ScenarioModel):
    """Maxwellian plasma and photoemission for ``potential = "dynamic"`` vehicles.

    Attributes:
        electron_temperature_eV: Electron temperature [eV].
        electron_density: Electron density [1/m^3].
        ion_temperature_eV: Ion temperature [eV].
        ion_density: Ion density [1/m^3].
        ion_bulk_velocity: Bulk ion speed [m/s].
        photoelectron_temperature_eV: Photoelectron temperature [eV].
        photoelectron_flux: Photoelectron current density [A/m^2].
    """

    electron_temperature_eV: float = Field(2.0, gt=0)
    electron_density: float = Field(9.5e5, gt=0)
    ion_temperature_eV: float = Field(2.0, gt=0)
    ion_density: float = Field(9.5e5, gt=0)
    ion_bulk_velocity: float = Field(4.0e5, ge=0)
    photoelectron_temperature_eV: float = Field(2.0, gt=0)
    photoelectron_flux: float = Field(1e-6, ge=0)


class PlasmaSection(PassthroughModel):
    """GEO plasma: ``[plasma]``.

    ``dentonFluxModel`` gives the mean electron and ion flux at the first
    charged vehicle's local time, for one Kp index. With a ``potential =
    "equilibrium"`` vehicle, ``spacecraftChargingEquilibrium`` solves the two
    charged vehicles against it; ``params`` reach that module. The
    ``plasma.flux`` stream records the flux. ``thermal`` describes the plasma
    that ``potential = "dynamic"`` vehicles charge in.

    Attributes:
        kp: Kp index, ``"0o"`` to ``"9o"`` in thirds (``"2+"``, ``"3-"``).
        data: Denton table set: all Kp, or the low, mid or high range.
        energies: Energy bins between 100 eV and 40 keV.
        yields: Emission yields, each with ``energies`` entries at least;
            unset means the surfaces emit nothing.
        thermal: Plasma for ``potential = "dynamic"`` vehicles.
    """

    kp: str = "2+"
    data: Literal["all", "low", "mid", "high"] = "all"
    energies: int = Field(30, ge=2, le=100)
    yields: PlasmaYields | None = None
    thermal: ThermalPlasma = Field(default_factory=ThermalPlasma)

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


class SurfaceFacet(ScenarioModel):
    """One flat facet of a vehicle's surface, for its exposed areas.

    Attributes:
        area: Facet area [m^2].
        normal_B: Outward normal in the body frame.
        location_B: Facet centre in the body frame [m].
        body: A one-axis body the facet turns with; unset keeps it fixed.
        axis_B: Hinge axis in the body frame, with ``body``.
        hinge_B: A point on the hinge axis in the body frame [m].
    """

    area: float = Field(gt=0)
    normal_B: Vec3
    location_B: Vec3 = [0.0, 0.0, 0.0]
    body: str | None = None
    axis_B: Vec3 | None = None
    hinge_B: Vec3 = [0.0, 0.0, 0.0]

    @model_validator(mode="after")
    def _check(self) -> SurfaceFacet:
        if (self.body is None) != (self.axis_B is None):
            raise ValueError("a turning facet takes both body and axis_B")
        return self


class ElectronBeamConfig(ScenarioModel):
    """An electron beam from this vehicle onto the other charged vehicle.

    Attributes:
        energy_eV: Beam energy [eV].
        current_A: Beam current [A].
        alpha: Fraction of the beam current that reaches the other vehicle.
    """

    energy_eV: float = Field(gt=0)
    current_A: float = Field(gt=0)
    alpha: float = Field(1.0, ge=0, le=1)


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

    ``potential = "dynamic"`` integrates the potentials of the two charged
    vehicles from their currents (``spacecraftChargingDynamics``) in the
    ``[plasma.thermal]`` plasma, starting from ``voltage``. Their exposed areas
    are ``surface_area`` and ``sunlit_area``, or come from ``facets``
    (``facetedSpacecraftModel``, ``facetedSpacecraftProjectedArea``). Each
    current streams on ``<vehicle>.photoelectric_current``,
    ``plasma_electron_current``, ``plasma_ion_current`` and ``beam_current``.

    Attributes:
        spheres: Multi-sphere model of the vehicle.
        voltage: Fixed potential, or the starting one of a dynamic potential [V].
        potential: ``"fixed"`` holds ``voltage``; ``"equilibrium"`` solves the
            potential against ``[plasma]``; ``"dynamic"`` integrates it.
        sunlit_area: Sunlit area emitting photoelectrons [m^2]; unset keeps
            Basilisk's default for an equilibrium potential.
        surface_area: Whole surface area collecting plasma [m^2].
        facets: The surface as flat facets, in place of the two areas.
        capacitance_F: Capacitance of a dynamic potential [F].
        beam: An electron beam onto the other vehicle.
        estimate: A measured potential.
    """

    spheres: list[ChargeSphere] = Field(min_length=1)
    potential: Literal["fixed", "equilibrium", "dynamic"] = "fixed"
    voltage: float | None = None
    sunlit_area: float | None = Field(None, gt=0)
    surface_area: float | None = Field(None, gt=0)
    facets: list[SurfaceFacet] | None = Field(None, min_length=1)
    capacitance_F: float = Field(1e-9, gt=0)
    beam: ElectronBeamConfig | None = None
    estimate: VoltEstimateConfig | None = None

    @model_validator(mode="after")
    def _check(self) -> ChargingConfig:
        if self.potential == "fixed" and self.voltage is None:
            raise ValueError("a fixed potential takes a voltage")
        if self.potential == "equilibrium" and self.voltage is not None:
            raise ValueError('"equilibrium" solves its own potential; drop voltage')
        dynamic = self.potential == "dynamic"
        if self.sunlit_area is not None and self.potential == "fixed":
            raise ValueError("sunlit_area feeds an equilibrium or dynamic potential")
        if not dynamic:
            extra = [
                name
                for name in ("surface_area", "facets", "beam")
                if getattr(self, name) is not None
            ]
            if extra:
                raise ValueError(f"{', '.join(extra)} feed a dynamic potential")
            return self
        areas = (self.surface_area, self.sunlit_area)
        if self.facets is None and None in areas:
            raise ValueError(
                "a dynamic potential takes surface_area and sunlit_area, or facets"
            )
        if self.facets is not None and areas != (None, None):
            raise ValueError("facets give the areas; drop surface_area and sunlit_area")
        return self
