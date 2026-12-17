#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Environment models: ``[environment]`` and per-vehicle overrides."""

from __future__ import annotations

from typing import Literal

from pydantic import Field

from bskforge.schema.base import PassthroughModel, ScenarioModel


class MagneticFieldConfig(PassthroughModel):
    """Planetary magnetic field: ``[environment.magnetic_field]``.

    Attributes:
        type: ``"centered_dipole"`` (analytic, preset coefficients for
            Earth/Jupiter) or ``"wmm"`` (World Magnetic Model file, epoch
            taken from ``[world].epoch`` when set).
    """

    type: Literal["centered_dipole", "wmm"] = "centered_dipole"


class AtmosphereConfig(PassthroughModel):
    """Planetary atmosphere: ``[environment.atmosphere]``.

    Attributes:
        type: ``"exponential"`` (preset profile) or ``"msis"``
            (NRLMSISE-00 with static space-weather inputs).
        ap: Geomagnetic Ap index used by MSIS, for the daily and every
            3-hourly input.
        f107: F10.7 cm solar radio flux used by MSIS, for the 81-day mean and
            the previous day. MSIS also reads ``[world].epoch`` when set.
    """

    type: Literal["exponential", "msis"] = "exponential"
    ap: float = Field(4.0, ge=0, description="Ap index, every MSIS Ap input")
    f107: float = Field(
        150.0, ge=0, description="F10.7 flux, mean and previous day (MSIS)"
    )


class EclipseConfig(PassthroughModel):
    """Planet shadow model: ``[environment.eclipse]``.

    Feeds ``sunEclipseInMsg`` on sun-facing sensors and SRP effectors.
    """

    type: Literal["penumbra"] = "penumbra"


class EnvironmentSection(ScenarioModel):
    """``[environment]``: environment models applied to every vehicle.

    A vehicle-level ``[spacecraft.environment]`` table is deep-merged over it.

    Attributes:
        magnetic_field: Field model consumed by magnetometers (and MTBs).
        atmosphere: Density model consumed by drag effectors.
        eclipse: Umbra/penumbra shadow model.
        solar_flux: Reserved; setting it raises a build error.
    """

    magnetic_field: MagneticFieldConfig | None = None
    atmosphere: AtmosphereConfig | None = None
    eclipse: EclipseConfig | None = None
    solar_flux: float | None = Field(None, gt=0)

    def is_empty(self) -> bool:
        """Return whether no model is configured."""
        return (
            self.magnetic_field is None
            and self.atmosphere is None
            and self.eclipse is None
            and self.solar_flux is None
        )
