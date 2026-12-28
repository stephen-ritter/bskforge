#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Orbit initial-condition models (``[spacecraft.orbit]``)."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field, model_validator

from bskforge.schema.base import ScenarioModel, Vec3


class ClassicalElements(ScenarioModel):
    """Classical Keplerian orbit elements; angles in degrees.

    Attributes:
        a: Semi-major axis.
        e: Eccentricity.
        i: Inclination.
        raan: Right ascension of the ascending node.
        omega: Argument of perigee.
        trueAnomaly: True anomaly at epoch.
    """

    a: float = Field(7000e3, description="Semi-major axis [m]")
    e: float = Field(0.0, ge=0, description="Eccentricity [-]")
    i: float = Field(0.0, description="Inclination [deg]")
    raan: float = Field(0.0, description="RAAN [deg]")
    omega: float = Field(0.0, description="Argument of perigee [deg]")
    trueAnomaly: float = Field(0.0, description="True anomaly [deg]")


class RVState(ScenarioModel):
    """Direct inertial position/velocity initial state.

    Attributes:
        position: Inertial position ``r_CN_N``.
        velocity: Inertial velocity ``v_CN_N``.
    """

    position: Vec3 = [0.0, 0.0, 0.0]
    velocity: Vec3 = [0.0, 0.0, 0.0]


class ElementsOrbit(ScenarioModel):
    """Orbit given by classical elements: ``type = "elements"``."""

    type: Literal["elements"] = "elements"
    elements: ClassicalElements = Field(default_factory=ClassicalElements)


class RVOrbit(ScenarioModel):
    """Orbit given by position/velocity: ``type = "rv"``."""

    type: Literal["rv"] = "rv"
    rv: RVState = Field(default_factory=RVState)


class OmmOrbit(ScenarioModel):
    """Orbit read from an Orbit Mean-Elements Message: ``type = "omm"``.

    ``ommHandling`` reads the CelesTrak XML, JSON, CSV or KVN encodings and turns
    the record's SGP4 mean elements into the J2000 state at the record's epoch.
    ``[world].epoch`` must be that epoch, and Earth the central body.

    Attributes:
        file: OMM file; a relative path is from the scenario file.
        norad_id: Catalog number of the record to fly.
        object_name: ``OBJECT_NAME`` of the record to fly. A file with one record
            needs neither.
    """

    type: Literal["omm"] = "omm"
    file: str = Field(min_length=1)
    norad_id: str | None = None
    object_name: str | None = None

    @model_validator(mode="after")
    def _one_selector(self) -> OmmOrbit:
        if self.norad_id is not None and self.object_name is not None:
            raise ValueError("an omm orbit takes norad_id or object_name, not both")
        return self


OrbitConfig = Annotated[ElementsOrbit | RVOrbit | OmmOrbit, Field(discriminator="type")]
"""Discriminated orbit-initialization union."""
