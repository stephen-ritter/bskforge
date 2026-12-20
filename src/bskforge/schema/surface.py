#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""A vehicle's outer surface as flat facets: ``[spacecraft.surface]``."""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import ScenarioModel, Vec3


class SurfaceFacet(ScenarioModel):
    """One flat facet of a vehicle's surface, for its exposed areas.

    Attributes:
        area: Facet area [m^2].
        normal_B: Outward normal in the body frame.
        location_B: Facet centre in the body frame [m].
        body: A one-axis body the facet turns with; unset keeps it fixed.
        axis_B: Hinge axis in the body frame, with ``body``.
        hinge_B: A point on the hinge axis in the body frame [m].
        diffuse_coeff: Diffuse reflection fraction, for solar pressure.
        specular_coeff: Specular reflection fraction, for solar pressure.
    """

    area: float = Field(gt=0)
    normal_B: Vec3
    location_B: Vec3 = [0.0, 0.0, 0.0]
    body: str | None = None
    axis_B: Vec3 | None = None
    hinge_B: Vec3 = [0.0, 0.0, 0.0]
    diffuse_coeff: float = Field(0.2, ge=0, le=1)
    specular_coeff: float = Field(0.5, ge=0, le=1)

    @model_validator(mode="after")
    def _check(self) -> SurfaceFacet:
        if (self.body is None) != (self.axis_B is None):
            raise ValueError("a turning facet takes both body and axis_B")
        return self


class SurfaceConfig(ScenarioModel):
    """The vehicle's surface: ``[spacecraft.surface]``.

    ``facetedSpacecraftModel`` places the facets in the body frame, turning
    those on a body, and ``facetedSpacecraftProjectedArea`` gives the area
    facing the Sun. Charging with ``potential = "dynamic"`` and solar pressure
    with ``model = "surface"`` read it. Streams: ``<vehicle>.surface_area`` and
    ``<vehicle>.sunlit_area``.

    Attributes:
        facets: The facets.
    """

    facets: list[SurfaceFacet] = Field(min_length=1)
