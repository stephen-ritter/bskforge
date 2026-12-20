#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""A vehicle's faceted surface, and solar pressure on it: ``[spacecraft.surface]``."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import (
    facetedSpacecraftModel,
    facetedSpacecraftProjectedArea,
    facetedSRPEffector,
)

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import ECLIPSE
from bskforge.errors import BuildError

#: Facet modules run before the spacecraft.
FACET_PRIORITY = 10


@dataclass
class SurfaceMsgs:
    """The messages of one vehicle's surface, facets in ``facetElementInMsgs`` order."""

    facets: list[Any]
    sunlit_facets: list[Any]
    surface_area: Any
    sunlit_area: Any


def build_surface(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """The surface, and ``facetedSRPEffector`` for a ``model = "surface"`` SRP."""
    if bundle.config.surface is None:
        return
    surface = surface_msgs(ctx, bundle)
    wants_srp = any(
        d.type == "solarRadiationPressure" and d.model == "surface"
        for d in bundle.config.disturbances
    )
    if not wants_srp:
        return
    name = bundle.config.name
    effector = facetedSRPEffector.FacetedSRPEffector()
    effector.ModelTag = f"{name}_srp"
    effector.setNumFacets(len(surface.facets))
    for index, (facet, sunlit) in enumerate(
        zip(surface.facets, surface.sunlit_facets, strict=True)
    ):
        effector.facetElementBodyInMsgs[index].subscribeTo(facet)
        effector.facetProjectedAreaInMsgs[index].subscribeTo(sunlit)
    effector.sunStateInMsg.subscribeTo(ctx.ensure_sun_msg())
    eclipse_msg = ctx.env_msgs.get((name, ECLIPSE))
    if eclipse_msg is not None:
        effector.sunEclipseInMsg.subscribeTo(eclipse_msg)
    bundle.sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(effector.ModelTag, effector)


def surface_msgs(ctx: SimContext, bundle: SpacecraftBundle) -> SurfaceMsgs:
    """Build the vehicle's facet modules once; return their messages."""
    cached = bundle.fsw.get("surface")
    if cached is not None:
        return cached
    name = bundle.config.name
    cfg = bundle.config.surface
    if cfg is None:
        raise BuildError(f"spacecraft {name!r} declares no [spacecraft.surface]")
    # facetedSpacecraftModel takes its turning facets first.
    facets = sorted(cfg.facets, key=lambda f: f.body is None)
    model = facetedSpacecraftModel.FacetedSpacecraftModel()
    model.ModelTag = f"{name}_facets"
    model.setNumTotalFacets(len(facets))
    for index, facet in enumerate(facets):
        element = messaging.FacetElementMsgPayload()
        element.area = facet.area
        element.c_diffuse = facet.diffuse_coeff
        element.c_specular = facet.specular_coeff
        element.nHat_F = _unit(facet.normal_B)
        element.dcm_F0B = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        hinge = np.asarray(facet.hinge_B if facet.body else [0.0] * 3, dtype=float)
        element.r_FB_B = [float(x) for x in hinge]
        element.r_CopF_F = [float(x) for x in np.asarray(facet.location_B) - hinge]
        element.rotHat_F = _unit(facet.axis_B) if facet.axis_B else [0.0, 0.0, 0.0]
        element_msg = messaging.FacetElementMsg().write(element)
        ctx.hold(element_msg)
        model.facetElementInMsgs[index].subscribeTo(element_msg)
        if facet.body is not None:
            model.addArticulatedFacet(bundle.bodies[facet.body].spinningBodyOutMsg)
        # The model writes only when it updates; the area and SRP modules
        # check at reset that a facet is written, so it starts at its zero angle.
        placed = messaging.FacetElementBodyMsgPayload()
        placed.area = facet.area
        placed.c_diffuse = facet.diffuse_coeff
        placed.c_specular = facet.specular_coeff
        placed.nHat_B = element.nHat_F
        placed.r_CopB_B = [float(x) for x in facet.location_B]
        placed.rotHat_B = element.rotHat_F
        model.facetElementBodyOutMsgs[index].write(placed)
    # Ahead of the spacecraft, which integrates with the facets they place.
    ctx.add_dyn(model, priority=FACET_PRIORITY)
    ctx.register_tag(model.ModelTag, model)
    area = facetedSpacecraftProjectedArea.FacetedSpacecraftProjectedArea()
    area.ModelTag = f"{name}_sunlitArea"
    area.setNumFacets(len(facets))
    for index in range(len(facets)):
        area.facetElementBodyInMsgs[index].subscribeTo(
            model.facetElementBodyOutMsgs[index]
        )
    area.spacecraftStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    area.sunStateInMsg.subscribeTo(ctx.ensure_sun_msg())
    ctx.add_dyn(area, priority=FACET_PRIORITY - 1)
    ctx.register_tag(area.ModelTag, area)
    ctx.add_scenario_recorder(f"{name}.surface_area", area.surfaceAreaOutMsg)
    ctx.add_scenario_recorder(f"{name}.sunlit_area", area.totalProjectedAreaOutMsg)
    surface = SurfaceMsgs(
        facets=[model.facetElementBodyOutMsgs[i] for i in range(len(facets))],
        sunlit_facets=[area.facetProjectedAreaOutMsgs[i] for i in range(len(facets))],
        surface_area=area.surfaceAreaOutMsg,
        sunlit_area=area.totalProjectedAreaOutMsg,
    )
    bundle.fsw["surface"] = surface
    return surface


def _unit(vector: Any) -> list[float]:
    """``vector`` scaled to unit length."""
    array = np.asarray(vector, dtype=float)
    return [float(x) for x in array / np.linalg.norm(array)]
