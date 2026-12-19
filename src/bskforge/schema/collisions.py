#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Collision hulls: ``[spacecraft.hull]``, spheres that bound a vehicle's shape."""

from __future__ import annotations

from pydantic import Field

from bskforge.schema.base import ScenarioModel, Vec3


class HullSphere(ScenarioModel):
    """One sphere of a hull.

    Attributes:
        radius: Sphere radius [m].
        position_B: Sphere centre in the body frame [m].
    """

    radius: float = Field(gt=0, description="[m]")
    position_B: Vec3 = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class HullConfig(ScenarioModel):
    """The spheres a vehicle's outer shape fits inside.

    Every pair of vehicles that both declare a hull is checked each dynamics
    step; contact is reported, and nothing pushes the vehicles apart.

    Attributes:
        spheres: The hull's spheres.
    """

    spheres: list[HullSphere] = Field(min_length=1)
