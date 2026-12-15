#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Flexible structure: ``[[spacecraft.hinge]]``.

A bus is not rigid. A solar array on a hinge stores energy in its stiffness,
gives it back with a period set by its own inertia, and trades angular
momentum with the vehicle it is bolted to. Declaring one hinge gives the
dynamics those two states -- angle and rate -- and the pointing error that
goes with them.

The model is Basilisk's hinged rigid body. Its assumptions are the reader's
constraints: the panel's inertia is diagonal in the hinge frame, its center
of mass lies on the hinge frame's ``s1`` axis at distance ``com_distance_m``,
and it swings about ``s2``.

An empty list means no module: a vehicle with no declared hinge has the
mass properties and the task it had before hinges existed.
"""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel
from bskforge.schema.recorder import RecorderConfig


class HingeConfig(PassthroughModel):
    """One hinged appendage: ``[[spacecraft.hinge]]``.

    Attributes:
        name: Hinge name; the state stream is ``{craft}.hinge_{name}``.
        mass_kg: Mass of the hinged body [kg].
        hinge_location_B: Body-frame position of the hinge point [m].
        sigma_HB: MRP of the hinge frame relative to the body. The panel
            swings about the hinge frame's ``s2`` axis.
        com_distance_m: Distance from the hinge point to the hinged body's
            center of mass, along the hinge frame's ``s1`` axis [m].
        inertia_kg_m2: Diagonal of the hinged body's inertia about the hinge
            point, in the hinge frame [kg·m²].
        stiffness_Nm_per_rad: Hinge torsional stiffness [N·m/rad]. Zero lets
            the appendage swing free.
        damping_Nm_s_per_rad: Hinge damping coefficient [N·m·s/rad].
        angle_init_deg: Hinge angle at t=0 [deg].
        angle_rate_init_dps: Hinge angle rate at t=0 [deg/s].
        angle_ref_deg: Hinge reference angle [deg]. A motor holding stage
            pulls the hinge toward it.
        recorder: Recording of the hinge angle and rate stream.
    """

    name: str
    mass_kg: float = Field(gt=0, description="mass of the hinged body [kg]")
    hinge_location_B: list[float] = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_HB_B [m]"
    )
    sigma_HB: list[float] = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="MRP hinge/body [-]"
    )
    com_distance_m: float = Field(0.0, ge=0, description="hinge-to-CoM [m] along s1")
    inertia_kg_m2: list[float] = Field(
        default_factory=lambda: [1.0, 1.0, 1.0],
        description="diagonal of IPntS_S [kg m^2]",
        min_length=3,
        max_length=3,
    )
    stiffness_Nm_per_rad: float = Field(0.0, ge=0, description="hinge k [N m/rad]")
    damping_Nm_s_per_rad: float = Field(0.0, ge=0, description="hinge c [N m s/rad]")
    angle_init_deg: float = Field(0.0, description="thetaInit [deg]")
    angle_rate_init_dps: float = Field(0.0, description="thetaDotInit [deg/s]")
    angle_ref_deg: float = Field(0.0, description="thetaRef [deg]")
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _inertia_is_positive(self) -> HingeConfig:
        """Refuse a hinge with nothing to rotate: the dynamics go singular."""
        if any(value <= 0.0 for value in self.inertia_kg_m2):
            raise ValueError(
                f"hinge {self.name!r}: inertia_kg_m2 entries must be positive"
            )
        return self


__all__ = ["HingeConfig"]
