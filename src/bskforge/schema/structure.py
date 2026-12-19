#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Flexible structure: ``[[spacecraft.hinge]]``.

Each hinge is a Basilisk hinged rigid body: inertia diagonal in the hinge
frame, center of mass ``com_distance_m`` along ``-s1`` from the hinge, rotation
about ``s2``.
"""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel
from bskforge.schema.bodies import MotorConfig
from bskforge.schema.recorder import RecorderConfig
from bskforge.schema.visualization import PartViz


class HingeConfig(PassthroughModel):
    """One hinged appendage: ``[[spacecraft.hinge]]``.

    Attributes:
        name: Hinge name; the state stream is ``{vehicle}.hinge_{name}``.
        sigma_HB: MRP of the hinge frame relative to the body.
        inertia_kg_m2: Diagonal of the hinged body's inertia about its own
            center of mass, in the hinge frame.
        stiffness_Nm_per_rad: Torsional stiffness; zero lets the panel swing free.
        angle_ref_deg: Angle the spring pulls the hinge toward.
        motor: A motor that drives the hinge to a target angle.
        viz: How the renderer draws the panel; absent draws nothing.
    """

    name: str
    mass_kg: float = Field(gt=0, description="mass of the hinged body [kg]")
    hinge_location_B: list[float] = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="r_HB_B [m]"
    )
    sigma_HB: list[float] = Field(
        default_factory=lambda: [0.0, 0.0, 0.0], description="MRP hinge/body [-]"
    )
    com_distance_m: float = Field(0.0, ge=0, description="hinge-to-CoM [m] along -s1")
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
    motor: MotorConfig | None = None
    viz: PartViz | None = None
    recorder: RecorderConfig = Field(default_factory=RecorderConfig)

    @model_validator(mode="after")
    def _inertia_is_positive(self) -> HingeConfig:
        """Reject non-positive inertia, which makes the dynamics singular."""
        if any(value <= 0.0 for value in self.inertia_kg_m2):
            raise ValueError(
                f"hinge {self.name!r}: inertia_kg_m2 entries must be positive"
            )
        return self


__all__ = ["HingeConfig"]
