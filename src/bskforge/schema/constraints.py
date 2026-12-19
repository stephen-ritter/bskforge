#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Joints between spacecraft: ``[[constraints]]``."""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, Vec3


class ConstraintConfig(PassthroughModel):
    """``[[constraints]]``: a stiff joint holding two spacecraft together.

    ``constraintDynamicEffector`` holds a point on each vehicle together and
    their relative attitude fixed, as a docked stack does. The child starts
    placed by the joint: its position, velocity, attitude and rate follow from
    the parent's, so the child declares no ``orbit`` or ``attitude.initial``.
    Placement uses each hub's center of mass; effector masses off the hub's
    center start the joint slightly open, and it closes in the first steps.
    The joined vehicles integrate together with an adaptive step (RKF45).

    Attributes:
        name: Constraint ModelTag; unique within the scenario.
        parent: Spacecraft hosting the first joint point; listed before
            ``child`` in ``[[spacecraft]]``.
        child: Spacecraft hosting the second joint point.
        parent_point_B: Joint point on the parent, parent body frame.
        child_point_B: Joint point on the child, child body frame.
        offset_B: Held separation from the parent's point to the child's,
            parent body frame; zero for a closed joint.
        sigma_child_parent: Held attitude of the child relative to the parent
            (MRP).
        alpha: Joint stiffness tuning; the spring gains are ``alpha**2``.
        beta: Joint damping tuning; the damping gains are ``2*beta``.
        release_at_s: Simulation time the joint lets go; held throughout when
            unset. A ``DeviceStatusMsg`` with ``deviceStatus = 0`` on the
            ``<name>_release`` module's ``statusInMsg`` lets go at any time.
            A released joint stays released.
        abs_tol: Integrator absolute tolerance.
        rel_tol: Integrator relative tolerance.
    """

    name: str = Field(min_length=1)
    parent: str
    child: str
    parent_point_B: Vec3 = [0.0, 0.0, 0.0]
    child_point_B: Vec3 = [0.0, 0.0, 0.0]
    offset_B: Vec3 = [0.0, 0.0, 0.0]
    sigma_child_parent: Vec3 = [0.0, 0.0, 0.0]
    alpha: float = Field(100.0, gt=0, description="Stiffness tuning [1/s]")
    beta: float = Field(1000.0, gt=0, description="Damping tuning [1/s]")
    release_at_s: float | None = Field(None, gt=0, description="Release time [s]")
    abs_tol: float | None = Field(None, gt=0, description="RKF45 absolute tolerance")
    rel_tol: float | None = Field(None, gt=0, description="RKF45 relative tolerance")

    @model_validator(mode="after")
    def _two_vehicles(self) -> ConstraintConfig:
        if self.parent == self.child:
            raise ValueError(f"constraint {self.name!r}: parent and child are the same")
        return self
