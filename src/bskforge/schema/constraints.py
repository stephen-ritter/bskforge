#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Joints between spacecraft: ``[[constraints]]``."""

from __future__ import annotations

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3


class CaptureConfig(ScenarioModel):
    """``[constraints.capture]``: when an open joint closes.

    The joint closes once every measure is inside its tolerance, taken
    between the ports as the joint holds them.

    Attributes:
        distance_m: Distance between the child's port and its held place.
        angle_deg: Angle between the relative attitude and the held one.
        speed_mps: Relative speed of the ports.
        rate_degps: Relative angular rate.
    """

    distance_m: float = Field(0.05, gt=0, description="Port distance [m]")
    angle_deg: float = Field(2.0, gt=0, description="Relative attitude error [deg]")
    speed_mps: float = Field(0.05, gt=0, description="Port relative speed [m/s]")
    rate_degps: float = Field(0.5, gt=0, description="Relative rate [deg/s]")


class ConstraintConfig(PassthroughModel):
    """``[[constraints]]``: a stiff joint holding two spacecraft together.

    ``constraintDynamicEffector`` holds a point on each vehicle together and
    their relative attitude fixed, as a docked stack does. A joint that
    starts ``docked`` places the child: its position, velocity, attitude and
    rate follow from the parent's, so the child declares no ``orbit`` or
    ``attitude.initial``. Placement uses each hub's center of mass; effector
    masses off the hub's center start the joint slightly open, and it closes
    in the first steps. An open joint leaves the child on its own orbit and
    closes on ``capture``. The joined vehicles integrate together with an
    adaptive step (RKF45).

    The ``<name>_switch`` module drives the joint. A ``DeviceStatusMsg`` on its
    ``statusInMsg`` acts when its value changes: ``0`` releases the joint and
    disarms capture, ``1`` arms capture. Its ``statusOutMsg`` reads ``1``
    while the joint holds, ``loadOutMsg`` carries the joint's force and torques
    and ``peakLoadOutMsg`` the greatest of each since the joint last closed.

    Attributes:
        name: Constraint ModelTag; unique within the scenario.
        parent: Spacecraft hosting the first joint point; listed before
            ``child`` in ``[[spacecraft]]``.
        child: Spacecraft hosting the second joint point.
        parent_point_B: Joint point (the port) on the parent, parent body frame.
        child_point_B: Joint point (the port) on the child, child body frame.
        offset_B: Held separation from the parent's point to the child's,
            parent body frame; zero for a closed joint.
        sigma_child_parent: Held attitude of the child relative to the parent
            (MRP).
        alpha: Joint stiffness tuning; the spring gains are ``alpha**2``.
        beta: Joint damping tuning; the damping gains are ``2*beta``.
        docked: Whether the joint holds at the start.
        capture: Tolerances at which an open, armed joint closes; without it
            an open joint never closes.
        release_at_s: Simulation time a holding joint lets go; it then stays
            open until a ``1`` on ``statusInMsg`` re-arms capture.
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
    docked: bool = True
    capture: CaptureConfig | None = None
    release_at_s: float | None = Field(None, gt=0, description="Release time [s]")
    abs_tol: float | None = Field(None, gt=0, description="RKF45 absolute tolerance")
    rel_tol: float | None = Field(None, gt=0, description="RKF45 relative tolerance")

    @model_validator(mode="after")
    def _two_vehicles(self) -> ConstraintConfig:
        if self.parent == self.child:
            raise ValueError(f"constraint {self.name!r}: parent and child are the same")
        if not self.docked and self.capture is None:
            raise ValueError(
                f"constraint {self.name!r}: an open joint closes only on capture; "
                "add [constraints.capture]"
            )
        return self
