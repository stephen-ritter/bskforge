#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Orbit maneuvers: ``[[spacecraft.maneuvers]]`` Lambert transfers and impulses."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, Vec3

NAME_PATTERN = r"^[a-z][a-z0-9_]*$"


class _Execution(PassthroughModel):
    """How a maneuver's burns are flown.

    ``impulsive`` adds each burn to the hub velocity at once. ``thrusters`` fires
    the named ``thrusters`` (every thruster when empty) from the burn time until
    ``dvExecuteGuidance`` sees the velocity change delivered; ``dvGuidance``
    points their thrust along the burn from ``slew_s`` before it.

    Attributes:
        execution: ``impulsive`` or ``thrusters``.
        thrusters: Thruster names to fire.
        slew_s: Seconds before the burn that the vehicle turns to it.
    """

    execution: Literal["impulsive", "thrusters"] = "impulsive"
    thrusters: list[str] = Field(default_factory=list)
    slew_s: float = Field(120.0, ge=0)


class LambertManeuver(_Execution):
    """A transfer to a point by a set time: ``type = "lambert"``.

    ``lambertPlanner``, ``lambertSolver`` and ``lambertValidator`` re-solve the
    transfer each FSW step from the vehicle's navigation state; the last
    command that passes the validator's checks is applied as an impulse at
    ``at``. With ``arrival_velocity_N``, ``lambertSecondDV`` matches that
    velocity with a second impulse at ``arrive``; with ``arrival_velocity_S``,
    ``lambertSurfaceRelativeVelocity`` sets that velocity from the central
    body's spin at ``target_N`` plus a velocity relative to its surface. The
    central body sits at the inertial origin and only its point-mass gravity
    enters the plan.

    Attributes:
        at: Time of the first burn.
        arrive: Time the vehicle reaches ``target_N``.
        target_N: Position to reach, central-body inertial frame.
        revolutions: Whole orbits flown on the way.
        solver: ``izzo`` or ``gooding``.
        direction: Way round the central body, about the inertial z axis.
        max_miss_m: Largest miss distance the validator accepts under the
            navigation uncertainty.
        min_radius_m: Least orbit radius on the transfer; the central body's
            equatorial radius when unset.
        position_sigma_m: Navigation position uncertainty the validator assumes.
        velocity_sigma: Navigation velocity uncertainty [m/s].
        dv_sigma: Burn execution uncertainty, fraction of the burn.
        dv_tolerance: Largest change in the command between FSW steps that
            still counts as converged [m/s].
        arrival_velocity_N: Velocity to match on arrival.
        arrival_velocity_S: Velocity to match on arrival relative to the
            central body's turning surface: east, north and up [m/s].
    """

    type: Literal["lambert"] = "lambert"
    name: str = Field(pattern=NAME_PATTERN)
    at: float = Field(gt=0, description="first burn time [s]")
    arrive: float = Field(gt=0, description="arrival time [s]")
    target_N: Vec3
    revolutions: int = Field(0, ge=0)
    solver: Literal["izzo", "gooding"] = "izzo"
    direction: Literal["prograde", "retrograde"] = "prograde"
    max_miss_m: float = Field(1000.0, gt=0)
    min_radius_m: float | None = Field(None, gt=0)
    position_sigma_m: float = Field(1.0, ge=0)
    velocity_sigma: float = Field(0.01, ge=0)
    dv_sigma: float = Field(0.01, ge=0)
    dv_tolerance: float = Field(1.0, gt=0)
    arrival_velocity_N: Vec3 | None = None
    arrival_velocity_S: Vec3 | None = None

    @model_validator(mode="after")
    def _one_arrival_velocity(self) -> LambertManeuver:
        if self.arrival_velocity_N is not None and self.arrival_velocity_S is not None:
            raise ValueError(
                f"maneuver {self.name!r}: give arrival_velocity_N or "
                "arrival_velocity_S, not both"
            )
        return self

    @model_validator(mode="after")
    def _arrives_after_the_burn(self) -> LambertManeuver:
        if self.arrive <= self.at:
            raise ValueError(
                f"maneuver {self.name!r}: arrive ({self.arrive:g} s) comes after "
                f"the burn at {self.at:g} s"
            )
        return self


class ImpulseManeuver(_Execution):
    """A set velocity change at a set time: ``type = "impulse"``.

    Attributes:
        at: Time of the burn.
        dv: Velocity change [m/s].
        frame: ``inertial``; ``hill`` for radial, along-track and orbit-normal
            components; or ``body``.
    """

    type: Literal["impulse"] = "impulse"
    name: str = Field(pattern=NAME_PATTERN)
    at: float = Field(gt=0, description="burn time [s]")
    dv: Vec3
    frame: Literal["inertial", "hill", "body"] = "inertial"


ManeuverConfig = Annotated[
    LambertManeuver | ImpulseManeuver, Field(discriminator="type")
]
