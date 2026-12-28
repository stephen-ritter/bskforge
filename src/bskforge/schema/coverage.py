#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Coverage: ``[[strip]]``, ``[spacecraft.ground_mapping]`` and vehicle access."""

from __future__ import annotations

import math

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, Vec3

#: Most points a ground map takes; each is a module output and a recorder.
MAX_MAPPING_POINTS = 1000


class SurfacePoint(ScenarioModel):
    """A point on the central body."""

    lat: float = Field(ge=-90, le=90, description="Latitude [deg]")
    long: float = Field(ge=-180, le=180, description="East longitude [deg]")
    elevation: float = Field(0.0, description="Elevation [m]")


class StripEntry(PassthroughModel):
    """An imaging strip: ``[[strip]]``.

    ``stripLocation`` sweeps a target point along the great circle from
    ``start`` to ``end`` at ``speed``, from the start of the run, and reports
    each vehicle listing the strip in ``strips`` as ``strip_<name>.<vehicle>
    .access``; ``strip_<name>.state`` records the target point. A
    ``locationPointing`` guidance with ``target_strip`` follows it.

    Attributes:
        speed: Ground speed of the target point [m/s].
        lead_time: The sweep starts this long before ``start`` [s], so the
            vehicle can slew onto the strip.
    """

    name: str
    start: SurfacePoint
    end: SurfacePoint
    speed: float = Field(3000.0, gt=0, description="Target ground speed [m/s]")
    lead_time: float = Field(0.0, ge=0, description="Lead before start [s]")
    min_elevation: float = Field(
        10.0, ge=-90, le=90, description="Min access elevation [deg]"
    )
    max_range: float | None = Field(None, gt=0, description="Max slant range [m]")


class MappingGrid(ScenarioModel):
    """A latitude/longitude grid of points, both ends included."""

    lat: list[float] = Field(min_length=2, max_length=2)
    long: list[float] = Field(min_length=2, max_length=2)
    step_deg: float = Field(gt=0)

    @model_validator(mode="after")
    def _check(self) -> MappingGrid:
        for axis, (low, high), limit in (
            ("lat", self.lat, 90.0),
            ("long", self.long, 180.0),
        ):
            if not -limit <= low <= high <= limit:
                raise ValueError(
                    f"grid {axis} is [low, high] within ±{limit:g} degrees, saw "
                    f"{[low, high]}"
                )
        return self

    def points(self) -> list[tuple[float, float]]:
        """Every (lat, long) of the grid, row by row from the southwest corner."""

        def axis(low: float, high: float) -> list[float]:
            count = math.floor((high - low) / self.step_deg + 1e-9) + 1
            return [low + i * self.step_deg for i in range(count)]

        return [(lat, lon) for lat in axis(*self.lat) for lon in axis(*self.long)]


class GroundMappingConfig(PassthroughModel):
    """Which ground points an instrument sees: ``[spacecraft.ground_mapping]``.

    ``groundMapping`` reports each point as ``<vehicle>.mapping.<index>``, in
    the order of ``points`` then ``grid``. A point counts as seen when it is
    above ``min_elevation`` from the vehicle, within ``max_range`` and inside
    the instrument's cone.

    Attributes:
        boresight_B: Instrument axis in the body frame.
        half_angle_deg: Instrument cone half-angle [deg].
        position_B: Instrument position in the body frame [m].
    """

    points: list[SurfacePoint] = Field(default_factory=list)
    grid: MappingGrid | None = None
    boresight_B: Vec3 = [0.0, 0.0, 1.0]
    half_angle_deg: float = Field(10.0, gt=0, lt=90)
    position_B: Vec3 = [0.0, 0.0, 0.0]
    min_elevation: float = Field(
        10.0, ge=-90, le=90, description="Min elevation of the vehicle [deg]"
    )
    max_range: float | None = Field(None, gt=0, description="Max slant range [m]")

    def surface_points(self) -> list[SurfacePoint]:
        """``points`` followed by the grid's points."""
        grid = self.grid.points() if self.grid is not None else []
        return [*self.points, *(SurfacePoint(lat=a, long=b) for a, b in grid)]

    @model_validator(mode="after")
    def _check(self) -> GroundMappingConfig:
        count = len(self.points) + (len(self.grid.points()) if self.grid else 0)
        if count == 0:
            raise ValueError("ground_mapping needs points, a grid, or both")
        if count > MAX_MAPPING_POINTS:
            raise ValueError(
                f"ground_mapping has {count} points; at most {MAX_MAPPING_POINTS}, "
                "so widen step_deg or narrow the grid"
            )
        return self


class VehicleAccessConfig(PassthroughModel):
    """Line of sight to other vehicles: ``[[spacecraft.vehicle_access]]``.

    ``spacecraftLocation`` reports ``<vehicle>.<name>.<other>`` for each
    vehicle in ``vehicles``: access needs a line of sight clear of the
    central body and, when set, the other vehicle inside the cone, within
    ``max_range``, and the sensor lit.

    Attributes:
        name: Stream name between the vehicle and the other.
        position_B: Sensor or antenna position in the body frame [m].
        boresight_B: Cone axis; unset means every direction.
        half_angle_deg: Cone half-angle [deg], with ``boresight_B``.
        sun_half_angle_deg: Largest Sun incidence on the boresight [deg].
        min_illumination: Least eclipse illumination factor, 0 to 1.
        max_view_angle_deg: Largest angle from ``boresight_B``, taken as a surface
            normal, to the other vehicle [deg].
        avoid_glare: Refuse access while the Sun's mirror reflection off the
            surface points at the other vehicle.
        glare_threshold: Cosine of the angle from that reflection within which
            the view counts as glare.
    """

    name: str = "access"
    vehicles: list[str] = Field(min_length=1)
    position_B: Vec3 = [0.0, 0.0, 0.0]
    boresight_B: Vec3 | None = None
    half_angle_deg: float | None = Field(None, gt=0, le=180)
    max_range: float | None = Field(None, gt=0, description="Max range [m]")
    sun_half_angle_deg: float | None = Field(None, gt=0, le=180)
    min_illumination: float | None = Field(None, ge=0, le=1)
    max_view_angle_deg: float | None = Field(None, gt=0, le=180)
    avoid_glare: bool = False
    glare_threshold: float = Field(0.95, gt=0, lt=1)

    @model_validator(mode="after")
    def _check(self) -> VehicleAccessConfig:
        if (self.boresight_B is None) != (self.half_angle_deg is None):
            raise ValueError("boresight_B and half_angle_deg go together")
        if self.sun_half_angle_deg is not None and self.boresight_B is None:
            raise ValueError(
                "sun_half_angle_deg measures the Sun from boresight_B, which is unset"
            )
        if self.boresight_B is None and (
            self.max_view_angle_deg is not None or self.avoid_glare
        ):
            raise ValueError(
                "max_view_angle_deg and avoid_glare take boresight_B as the "
                "surface normal, which is unset"
            )
        if len(set(self.vehicles)) != len(self.vehicles):
            raise ValueError(f"vehicles lists a vehicle twice: {self.vehicles}")
        return self
