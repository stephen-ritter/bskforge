#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Optical navigation from camera frames: ``[spacecraft.fsw.opnav]``."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel

#: Bodies the optical-navigation modules know by radius and gravity.
OPNAV_BODIES = {"earth": 1, "mars": 2, "jupiter": 3}

#: ``faultDetection.faultMode`` for each mode.
FAULT_MODES = {"merge": 0, "check": 1, "strict": 2}


class HoughCirclesProcessing(PassthroughModel):
    """Find the body as a circle: ``type = "houghCircles"`` (OpenCV Hough).

    Attributes:
        canny_threshold: Upper Canny edge threshold.
        vote_threshold: Accumulator votes a circle needs.
        min_radius_px: Smallest radius searched [px].
        max_radius_px: Largest radius searched [px]; 0 sets no limit.
        min_distance_px: Smallest distance between circle centres [px].
        blur_px: Blur kernel size [px].
        noise_scale: Scale from vote count to the centre uncertainty.
    """

    type: Literal["houghCircles"] = "houghCircles"
    canny_threshold: int = Field(200, gt=0)
    vote_threshold: int = Field(25, gt=0)
    min_radius_px: int = Field(20, ge=0)
    max_radius_px: int = Field(0, ge=0)
    min_distance_px: int = Field(50, gt=0)
    blur_px: int = Field(9, ge=1)
    noise_scale: float = Field(1.0, gt=0)


class LimbFindingProcessing(PassthroughModel):
    """Find the body's limb points: ``type = "limbFinding"`` (OpenCV Canny).

    Attributes:
        canny_low: Lower Canny threshold.
        canny_high: Upper Canny threshold.
        blur_px: Blur kernel size [px].
        min_points: Fewest limb points that make a measurement.
        noise_scale: Scale on ``horizonOpNav``'s measurement covariance.
    """

    type: Literal["limbFinding"] = "limbFinding"
    canny_low: int = Field(50, gt=0)
    canny_high: int = Field(100, gt=0)
    blur_px: int = Field(5, ge=1)
    min_points: int = Field(0, ge=0)
    noise_scale: float = Field(1.0, gt=0)


class CenterRadiusCnnProcessing(PassthroughModel):
    """Find the body's centre and radius with a network: ``type = "centerRadiusCNN"``.

    Attributes:
        network: Path to the ONNX network, such as Basilisk's ``CAD.onnx``.
        pixel_noise: One-sigma noise on centre x, y and radius [px].
    """

    type: Literal["centerRadiusCNN"] = "centerRadiusCNN"
    network: str
    pixel_noise: tuple[float, float, float] = (5.0, 5.0, 5.0)


ImageProcessingConfig = Annotated[
    HoughCirclesProcessing | LimbFindingProcessing | CenterRadiusCnnProcessing,
    Field(discriminator="type"),
]


class FaultDetectionConfig(ScenarioModel):
    """Check one measurement against a second: ``faultDetection``.

    Attributes:
        processing: The second image processing.
        sigma: Multiple of the covariances the two must differ by to fault.
        mode: ``"merge"`` uses either measurement and merges the two;
            ``"check"`` uses the first and the second only to check it;
            ``"strict"`` uses the first only when the second confirms it.
    """

    processing: ImageProcessingConfig
    sigma: float = Field(0.3, gt=0)
    mode: Literal["merge", "check", "strict"] = "check"


class OpNavFilterConfig(ScenarioModel):
    """Orbit determination from the measurements with ``relativeODuKF``.

    The estimate is the vehicle's translation estimate for its flight software.

    Attributes:
        type: Which filter.
        position_sigma_m: Initial position one-sigma [m].
        velocity_sigma_mps: Initial velocity one-sigma [m/s].
        noise_scale: Scale on the measurement noise.
        initial_error_m: Offset of the filter's initial position from the
            vehicle's [m].
    """

    type: Literal["relativeODuKF"] = "relativeODuKF"
    position_sigma_m: float = Field(1000.0, gt=0)
    velocity_sigma_mps: float = Field(141.0, gt=0)
    noise_scale: float = Field(7.5, gt=0)
    initial_error_m: tuple[float, float, float] = (0.0, 0.0, 0.0)


class OpNavConfig(ScenarioModel):
    """Optical navigation on one of the vehicle's cameras: ``[spacecraft.fsw.opnav]``.

    The image processing finds ``target`` in the frames of camera ``camera``;
    ``pixelLineConverter`` (circles) or ``horizonOpNav`` (limb points) turns it
    into a position relative to the body, streamed as ``<vehicle>.opnav``.
    The target is the central body, so that position is the inertial one.

    Attributes:
        camera: ``camera_id`` of a ``[[camera]]`` on this vehicle.
        target: ``"earth"``, ``"mars"`` or ``"jupiter"``.
        processing: How the body is found in a frame.
        fault_detection: A second measurement to check the first against.
        filter: Orbit determination from the measurements.
    """

    camera: int
    target: str
    processing: ImageProcessingConfig = Field(default_factory=HoughCirclesProcessing)
    fault_detection: FaultDetectionConfig | None = None
    filter: OpNavFilterConfig | None = None

    @model_validator(mode="after")
    def _check(self) -> OpNavConfig:
        if self.target.lower() not in OPNAV_BODIES:
            raise ValueError(
                f"opnav target {self.target!r}: the optical-navigation modules "
                f"know {', '.join(OPNAV_BODIES)}"
            )
        return self
