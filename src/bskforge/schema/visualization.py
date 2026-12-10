#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Visualization models: ``[visualization]`` and ``[[camera]]``.

"the renderer" is the separate program that consumes the Basilisk
``vizInterface`` stream and returns camera frames; Basilisk itself only
streams state and receives images.
"""

from __future__ import annotations

import math
from typing import Literal

from pydantic import Field

from bskforge.schema.base import ScenarioModel


class VisualizationSection(ScenarioModel):
    """``[visualization]``: stream the world to a renderer, live or recorded.

    Attributes:
        enabled: Attach the Basilisk ``vizInterface`` module.
        live_stream: Stream state in real time (adds a clock-sync module).
        broadcast_stream: Broadcast messages for listening renderers.
        save_file: Record the scene stream to this file instead of only
            streaming it, so the flight can be replayed later without the
            world. A name ending in ``.bin`` is written exactly there; any
            other name follows Basilisk and becomes
            ``<dir>/_VizFiles/<stem>_UnityViz.bin``. Either way the directory
            is created at build time - the module itself opens the path,
            logs an error and carries on with no recording when it cannot.
        no_display: Run without a display window (headless: CI capture).
    """

    enabled: bool = False
    live_stream: bool = False
    broadcast_stream: bool = False
    save_file: str | None = None
    no_display: bool = False


class CameraSection(ScenarioModel):
    """``[[camera]]``: an instrument whose image the renderer produces.

    The Basilisk ``camera`` module receives frames back over the interface
    channel and lands them on its ``opnavImageOutMsg``.
    The wiring order is Basilisk's contract, not a preference: parameters
    must be set before the interface registers the camera, and
    ``imageInMsg`` may subscribe only after registration - the image slot
    does not exist until then. Slots are allocated in registration order.

    Attributes:
        parent: ModelTag of the spacecraft the camera is mounted on.
        camera_id: The renderer's identifier for this instrument.
        render_rate: Seconds between rendered frames.
        sigma_CB: Camera frame C pointing relative to body B, as MRP.
        camera_pos_B: Camera origin in the body frame [m].
        resolution: Rendered image size (width, height) [px].
        field_of_view: Full field of view [rad].
        sky_box: Skybox name for the rendered scene.
        save_images: Write every received frame to disk as PNG.
        save_dir: Saved-image filename prefix (the directory must exist).
        record_rate: The store outlet's cadence door - save one of every
            N captured frames. 0 (the default) closes it: a pure
            navigation camera ships zero image bytes and the absence is
            visible.
        record_mode: Which door fills the store outlet. "cadence" (the
            default) files every ``record_rate``-th capture. "snap"
            files ONLY shutter-pulse deliveries - the eye renders and
            feeds the estimator continuously while the store hears
            nothing until the ground commands a snapshot. "snap" with a
            nonzero ``record_rate`` is refused: one outlet, one door.
        downlink: Recorded frames are eligible for file transfer. An
            outlet with nothing to downlink is a typo, not a config, so
            this requires an open door: a nonzero ``record_rate`` or
            ``record_mode = "snap"``.

        The bytes an open outlet writes land in the vehicle's recorder,
        which is a :class:`~bskforge.schema.store.StoreSection` - declared
        once per vehicle payload, not once per eye, because two eyes on the
        same vehicle write into the same store.
    """

    parent: str
    camera_id: int = 1
    render_rate: float = Field(2.0, gt=0, description="Seconds per rendered frame")
    sigma_CB: tuple[float, float, float] = (0.0, 0.0, 0.0)
    camera_pos_B: tuple[float, float, float] = (0.0, 0.0, 0.0)
    resolution: tuple[int, int] = (512, 512)
    field_of_view: float = Field(math.radians(50.0), gt=0, lt=math.pi)
    sky_box: str = "black"
    save_images: bool = False
    save_dir: str | None = None
    record_rate: int = Field(
        0, ge=0, description="Store every Nth captured frame; 0 stores nothing"
    )
    record_mode: Literal["cadence", "snap"] = Field(
        "cadence",
        description="Outlet door: every Nth capture ('cadence') "
        "or pulse deliveries only ('snap')",
    )
    downlink: bool = False


class SpacecraftViz(ScenarioModel):
    """Per-vehicle scene appearance hints: ``[spacecraft.viz]``.

    Attributes:
        model_key: Model-dictionary key for this vehicle.
    """

    model_key: str | None = None
