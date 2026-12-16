#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Visualization models: ``[visualization]`` and ``[[camera]]``.

An external renderer consumes the Basilisk ``vizInterface`` stream and returns
camera frames.
"""

from __future__ import annotations

import math
from typing import Literal

from pydantic import Field

from bskforge.schema.base import ScenarioModel


class VisualizationSection(ScenarioModel):
    """``[visualization]``: stream the scene to a renderer, live or recorded.

    Attributes:
        enabled: Attach the Basilisk ``vizInterface`` module.
        live_stream: Stream state in real time (adds a clock-sync module).
        broadcast_stream: Broadcast messages for listening renderers.
        save_file: Recording path. A ``.bin`` name is used as is; any other
            name becomes ``<dir>/_VizFiles/<stem>_UnityViz.bin``.
        no_display: Run without a display window.
    """

    enabled: bool = False
    live_stream: bool = False
    broadcast_stream: bool = False
    save_file: str | None = None
    no_display: bool = False


class CameraSection(ScenarioModel):
    """``[[camera]]``: a camera whose images the renderer produces.

    Frames arrive on the Basilisk ``camera`` module's ``opnavImageOutMsg``.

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
        record_rate: Store every Nth captured frame; 0 stores nothing.
        record_mode: ``"cadence"`` stores every ``record_rate``-th frame;
            ``"snap"`` stores only commanded snapshots and needs
            ``record_rate = 0``.
        downlink: Make recorded frames eligible for file transfer; requires
            frames to be recorded. Recording also requires a ``[[store]]``
            for the parent vehicle.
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
        description="Frames to store: every Nth capture ('cadence') "
        "or triggered captures only ('snap')",
    )
    downlink: bool = False


class SpacecraftViz(ScenarioModel):
    """Per-vehicle scene appearance hints: ``[spacecraft.viz]``.

    Attributes:
        model_key: Model-dictionary key for this vehicle.
    """

    model_key: str | None = None
