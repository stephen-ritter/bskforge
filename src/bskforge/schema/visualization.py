#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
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
        startup_timeout_s: Seconds to wait for the renderer to connect and take
            the first scene; unset keeps Basilisk's 30.
        frame_timeout_s: Seconds to wait for each image with ``no_display``;
            unset keeps Basilisk's 30.
        save_camera_images: Have Vizard save each instrument camera's images
            itself, every ``render_rate``.
    """

    enabled: bool = False
    live_stream: bool = False
    broadcast_stream: bool = False
    save_file: str | None = None
    no_display: bool = False
    startup_timeout_s: float | None = Field(None, gt=0)
    frame_timeout_s: float | None = Field(None, gt=0)
    save_camera_images: bool = False


class CameraSection(ScenarioModel):
    """``[[camera]]``: a camera whose images the renderer produces.

    Frames arrive on the Basilisk ``camera`` module's ``opnavImageOutMsg``.
    With ``synthetic_body`` bskforge draws each frame instead, the body as a
    lit disc on black, so no renderer is needed.

    Attributes:
        parent: ModelTag of the spacecraft the camera is mounted on, or
            ``"<scene>.<body>"`` for a body of a ``[[mujoco]]`` scene.
        camera_id: The renderer's identifier for this instrument.
        render_rate: Seconds between rendered frames.
        sigma_CB: Camera frame C pointing relative to body B, as MRP.
        camera_pos_B: Camera origin in the body frame [m].
        resolution: Rendered image size (width, height) [px].
        field_of_view: Full field of view [rad].
        sky_box: Background behind the scene: ``"black"``, ``"ESO"`` (the
            ESO Milky Way) or ``"NASA_SVS"`` (the NASA SVS starmap).
        save_images: Write every received frame to disk as PNG.
        save_dir: Saved-image filename prefix (the directory must exist).
        record_rate: Store every Nth captured frame; 0 stores nothing.
        record_mode: ``"cadence"`` stores every ``record_rate``-th frame;
            ``"snap"`` stores only commanded snapshots and needs
            ``record_rate = 0``.
        downlink: Make recorded frames eligible for file transfer; requires
            frames to be recorded. Recording also requires a ``[[store]]``
            for the parent vehicle.
        synthetic_body: Body drawn in place of rendered frames.
    """

    parent: str = Field(
        description="Spacecraft name, or scene.body for a body of a [[mujoco]] scene"
    )
    camera_id: int = 1
    render_rate: float = Field(2.0, gt=0, description="Seconds per rendered frame")
    sigma_CB: tuple[float, float, float] = (0.0, 0.0, 0.0)
    camera_pos_B: tuple[float, float, float] = (0.0, 0.0, 0.0)
    resolution: tuple[int, int] = (512, 512)
    field_of_view: float = Field(math.radians(50.0), gt=0, lt=math.pi)
    sky_box: Literal["black", "ESO", "NASA_SVS"] = Field(
        "black",
        description="Background behind the scene: black, the ESO Milky Way "
        "or the NASA SVS starmap",
    )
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
    synthetic_body: str | None = None


class PartViz(ScenarioModel):
    """How the renderer draws one moving part: ``viz`` on a hinge or body stage.

    The part is sent to the renderer as a child of its spacecraft, placed at the
    part's center of mass with the attitude of its stage frame, and drawn with
    this model through ``vizSupport.createCustomModel``. A part without ``viz`` is
    not drawn.

    Attributes:
        model: Obj path, renderer model name, or ``CUBE``, ``CYLINDER``, ``SPHERE``.
        offset: Model origin from the part's center of mass, in the stage frame [m].
        rotation_deg: 3-2-1 Euler angles of the model in the stage frame [deg].
        scale: Scale along the stage frame axes.
        color: RGBA, 0-255 each.
    """

    model: str = Field(min_length=1)
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    color: tuple[int, int, int, int] | None = None


class SpacecraftViz(ScenarioModel):
    """Per-vehicle scene appearance hints: ``[spacecraft.viz]``.

    Attributes:
        model_key: Model-dictionary key for this vehicle.
    """

    model_key: str | None = None
