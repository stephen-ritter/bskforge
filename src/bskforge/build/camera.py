#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Camera build phase: ``camera`` modules for ``[[camera]]``.

Runs after the visualization phase. A rendered camera's parameters must be set
before ``addCamMsgToModule``, and ``imageInMsg`` subscribed only after it.
"""

from __future__ import annotations

import shutil
import tempfile
import weakref
from pathlib import Path
from typing import Any

from Basilisk.simulation import camera
from Basilisk.utilities import macros

from bskforge.build.context import DYN_PROCESS, SimContext
from bskforge.build.fsw import body_position_msg
from bskforge.build.mujoco_model import scene_body
from bskforge.build.synthetic_frames import SyntheticFrames
from bskforge.errors import BuildError
from bskforge.schema.visualization import CameraSection


def build_cameras(ctx: SimContext) -> None:
    """Build each ``[[camera]]`` on the renderer's frames or on synthetic ones.

    Raises:
        BuildError: A rendered camera has no visualization interface.
    """
    if not ctx.config.camera:
        return
    rendered = [cam for cam in ctx.config.camera if cam.synthetic_body is None]
    if rendered and ctx.viz is None:
        raise BuildError(
            "[[camera]] needs a renderer: enable [visualization] "
            "and ensure this Basilisk build carries vizInterface support"
        )

    process = ctx.ensure_process(DYN_PROCESS, priority=3)
    for index, cam in enumerate(ctx.config.camera):
        module = camera.Camera()
        module.ModelTag = f"{cam.parent.replace('.', '_')}_camera{cam.camera_id}"
        module.cameraIsOn = 1
        module.cameraID = cam.camera_id
        module.renderRate = int(macros.sec2nano(cam.render_rate))
        module.sigma_CB = list(cam.sigma_CB)
        module.cameraPos_B = list(cam.camera_pos_B)
        module.resolution = list(cam.resolution)
        module.fieldOfView = cam.field_of_view
        module.parentName = _renderer_parent(ctx, cam)
        module.skyBox = cam.sky_box
        if cam.save_images:
            module.saveImages = 1
            if cam.save_dir is not None:
                module.saveDir = cam.save_dir

        task_name = f"cameraTask{index}"
        process.addTask(
            ctx.sim.CreateNewTask(task_name, macros.sec2nano(cam.render_rate))
        )
        ctx.register_task(task_name)
        if cam.synthetic_body is None:
            # addCamMsgToModule allocates opnavImageOutMsgs in rendered order.
            ctx.viz.addCamMsgToModule(module.cameraConfigOutMsg)
            module.imageInMsg.subscribeTo(
                ctx.viz.opnavImageOutMsgs[rendered.index(cam)]
            )
        else:
            frames = _synthetic_frames(ctx, cam)
            module.filename = str(frames.path)
            # Ahead of the camera, which reads the frame it writes.
            ctx.add_to_task(task_name, frames, priority=10)
            ctx.hold(frames)
        ctx.add_to_task(task_name, module)
        ctx.register_tag(module.ModelTag, module)
        ctx.cameras[cam.camera_id] = module


def _renderer_parent(ctx: SimContext, cam: CameraSection) -> str:
    """The renderer's name for the camera's parent: a MuJoCo body goes by its own."""
    if cam.parent in ctx.bundles:
        return cam.parent
    return str(scene_body(ctx, cam.parent).getName())


def _parent_state(ctx: SimContext, cam: CameraSection) -> Any:
    """The state message of the camera's spacecraft or MuJoCo body."""
    if cam.parent in ctx.bundles:
        return ctx.bundles[cam.parent].sc.scStateOutMsg
    return scene_body(ctx, cam.parent).getOrigin().stateOutMsg


def _synthetic_frames(ctx: SimContext, cam: CameraSection) -> SyntheticFrames:
    """The frame writer for a ``synthetic_body`` camera."""
    assert cam.synthetic_body is not None
    body = cam.synthetic_body.lower()
    grav = {str(k).lower(): v for k, v in ctx.grav_factory.gravBodies.items()}
    if body not in grav:
        raise BuildError(
            f"camera {cam.camera_id}: synthetic_body {cam.synthetic_body!r} is not "
            "a gravity body of the scenario"
        )
    directory = Path(tempfile.mkdtemp(prefix="bskforge-frames-"))
    frames = SyntheticFrames(
        directory / f"camera{cam.camera_id}.png",
        _parent_state(ctx, cam),
        body_position_msg(ctx, body),
        float(grav[body].radEquator),
        cam,
    )
    weakref.finalize(frames, shutil.rmtree, directory, ignore_errors=True)
    return frames
