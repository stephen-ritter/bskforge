#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Camera build phase: renderer-fed ``camera`` modules for ``[[camera]]``.

Runs after the visualization phase. Camera parameters must be set before
``addCamMsgToModule``, and ``imageInMsg`` subscribed only after it.
"""

from __future__ import annotations

from Basilisk.simulation import camera
from Basilisk.utilities import macros

from bskforge.build.context import DYN_PROCESS, SimContext
from bskforge.errors import BuildError


def build_cameras(ctx: SimContext) -> None:
    """Attach each ``[[camera]]`` entry to the visualization interface.

    Raises:
        BuildError: Cameras are configured but no visualization interface exists.
    """
    if not ctx.config.camera:
        return
    if ctx.viz is None:
        raise BuildError(
            "[[camera]] needs a renderer: enable [visualization] "
            "and ensure this Basilisk build carries vizInterface support"
        )

    process = ctx.ensure_process(DYN_PROCESS, priority=3)
    for index, cam in enumerate(ctx.config.camera):
        module = camera.Camera()
        module.ModelTag = f"{cam.parent}_camera{cam.camera_id}"
        module.cameraIsOn = 1
        module.cameraID = cam.camera_id
        module.renderRate = int(macros.sec2nano(cam.render_rate))
        module.sigma_CB = list(cam.sigma_CB)
        module.cameraPos_B = list(cam.camera_pos_B)
        module.resolution = list(cam.resolution)
        module.fieldOfView = cam.field_of_view
        module.parentName = cam.parent
        module.skyBox = cam.sky_box
        if cam.save_images:
            module.saveImages = 1
            if cam.save_dir is not None:
                module.saveDir = cam.save_dir

        # addCamMsgToModule allocates opnavImageOutMsgs[index].
        ctx.viz.addCamMsgToModule(module.cameraConfigOutMsg)
        module.imageInMsg.subscribeTo(ctx.viz.opnavImageOutMsgs[index])

        task_name = f"cameraTask{index}"
        process.addTask(
            ctx.sim.CreateNewTask(task_name, macros.sec2nano(cam.render_rate))
        )
        ctx._tasks[task_name] = task_name
        ctx.add_to_task(task_name, module)
        ctx.register_tag(module.ModelTag, module)
