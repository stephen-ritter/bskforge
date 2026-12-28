#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Visualization build phase: stream world state via ``vizSupport``."""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any

from Basilisk.simulation import simSynch
from Basilisk.utilities import vizSupport

from bskforge.build.context import DYN_TASK, SimContext
from bskforge.errors import BuildError
from bskforge.schema.base import duplicates


def recording_path(requested: str) -> Path:
    """Return the recording path ``vizSupport`` will write, creating its directory.

    A ``.bin`` name is used as given; any other becomes
    ``<dir>/_VizFiles/<stem>_UnityViz.bin``. ``vizInterface`` only logs when it
    cannot open the file, so a missing directory is created or fails the build here.
    """
    given = Path(requested)
    if given.suffix.lower() == ".bin":
        target = given
    else:
        home = given.parent if str(given.parent) not in ("", ".") else Path(".")
        target = home / "_VizFiles" / f"{given.stem}_UnityViz.bin"
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise BuildError(
            f"cannot create the directory for the scene recording {target}: {exc}"
        ) from exc
    return target


def build_viz(ctx: SimContext) -> None:
    """Attach Basilisk ``vizSupport`` when visualization is enabled.

    Stores the interface on ``ctx.viz`` for the camera phase.
    """
    viz_cfg = ctx.config.visualization
    if not viz_cfg.enabled:
        return
    if not getattr(vizSupport, "vizFound", False):
        if ctx.config.camera:
            raise BuildError(
                "[[camera]] frames come from the renderer, but this "
                "Basilisk build has no vizInterface support"
            )
        import warnings

        warnings.warn(
            "visualization requested but this Basilisk build has no "
            "vizInterface support; continuing without visualization",
            stacklevel=2,
        )
        return

    bundles = list(ctx.bundles.values())
    kwargs = {
        "liveStream": viz_cfg.live_stream,
        "broadcastStream": viz_cfg.broadcast_stream,
        "noDisplay": viz_cfg.no_display,
    }
    if viz_cfg.save_file is not None:
        kwargs["saveFile"] = str(recording_path(viz_cfg.save_file))

    if viz_cfg.live_stream:
        clock = simSynch.ClockSynch()
        clock.accelFactor = 1.0  # real-time pacing
        ctx.add_dyn(clock)

    # Touch the wait file so a launcher starts the renderer once this run waits
    # for it; the file's mtime marks the start of the interface's connect timeout.
    wait_file = os.environ.get("BSKFORGE_VIZ_WAIT_FILE", "")
    if wait_file:
        marker = Path(wait_file)
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.unlink(missing_ok=True)
        marker.write_bytes(b"")

    # Each spacecraft is followed by its drawn parts, which vizSupport sends as its
    # children; the per-entry lists name nothing for a part.
    entries: list[Any] = []
    wheels: list[Any] = []
    keys: list[str | None] = []
    for bundle in bundles:
        entries.append(bundle.sc)
        wheels.append(bundle.rw.effector if bundle.rw is not None else None)
        keys.append(bundle.config.viz.model_key or "")
        for name, state_msg, _ in bundle.viz_parts:
            entries.append((name, state_msg))
            wheels.append(None)
            keys.append("")
    # Each MuJoCo body is drawn as its own entry, named by the body alone.
    names = [bundle.config.name for bundle in bundles]
    names += [name for bundle in bundles for name, _, _ in bundle.viz_parts]
    for scene in ctx.mujoco_scenes.values():
        scene._vizGravBodies = ctx.grav_factory.gravBodies
        entries.append(scene)
        wheels.append(None)
        keys.append(None)
        names += list(scene.getBodyNames())
    repeated = duplicates(names)
    if repeated:
        raise BuildError(
            "the renderer draws each vehicle, part and MuJoCo body by its name; "
            f"{', '.join(repeated)} is used more than once"
        )
    ctx.viz = vizSupport.enableUnityVisualization(
        ctx.sim,
        DYN_TASK,
        entries,
        rwEffectorList=wheels,
        modelDictionaryKeyList=keys,
        **kwargs,
    )
    if viz_cfg.startup_timeout_s is not None:
        ctx.viz.startupTimeoutMs = math.ceil(viz_cfg.startup_timeout_s * 1e3)
    if viz_cfg.frame_timeout_s is not None:
        ctx.viz.headlessTimeoutMs = math.ceil(viz_cfg.frame_timeout_s * 1e3)
    ctx.viz.saveCameraImagesInVizard = viz_cfg.save_camera_images
    for bundle in bundles:
        for name, _, part in bundle.viz_parts:
            vizSupport.createCustomModel(
                ctx.viz,
                modelPath=part.model,
                simBodiesToModify=[name],
                offset=list(part.offset),
                rotation=[math.radians(angle) for angle in part.rotation_deg],
                scale=list(part.scale),
                color=list(part.color) if part.color is not None else None,
            )
