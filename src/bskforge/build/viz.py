#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Visualization build phase: stream world state via ``vizSupport``."""

from __future__ import annotations

import os
from pathlib import Path

from Basilisk.simulation import simSynch
from Basilisk.utilities import vizSupport

from bskforge.build.context import DYN_TASK, SimContext
from bskforge.errors import BuildError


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

    ctx.viz = vizSupport.enableUnityVisualization(
        ctx.sim,
        DYN_TASK,
        [bundle.sc for bundle in bundles],
        # one RW effector (or None) per spacecraft
        rwEffectorList=[
            bundle.rw.effector if bundle.rw is not None else None for bundle in bundles
        ],
        modelDictionaryKeyList=[
            bundle.config.viz.model_key or "" for bundle in bundles
        ],
        **kwargs,
    )
