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
    """Where the scene stream will land, with a directory able to hold it.

    ``vizSupport`` takes one string and turns it into a file two different ways:
    a name ending in ``.bin`` is used exactly as given, while any other name is
    rewritten to ``<dir>/_VizFiles/<stem>_UnityViz.bin``. Neither branch makes
    the directory it writes into. ``vizInterface`` opens the path, and on failure
    logs ``Unable to open file`` at BSK_ERROR and carries on - so a scenario that
    named a directory that does not exist runs its whole duration and leaves no
    recording, with one line in a log nobody reads as the only trace.

    Resolving here means the path a scenario asked for is the path that appears,
    and a path that cannot hold it fails during the build, where the message says
    what to change.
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
    """Attach the Basilisk ``vizSupport`` module when visualization is enabled.

    Vehicles, RW effectors and per-vehicle model-dictionary keys are passed
    as parallel lists. Live streaming additionally registers a clock-sync
    module so the renderer's pacing matches the simulated clock. The interface
    handle is retained on the context so the camera phase (which runs
    after this one) can register instruments against it.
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

    # The interface's message-load timeout (~35 s) must start
    # counting when this world starts waiting for it, not when the
    # renderer's container booted. A launcher that runs the renderer
    # beside the world gates it on this sentinel: unlink-then-write so
    # the mtime always says "the flight now running entered its wait".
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
        # one entry per spacecraft: the RW effector module (or None);
        # vizSupport reads ``rwEffectorList[c].rwOutMsgs`` directly
        rwEffectorList=[
            bundle.rw.effector if bundle.rw is not None else None for bundle in bundles
        ],
        modelDictionaryKeyList=[
            bundle.config.viz.model_key or "" for bundle in bundles
        ],
        **kwargs,
    )
