#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Find bodies, joints, sites and actuators of a MuJoCo scene by name."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

from bskforge.errors import BuildError
from bskforge.schema.mujoco import MujocoScene

if TYPE_CHECKING:
    from bskforge.build.context import SimContext


def lookup(cfg: MujocoScene, kind: str, name: str, getter: Any) -> Any:
    """``getter(name)``, or a build error naming the missing ``kind``."""
    try:
        return getter(name)
    except Exception as exc:
        raise BuildError(
            f"mujoco {cfg.name!r}: the model has no {kind} {name!r}"
        ) from exc


def joint_handle(cfg: MujocoScene, scene: Any, body: str, joint: str) -> Any:
    """The scalar joint ``joint`` on ``body``."""
    handle = lookup(cfg, "body", body, scene.getBody)
    return lookup(cfg, f"joint on body {body!r} named", joint, handle.getScalarJoint)


def scene_body(ctx: SimContext, path: str) -> Any:
    """The body named by ``"<scene>.<body>"``; a build error when there is none."""
    scene_name, _, body = path.partition(".")
    scene = ctx.mujoco_scenes.get(scene_name)
    if scene is None or body not in list(scene.getBodyNames()):
        raise BuildError(
            f"{path!r} is not a body of a [[mujoco]] scene; give <scene>.<body>"
        )
    return scene.getBody(body)
