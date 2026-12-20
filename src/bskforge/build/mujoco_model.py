#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Find bodies, joints, sites and actuators of a MuJoCo scene by name."""

from __future__ import annotations

from typing import Any

from bskforge.errors import BuildError
from bskforge.schema.mujoco import MujocoScene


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
