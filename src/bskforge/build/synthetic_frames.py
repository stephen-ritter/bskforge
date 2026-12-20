#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Camera frames drawn without a renderer: one body as a lit disc on black.

The projection is the pinhole one ``pixelLineConverter`` inverts, so a frame's
disc lands where the optical-navigation modules expect the body.
"""

from __future__ import annotations

import struct
import zlib
from pathlib import Path
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.utilities import RigidBodyKinematics as rbk

#: Grey level of the lit disc.
LIT = 200


def pixel_directions(resolution: tuple[int, int], fov: float) -> np.ndarray:
    """Unit camera-frame direction of each pixel centre, shape (height, width, 3)."""
    width, height = resolution
    pitch_x = 2.0 * np.tan(fov * width / height / 2.0) / width
    pitch_y = 2.0 * np.tan(fov / 2.0) / height
    u = (np.arange(width) - width / 2 + 0.5) * pitch_x
    v = (np.arange(height) - height / 2 + 0.5) * pitch_y
    grid_u, grid_v = np.meshgrid(u, v)
    rays = np.stack([grid_u, grid_v, np.ones_like(grid_u)], axis=-1)
    return rays / np.linalg.norm(rays, axis=-1, keepdims=True)


class SyntheticFrames(sysModel.SysModel):
    """Write the frame the camera reads next to ``path``."""

    def __init__(
        self,
        path: Path,
        state_msg: Any,
        body_msg: Any,
        radius: float,
        camera: Any,
    ) -> None:
        """Read the vehicle and body states; draw with ``camera``'s optics."""
        super().__init__()
        self.path = path
        self.state = messaging.SCStatesMsgReader()
        self.state.subscribeTo(state_msg)
        self.body = messaging.SpicePlanetStateMsgReader()
        self.body.subscribeTo(body_msg)
        self.radius = radius
        self.dcm_CB = rbk.MRP2C(np.asarray(camera.sigma_CB, dtype=float))
        self.camera_B = np.asarray(camera.camera_pos_B, dtype=float)
        self.rays = pixel_directions(tuple(camera.resolution), camera.field_of_view)
        write_png(path, np.zeros(self.rays.shape[:2], dtype=np.uint8))

    def UpdateState(self, CurrentSimNanos: int) -> None:
        """Draw the body where the camera sees it and write the frame."""
        image = np.zeros(self.rays.shape[:2], dtype=np.uint8)
        if self.state.isWritten() and self.body.isWritten():
            state, body = self.state(), self.body()
            dcm_BN = rbk.MRP2C(np.asarray(state.sigma_BN, dtype=float))
            camera_N = np.asarray(state.r_BN_N, dtype=float) + dcm_BN.T @ self.camera_B
            to_body_N = np.asarray(body.PositionVector, dtype=float) - camera_N
            distance = float(np.linalg.norm(to_body_N))
            if distance > self.radius:
                to_body_C = self.dcm_CB @ dcm_BN @ to_body_N / distance
                cone = np.cos(np.arcsin(self.radius / distance))
                image[self.rays @ to_body_C > cone] = LIT
        write_png(self.path, image)


def write_png(path: Path, image: np.ndarray) -> None:
    """Write an 8-bit greyscale ``image`` as PNG."""
    height, width = image.shape
    raw = b"".join(b"\x00" + row.tobytes() for row in image)

    def chunk(kind: bytes, data: bytes) -> bytes:
        body = kind + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body))

    header = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(raw, 1))
        + chunk(b"IEND", b"")
    )
