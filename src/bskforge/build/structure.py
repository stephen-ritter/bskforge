#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Structure build phase: ``[[spacecraft.hinge]]`` hinged rigid bodies.

Inertia is diagonal in the hinge frame and the centre of mass lies on its ``s1``
axis. An empty list builds no modules.
"""

from __future__ import annotations

import math

import numpy as np
from Basilisk.simulation import hingedRigidBodyStateEffector
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.bodies import build_motor, draw_part
from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.registry import apply_params
from bskforge.schema.structure import HingeConfig


def build_structure(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """Attach every hinged appendage this vehicle declares."""
    for cfg in bundle.config.hinge:
        _build_hinge(ctx, bundle, cfg)


def _build_hinge(ctx: SimContext, bundle: SpacecraftBundle, cfg: HingeConfig) -> None:
    """Build one hinged body and hand it to the spacecraft system."""
    panel = hingedRigidBodyStateEffector.HingedRigidBodyStateEffector()
    panel.ModelTag = f"{bundle.config.name}_{cfg.name}"
    panel.mass = cfg.mass_kg
    panel.d = cfg.com_distance_m
    panel.k = cfg.stiffness_Nm_per_rad
    panel.c = cfg.damping_Nm_s_per_rad
    panel.thetaInit = math.radians(cfg.angle_init_deg)
    panel.thetaDotInit = math.radians(cfg.angle_rate_init_dps)
    panel.thetaRef = math.radians(cfg.angle_ref_deg)
    panel.r_HB_B = list(cfg.hinge_location_B)
    dcm_hb = rbk.MRP2C(np.asarray(cfg.sigma_HB, dtype=float))
    panel.dcm_HB = [[float(value) for value in row] for row in dcm_hb]
    panel.IPntS_S = [
        [float(cfg.inertia_kg_m2[col]) if row == col else 0.0 for col in range(3)]
        for row in range(3)
    ]
    apply_params(panel, cfg.params, f"hinge {panel.ModelTag!r}")
    bundle.sc.addStateEffector(panel)
    ctx.add_dyn(panel)
    ctx.register_tag(panel.ModelTag, panel)
    draw_part(bundle, panel.ModelTag, panel.hingedRigidBodyConfigLogOutMsg, cfg.viz)
    stream = f"hinge_{cfg.name}"
    bundle.hinge_msgs[stream] = (panel.hingedRigidBodyOutMsg, cfg.recorder)
    if cfg.motor is not None:
        build_motor(
            ctx,
            bundle,
            panel.ModelTag,
            stream,
            cfg.motor,
            panel.hingedRigidBodyOutMsg,
            panel.motorTorqueInMsg,
            dcm_hb.T @ np.array([0.0, 1.0, 0.0]),
        )


__all__ = ["build_structure"]
