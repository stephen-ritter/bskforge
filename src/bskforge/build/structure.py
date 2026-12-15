#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Structure build phase: hinged appendages on the vehicle's dynamics.

One ``[[spacecraft.hinge]]`` row becomes a Basilisk hinged rigid body added
to the spacecraft system, so its two states -- hinge angle and rate -- are
integrated with the hub and its momentum exchange with the bus is real. The
declared inertia is diagonal in the hinge frame, which is the module's own
assumption; the center of mass sits on the hinge frame's ``s1`` axis at the
declared distance.

Absence law: an empty list builds no module. A vehicle with no declared
hinge integrates the hub it had before hinges existed.
"""

from __future__ import annotations

import math

import numpy as np
from Basilisk.simulation import hingedRigidBodyStateEffector
from Basilisk.utilities import RigidBodyKinematics as rbk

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
    bundle.hinge_msgs[f"hinge_{cfg.name}"] = (panel.hingedRigidBodyOutMsg, cfg.recorder)


__all__ = ["build_structure"]
