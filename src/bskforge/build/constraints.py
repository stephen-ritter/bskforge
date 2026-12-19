#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Constraint build phase: joints between spacecraft and the child's placement."""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.simulation import constraintDynamicEffector, svIntegrators
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.context import SimContext
from bskforge.build.registry import apply_params
from bskforge.schema.constraints import ConstraintConfig


def build_constraints(ctx: SimContext) -> None:
    """Join each constrained pair, place each child and sync their integration."""
    joints = ctx.config.constraints
    if not joints:
        return
    order = [sc.name for sc in ctx.config.spacecraft]
    for joint in sorted(joints, key=lambda j: order.index(j.child)):
        _place_child(ctx, joint)
        _build_joint(ctx, joint)
    for group in _groups(joints, order):
        _integrate_together(ctx, group, joints)


def _column(value: Any) -> np.ndarray:
    """Return a Basilisk ``[[x], [y], [z]]`` vector as a flat array."""
    return np.asarray(value, dtype=float).reshape(3)


def _place_child(ctx: SimContext, joint: ConstraintConfig) -> None:
    """Set the child's initial state so the joint starts closed."""
    parent = ctx.bundles[joint.parent].sc.hub
    child = ctx.bundles[joint.child].sc.hub
    dcm_b1n = rbk.MRP2C(_column(parent.sigma_BNInit))
    dcm_b2b1 = rbk.MRP2C(np.asarray(joint.sigma_child_parent, dtype=float))
    dcm_b2n = dcm_b2b1 @ dcm_b1n
    r_c1 = _column(parent.r_CN_NInit)
    r_b1 = r_c1 - dcm_b1n.T @ _column(parent.r_BcB_B)
    point = r_b1 + dcm_b1n.T @ (
        np.asarray(joint.parent_point_B) + np.asarray(joint.offset_B)
    )
    r_b2 = point - dcm_b2n.T @ np.asarray(joint.child_point_B)
    r_c2 = r_b2 + dcm_b2n.T @ _column(child.r_BcB_B)
    omega_b1 = _column(parent.omega_BN_BInit)
    v_c2 = _column(parent.v_CN_NInit) + np.cross(dcm_b1n.T @ omega_b1, r_c2 - r_c1)
    child.r_CN_NInit = [[float(c)] for c in r_c2]
    child.v_CN_NInit = [[float(c)] for c in v_c2]
    child.sigma_BNInit = [[float(c)] for c in rbk.C2MRP(dcm_b2n)]
    child.omega_BN_BInit = [[float(c)] for c in dcm_b2b1 @ omega_b1]


def _build_joint(ctx: SimContext, joint: ConstraintConfig) -> None:
    """Create the constraint effector on both vehicles, parent first."""
    effector = constraintDynamicEffector.ConstraintDynamicEffector()
    effector.ModelTag = joint.name
    effector.setR_P1B1_B1(list(joint.parent_point_B))
    effector.setR_P2B2_B2(list(joint.child_point_B))
    effector.setR_P2P1_B1Init(list(joint.offset_B))
    effector.setSigma_B2B1Init(list(joint.sigma_child_parent))
    effector.setAlpha(joint.alpha)
    effector.setBeta(joint.beta)
    apply_params(effector, joint.params, f"constraint {joint.name!r}")
    ctx.bundles[joint.parent].sc.addDynamicEffector(effector)
    ctx.bundles[joint.child].sc.addDynamicEffector(effector)
    ctx.add_dyn(effector)
    ctx.register_tag(joint.name, effector)
    ctx.bundles[joint.parent].held.append(effector)


def _groups(joints: list[ConstraintConfig], order: list[str]) -> list[list[str]]:
    """Return the sets of vehicles joined directly or through others, in order."""
    group_of = {name: {name} for name in order}
    for joint in joints:
        merged = group_of[joint.parent] | group_of[joint.child]
        for name in merged:
            group_of[name] = merged
    seen: list[set[str]] = []
    for name in order:
        group = group_of[name]
        if len(group) > 1 and group not in seen:
            seen.append(group)
    return [sorted(group, key=order.index) for group in seen]


def _integrate_together(
    ctx: SimContext, group: list[str], joints: list[ConstraintConfig]
) -> None:
    """Integrate a joined group by one RKF45 integrator on its first vehicle."""
    lead = ctx.bundles[group[0]]
    integrator = svIntegrators.svIntegratorRKF45(lead.sc)
    members = [j for j in joints if j.parent in group]
    abs_tol = [j.abs_tol for j in members if j.abs_tol is not None]
    rel_tol = [j.rel_tol for j in members if j.rel_tol is not None]
    if abs_tol:
        integrator.setAbsoluteTolerance(min(abs_tol))
    if rel_tol:
        integrator.setRelativeTolerance(min(rel_tol))
    lead.sc.setIntegrator(integrator)
    for name in group[1:]:
        lead.sc.syncDynamicsIntegration(ctx.bundles[name].sc)
    lead.held.append(integrator)
