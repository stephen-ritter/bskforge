#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Recorder build phase: attach Basilisk recorders for configured streams."""

from __future__ import annotations

from typing import Any

from bskforge.build.context import (
    DYN_TASK,
    FSW_TASK,
    RecorderSpec,
    SimContext,
    SpacecraftBundle,
)
from bskforge.schema.recorder import RecorderConfig


def build_recorders(ctx: SimContext) -> None:
    """Attach recorders for state, control torque, RW speeds and sensors."""
    for bundle in ctx.bundles.values():
        name = bundle.config.name

        _record(
            ctx,
            bundle,
            f"{name}.state",
            bundle.sc.scStateOutMsg,
            bundle.config.logging.state,
        )

        if "control" in bundle.fsw:
            _record(
                ctx,
                bundle,
                f"{name}.control_torque",
                bundle.fsw["control"].cmdTorqueOutMsg,
                bundle.config.logging.control_torque,
            )

        if "torque_filter" in bundle.fsw:
            _record(
                ctx,
                bundle,
                f"{name}.filtered_torque",
                bundle.fsw["torque_filter"].cmdTorqueOutMsg,
                bundle.config.logging.control_torque,
            )

        if bundle.rw is not None:
            cfg = bundle.config.logging.rw_speeds or bundle.rw.recorder_cfg
            _record(
                ctx,
                bundle,
                f"{name}.rw_speeds",
                bundle.rw.effector.rwSpeedOutMsg,
                cfg,
            )

        for sensor_name, (msg, rec_cfg) in bundle.sensor_msgs.items():
            _record(ctx, bundle, f"{name}.{sensor_name}", msg, rec_cfg)

        for hinge_name, (msg, rec_cfg) in bundle.hinge_msgs.items():
            _record(ctx, bundle, f"{name}.{hinge_name}", msg, rec_cfg)

        for body_name, (msg, rec_cfg) in bundle.body_msgs.items():
            _record(ctx, bundle, f"{name}.{body_name}", msg, rec_cfg)

        if bundle.estimator_msg is not None:
            _record(
                ctx,
                bundle,
                f"{name}.nav_state",
                bundle.estimator_msg,
                RecorderConfig(),
                task=FSW_TASK,
            )

        if bundle.thruster is not None and bundle.thruster.cmd_src_msg is not None:
            _record(
                ctx,
                bundle,
                f"{name}.thruster_cmds",
                bundle.thruster.cmd_src_msg,
                RecorderConfig(),
            )

        if bundle.thruster is not None and bundle.thruster.tank is not None:
            _record(
                ctx,
                bundle,
                f"{name}.fuel",
                bundle.thruster.tank.fuelTankOutMsg,
                RecorderConfig(),
            )

        if bundle.cmg is not None:
            _record(
                ctx,
                bundle,
                f"{name}.cmg_states",
                bundle.cmg.effector.speedOutMsg,
                bundle.cmg.recorder_cfg,
            )
            if bundle.cmg.cmd_src_msg is not None:
                _record(
                    ctx,
                    bundle,
                    f"{name}.cmg_cmds",
                    bundle.cmg.cmd_src_msg,
                    RecorderConfig(),
                )

        if bundle.mtb is not None and bundle.mtb.cmd_src_msg is not None:
            _record(
                ctx,
                bundle,
                f"{name}.mtb_cmds",
                bundle.mtb.cmd_src_msg,
                RecorderConfig(),
            )


def _record(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    key: str,
    msg: Any,
    cfg: RecorderConfig | None,
    task: str = DYN_TASK,
) -> None:
    """Create one recorder on ``msg`` and register it for export."""
    if cfg is None or not cfg.enabled:
        return
    recorder = ctx.attach_recorder(msg, cfg.sample_time, task)
    bundle.recorders.append(RecorderSpec(key=key, recorder=recorder))
