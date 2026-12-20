#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Derived streams: boresight angles, osculating elements, merged states, IMU Δv."""

from __future__ import annotations

from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import dvAccumulation
from Basilisk.simulation import boreAngCalc, orbElemConvert, stateMerge

from bskforge.build.context import FSW_TASK, SimContext, SpacecraftBundle
from bskforge.build.fsw import body_state_msg
from bskforge.errors import BuildError


def build_outputs(ctx: SimContext, bundle: SpacecraftBundle) -> None:
    """The vehicle's boresights, elements and accumulated Δv."""
    cfg = bundle.config
    name = cfg.name
    for sight in cfg.boresights:
        module = boreAngCalc.BoreAngCalc()
        module.ModelTag = f"{name}_boresight_{sight.name}"
        module.boreVec_B = list(sight.boresight_B)
        module.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        if sight.body is not None:
            module.celBodyInMsg.subscribeTo(
                body_state_msg(ctx, sight.body, f"boresight {sight.name!r}")
            )
        else:
            assert sight.heading_N is not None
            module.inertialHeadingVec_N = list(sight.heading_N)
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.add_scenario_recorder(f"{name}.boresight_{sight.name}", module.angOutMsg)
    if cfg.elements:
        if ctx.central_mu is None:
            raise BuildError(f"spacecraft {name!r}: elements need a central body")
        converter = orbElemConvert.OrbElemConvert()
        converter.ModelTag = f"{name}_elements"
        converter.mu = ctx.central_mu
        converter.scStateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
        ctx.add_dyn(converter)
        ctx.register_tag(converter.ModelTag, converter)
        ctx.add_scenario_recorder(f"{name}.elements", converter.elemOutMsg)
    if cfg.fsw is not None and cfg.fsw.dv_accumulation is not None:
        _build_dv_accumulation(ctx, bundle, cfg.fsw.dv_accumulation.imu)


def build_merged_states(ctx: SimContext) -> None:
    """One ``stateMerge`` per ``[[merged_states]]``, streamed as ``<name>.state``."""
    for merged in ctx.config.merged_states:
        module = stateMerge.StateMerge()
        module.ModelTag = f"{merged.name}_stateMerge"
        module.attStateInMsg.subscribeTo(ctx.bundles[merged.attitude].sc.scStateOutMsg)
        module.transStateInMsg.subscribeTo(
            ctx.bundles[merged.translation].sc.scStateOutMsg
        )
        ctx.add_dyn(module)
        ctx.register_tag(module.ModelTag, module)
        ctx.add_scenario_recorder(f"{merged.name}.state", module.stateOutMsg)


def _build_dv_accumulation(ctx: SimContext, bundle: SpacecraftBundle, imu: str) -> None:
    """Pack the IMU's samples for ``dvAccumulation``; stream ``accumulated_dv``."""
    name = bundle.config.name
    sensor = ctx.modules_by_tag.get(f"{name}_{imu}")
    if sensor is None or not hasattr(sensor, "dcm_PB"):
        raise BuildError(
            f"spacecraft {name!r}: dv_accumulation reads imuSensor {imu!r}, and "
            "the vehicle has none by that name"
        )
    packer = _AccelPackets(sensor.sensorOutMsg, np.asarray(sensor.dcm_PB, dtype=float))
    packer.ModelTag = f"{name}_accelPackets"
    # After the IMU, at the dynamics rate, so every sample lands in the buffer.
    ctx.add_dyn(packer, priority=-50)
    bundle.held.append(packer)
    module = dvAccumulation.dvAccumulation()
    module.ModelTag = f"{name}_dvAccumulation"
    module.accPktInMsg.subscribeTo(packer.accOutMsg)
    ctx.add_fsw(module)
    ctx.register_tag(module.ModelTag, module)
    ctx.add_scenario_recorder(
        f"{name}.accumulated_dv", module.dvAcumOutMsg, task=FSW_TASK
    )


class _AccelPackets(sysModel.SysModel):
    """Keep the IMU's latest samples, in the body frame, as an ``AccDataMsg``."""

    def __init__(self, imu_msg: Any, dcm_PB: np.ndarray) -> None:
        super().__init__()
        self.imu = messaging.IMUSensorMsgReader()
        self.imu.subscribeTo(imu_msg)
        self.dcm_BP = dcm_PB.T
        # Written empty up front: dvAccumulation reads it at reset.
        self.accOutMsg = messaging.AccDataMsg()
        self.accOutMsg.write(messaging.AccDataMsgPayload())
        self.samples: list[tuple[int, list[float], list[float]]] = []
        self.capacity = len(messaging.AccDataMsgPayload().accPkts)

    def UpdateState(self, CurrentSimNanos: int) -> None:
        if self.imu.isWritten():
            reading = self.imu()
            accel = self.dcm_BP @ np.asarray(reading.AccelPlatform, dtype=float)
            gyro = self.dcm_BP @ np.asarray(reading.AngVelPlatform, dtype=float)
            sample = (int(CurrentSimNanos), [float(x) for x in accel], list(gyro))
            self.samples = [*self.samples, sample][-self.capacity :]
        payload = messaging.AccDataMsgPayload()
        packets = list(payload.accPkts)
        for slot, (time, accel, gyro) in enumerate(self.samples):
            packets[slot].measTime = time
            packets[slot].accel_B = accel
            packets[slot].gyro_B = [float(x) for x in gyro]
        payload.accPkts = packets
        self.accOutMsg.write(payload, CurrentSimNanos, self.moduleID)
