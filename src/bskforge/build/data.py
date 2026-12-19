#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Data build phase: ``[spacecraft.data]`` storage, instruments and transmitters.

Each device and its power load read one ``DeviceSwitch``; a schedule sets it
from ``windows``, and a caller can set it through ``DataBundle.switches``. A
pointing gate sits between them: the switch enables the gate's controller and
the device and its load follow the gate.
Runs after ground stations and mapping, whose access it reads, and before power,
which takes the loads from ``bundle.power_nodes``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.fswAlgorithms import (
    scanningInstrumentController,
    simpleInstrumentController,
)
from Basilisk.simulation import (
    mappingInstrument,
    partitionedStorageUnit,
    simpleInstrument,
    simplePowerSink,
    simpleStorageUnit,
    simpleTransmitter,
    spaceToGroundTransmitter,
)
from Basilisk.utilities import macros

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.data import DataSection, InstrumentConfig, Switched

_NODE_PRIORITY = 45
_GATE_PRIORITY = 46
_SCHEDULE_PRIORITY = 47
_STORAGE_PRIORITY = 44


@dataclass
class DataBundle:
    """A vehicle's built storage and devices, by device name."""

    storage: Any
    devices: dict[str, Any] = field(default_factory=dict)
    switches: dict[str, DeviceSwitch] = field(default_factory=dict)


def build_data(ctx: SimContext) -> None:
    """Build the onboard data of every vehicle that declares it."""
    for bundle in ctx.bundles.values():
        section = bundle.config.data
        if section is not None:
            bundle.data = _build_vehicle(ctx, bundle, section)


def _build_vehicle(
    ctx: SimContext, bundle: SpacecraftBundle, section: DataSection
) -> DataBundle:
    name = bundle.config.name
    storage = _storage(name, section)
    data = DataBundle(storage=storage)
    for inst in section.instrument:
        switch = _switch(ctx, bundle, inst)
        device = switch
        if inst.pointing is not None:
            device = _pointing_gate(ctx, bundle, inst, switch)
        _power_load(ctx, bundle, inst, device)
        for msg in _instrument(ctx, bundle, inst, device):
            storage.addDataNodeToModel(msg)
        data.switches[inst.name] = switch
    for tx_cfg in section.transmitter:
        switch = _switch(ctx, bundle, tx_cfg)
        _power_load(ctx, bundle, tx_cfg, switch)
        if tx_cfg.stations:
            tx = spaceToGroundTransmitter.SpaceToGroundTransmitter()
            for station in tx_cfg.stations:
                tx.addAccessMsgToTransmitter(ctx.ground_access_msgs[(station, name)])
        else:
            tx = simpleTransmitter.SimpleTransmitter()
        tx.ModelTag = f"{name}_{tx_cfg.name}"
        tx.nodeBaudRate = -tx_cfg.rate_bps
        tx.packetSize = -tx_cfg.packet_bits
        tx.numBuffers = tx_cfg.buffers
        tx.nodeStatusInMsg.subscribeTo(switch.command)
        tx.addStorageUnitToTransmitter(storage.storageUnitDataOutMsg)
        storage.addDataNodeToModel(tx.nodeDataOutMsg)
        apply_params(tx, tx_cfg.params, f"transmitter {tx.ModelTag!r}")
        ctx.add_dyn(tx, priority=_NODE_PRIORITY)
        ctx.register_tag(tx.ModelTag, tx)
        ctx.add_scenario_recorder(f"{name}.{tx_cfg.name}", tx.nodeDataOutMsg)
        data.devices[tx_cfg.name] = tx
        data.switches[tx_cfg.name] = switch
    apply_params(storage, section.params, f"storage {storage.ModelTag!r}")
    ctx.add_dyn(storage, priority=_STORAGE_PRIORITY)
    ctx.register_tag(storage.ModelTag, storage)
    ctx.add_scenario_recorder(f"{name}.storage", storage.storageUnitDataOutMsg)
    for inst in section.instrument:
        data.devices[inst.name] = ctx.modules_by_tag[f"{name}_{inst.name}"]
    return data


def _storage(name: str, section: DataSection) -> Any:
    """The storage unit, holding ``initial_bits``; capacity is set first to fit them."""
    capacity, initial = int(section.capacity_bits), int(section.initial_bits)
    if section.partitions:
        partitioned = partitionedStorageUnit.PartitionedStorageUnit()
        for partition in section.partitions:
            partitioned.addPartition(partition)
        partitioned.storageCapacity = capacity
        if initial > 0:
            partitioned.setDataBuffer([section.initial_name], [initial])
        storage: Any = partitioned
    else:
        simple = simpleStorageUnit.SimpleStorageUnit()
        simple.storageCapacity = capacity
        if initial > 0:
            simple.setDataBuffer(initial)
        storage = simple
    storage.ModelTag = f"{name}_storage"
    return storage


def _instrument(
    ctx: SimContext,
    bundle: SpacecraftBundle,
    cfg: InstrumentConfig,
    switch: DeviceSwitch,
) -> list[Any]:
    """Build the instrument; return the data messages the storage takes."""
    name = bundle.config.name
    tag = f"{name}_{cfg.name}"
    if cfg.type == "simple":
        inst = simpleInstrument.SimpleInstrument()
        inst.nodeDataName = cfg.data_name or cfg.name
        inst.nodeStatusInMsg.subscribeTo(switch.command)
        outputs = [inst.nodeDataOutMsg]
        ctx.add_scenario_recorder(f"{name}.{cfg.name}", inst.nodeDataOutMsg)
    else:
        mapping = ctx.modules_by_tag.get(f"{name}_groundMapping")
        if mapping is None:
            raise BuildError(
                f"spacecraft {name!r}: mapping instrument {cfg.name!r} reads the "
                "access of [spacecraft.ground_mapping], and there is none"
            )
        inst = mappingInstrument.MappingInstrument()
        for index, access in enumerate(mapping.accessOutMsgs):
            inst.addMappingPoint(access, f"{cfg.data_name or cfg.name}_{index}")
        outputs = list(inst.dataNodeOutMsgs)
    inst.ModelTag = tag
    inst.nodeBaudRate = cfg.rate_bps
    apply_params(inst, cfg.params, f"instrument {tag!r}")
    ctx.add_dyn(inst, priority=_NODE_PRIORITY)
    ctx.register_tag(tag, inst)
    return outputs


class DeviceSwitch:
    """On/off for a device: ``DeviceCmdMsg`` to data, ``DeviceStatusMsg`` to power."""

    def __init__(self, on: bool) -> None:
        """Start ``on`` or off."""
        self.command = messaging.DeviceCmdMsg()
        self.status = messaging.DeviceStatusMsg()
        self.set(on)

    def set(self, on: bool, nanos: int = 0, module_id: int = 0) -> None:
        """Turn the device on or off from ``nanos``."""
        self.on = on
        self.command.write(
            messaging.DeviceCmdMsgPayload(deviceCmd=int(on)), nanos, module_id
        )
        self.status.write(
            messaging.DeviceStatusMsgPayload(deviceStatus=int(on)), nanos, module_id
        )


def _switch(ctx: SimContext, bundle: SpacecraftBundle, cfg: Switched) -> DeviceSwitch:
    """The device's switch and its schedule."""
    switch = DeviceSwitch(_on_at(cfg, 0.0))
    bundle.held.append(switch)
    if cfg.windows:
        schedule = _Schedule(cfg, switch)
        schedule.ModelTag = f"{bundle.config.name}_{cfg.name}_schedule"
        ctx.add_dyn(schedule, priority=_SCHEDULE_PRIORITY)
        bundle.held.append(schedule)
    return switch


def _power_load(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: Switched, switch: DeviceSwitch
) -> None:
    """A power sink drawing ``power_w`` while ``switch`` is on."""
    if cfg.power_w is not None:
        sink = simplePowerSink.SimplePowerSink()
        sink.ModelTag = f"{bundle.config.name}_{cfg.name}_power"
        sink.nodePowerOut = -cfg.power_w
        sink.nodeStatusInMsg.subscribeTo(switch.status)
        ctx.add_dyn(sink, priority=_NODE_PRIORITY)
        ctx.register_tag(sink.ModelTag, sink)
        bundle.power_nodes.append(sink)


def _pointing_gate(
    ctx: SimContext, bundle: SpacecraftBundle, cfg: InstrumentConfig, enable: Any
) -> DeviceSwitch:
    """The instrument controller ``cfg.pointing`` names; return its gated switch."""
    gate_cfg = cfg.pointing
    assert gate_cfg is not None
    name = bundle.config.name
    tag = f"{name}_{cfg.name}_controller"
    if gate_cfg.mode == "scan":
        controller = scanningInstrumentController.scanningInstrumentController()
        controller.accessInMsg.subscribeTo(
            ctx.ground_access_msgs[(gate_cfg.target, name)]
        )
    else:
        controller = simpleInstrumentController.simpleInstrumentController()
        controller.locationAccessInMsg.subscribeTo(
            ctx.ground_access_msgs[(gate_cfg.target, name)]
        )
        if gate_cfg.hold_s:
            fsw_dt = ctx.config.simulation.dt.fsw
            controller.useDurationImaging = 1
            controller.acquisitionTime = macros.sec2nano(gate_cfg.hold_s)
            controller.allowedTime = macros.sec2nano(gate_cfg.hold_s + fsw_dt)
        if gate_cfg.at is not None:
            controller.imagingTime = macros.sec2nano(gate_cfg.at)
            tolerance = macros.sec2nano(gate_cfg.tolerance_s)
            controller.timeToleranceLower = tolerance
            controller.timeToleranceUpper = tolerance
    controller.ModelTag = tag
    controller.attErrTolerance = float(np.tan(np.radians(gate_cfg.max_error_deg) / 4))
    if gate_cfg.max_rate_deg_s is not None:
        controller.useRateTolerance = 1
        controller.rateErrTolerance = float(np.radians(gate_cfg.max_rate_deg_s))
    controller.deviceStatusInMsg.subscribeTo(enable.status)
    if bundle.modes is not None:
        bundle.modes.add_error_input(controller.attGuidInMsg)
    else:
        error = bundle.fsw.get("error_msg")
        if error is None:
            raise BuildError(
                f"spacecraft {name!r}: instrument {cfg.name!r} points through the "
                "vehicle's attitude error; declare [spacecraft.fsw.guidance]"
            )
        controller.attGuidInMsg.subscribeTo(error)
    apply_params(controller, gate_cfg.params, f"instrument controller {tag!r}")
    ctx.add_fsw(controller)
    ctx.register_tag(tag, controller)
    gated = DeviceSwitch(False)
    follow = _Follow(controller.deviceCmdOutMsg, gated)
    follow.ModelTag = f"{name}_{cfg.name}_gate"
    ctx.add_dyn(follow, priority=_GATE_PRIORITY)
    bundle.held.extend([gated, follow])
    ctx.add_scenario_recorder(f"{name}.{cfg.name}.gate", gated.command)
    return gated


def _on_at(cfg: Switched, t: float) -> bool:
    if not cfg.windows:
        return cfg.on
    return any(w.start <= t < w.stop for w in cfg.windows)


class _Follow(sysModel.SysModel):
    """Set a switch from a controller's last ``DeviceCmdMsg``."""

    def __init__(self, command: Any, switch: DeviceSwitch) -> None:
        super().__init__()
        self.command = messaging.DeviceCmdMsgReader()
        self.command.subscribeTo(command)
        self.switch = switch

    def UpdateState(self, CurrentSimNanos: int) -> None:
        on = self.command.isWritten() and bool(self.command().deviceCmd)
        self.switch.set(on, CurrentSimNanos, self.moduleID)


class _Schedule(sysModel.SysModel):
    """Switch a device from its windows each step."""

    def __init__(self, cfg: Switched, switch: DeviceSwitch) -> None:
        super().__init__()
        self.cfg = cfg
        self.switch = switch

    def UpdateState(self, CurrentSimNanos: int) -> None:
        on = _on_at(self.cfg, CurrentSimNanos * macros.NANO2SEC)
        self.switch.set(on, CurrentSimNanos, self.moduleID)


__all__ = ["DataBundle", "DeviceSwitch", "build_data"]
