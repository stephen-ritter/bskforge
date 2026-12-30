#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Power build phase: ``[spacecraft.power]`` battery, solar array and loads.

Builds one ``SimpleBattery``, one ``SimpleSolarPanel``, a housekeeping
``SimplePowerSink``, one ``ReactionWheelPower`` per wheel and one
``SimplePowerSink`` per declared device; modules that draw power join them. Power
only reads vehicle state; it never limits commands. No section builds no modules.
"""

from __future__ import annotations

import math
from typing import Any

from Basilisk.architecture import messaging
from Basilisk.simulation import (
    ReactionWheelPower,
    antennaPower,
    simpleBattery,
    simplePowerMonitor,
    simplePowerSink,
    simpleSolarPanel,
)

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import ensure_eclipse_msg
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError

# Nodes run before storage so the battery integrates this tick's power.
_NODE_PRIORITY = 40
_STORAGE_PRIORITY = 60
# The message a power node reports its draw in, from C++ and from C.
_USAGE = (messaging.PowerNodeUsageMsg, messaging.PowerNodeUsageMsg_C)


def build_power(ctx: SimContext) -> None:
    """Build the electrical system of every vehicle that declares one."""
    for bundle in ctx.bundles.values():
        section = bundle.config.power
        if section is None:
            continue
        nodes = _build_nodes(ctx, bundle)
        _build_battery(ctx, bundle, nodes)
        if section.monitor is not None:
            _build_monitor(ctx, bundle, nodes)


def connect_module_loads(ctx: SimContext) -> None:
    """Join each vehicle's drawing modules to its battery and monitor.

    Raises:
        BuildError: A listed module has no ``nodePowerOutMsg``.
    """
    for bundle in ctx.bundles.values():
        cfg = bundle.config.power
        if cfg is None:
            continue
        name = bundle.config.name
        stores = [ctx.modules_by_tag[f"{name}_battery"]]
        if cfg.monitor is not None:
            stores.append(ctx.modules_by_tag[f"{name}_{cfg.monitor.name}"])
        for load in cfg.loads.modules:
            draw = getattr(
                ctx.modules_by_tag[f"{name}_{load}"], "nodePowerOutMsg", None
            )
            # Basilisk crashes the process on a missing message.
            if not isinstance(draw, _USAGE):
                raise BuildError(
                    f"spacecraft {name!r}: power load {load!r} needs a "
                    "PowerNodeUsageMsg nodePowerOutMsg"
                )
            for store in stores:
                store.addPowerNodeToModel(draw)


def _build_nodes(ctx: SimContext, bundle: SpacecraftBundle) -> list[Any]:
    """Build every producer and consumer node feeding one battery."""
    cfg = bundle.config.power
    assert cfg is not None
    name = bundle.config.name
    nodes: list[Any] = []

    panel = simpleSolarPanel.SimpleSolarPanel()
    panel.ModelTag = f"{name}_array"
    normal = _unit(cfg.array.nHat_B)
    panel.setPanelParameters(normal, cfg.array.area_m2, cfg.array.efficiency)
    panel.stateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    panel.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    panel.sunEclipseInMsg.subscribeTo(ensure_eclipse_msg(ctx, bundle))
    apply_params(panel, cfg.array.params, f"array {panel.ModelTag!r}")
    ctx.add_dyn(panel, priority=_NODE_PRIORITY)
    ctx.register_tag(panel.ModelTag, panel)
    nodes.append(panel)

    if cfg.loads.housekeeping_w > 0.0:
        sink = simplePowerSink.SimplePowerSink()
        sink.ModelTag = f"{name}_hk"
        # Basilisk convention: negative node power is a load.
        sink.nodePowerOut = -cfg.loads.housekeeping_w
        ctx.add_dyn(sink, priority=_NODE_PRIORITY)
        ctx.register_tag(sink.ModelTag, sink)
        nodes.append(sink)

    if cfg.loads.wheels and bundle.rw is not None:
        # One node per wheel, in factory order.
        for index in range(len(bundle.rw.effector.rwOutMsgs)):
            load = ReactionWheelPower.ReactionWheelPower()
            load.ModelTag = f"{name}_rwp{index}"
            load.basePowerNeed = cfg.loads.wheel_base_w
            # One efficiency for both directions so regen never exceeds drive cost.
            load.elecToMechEfficiency = cfg.loads.wheel_efficiency
            load.mechToElecEfficiency = cfg.loads.wheel_efficiency
            load.rwStateInMsg.subscribeTo(bundle.rw.effector.rwOutMsgs[index])
            ctx.add_dyn(load, priority=_NODE_PRIORITY)
            ctx.register_tag(load.ModelTag, load)
            nodes.append(load)

    if cfg.loads.antennas:
        for antenna in bundle.antennas:
            load = antennaPower.AntennaPower()
            load.ModelTag = f"{antenna.ModelTag}_power"
            load.basePowerNeed = cfg.loads.antenna_base_w
            load.antennaSetStateInMsg.subscribeTo(antenna.antennaOutMsg)
            ctx.add_dyn(load, priority=_NODE_PRIORITY)
            ctx.register_tag(load.ModelTag, load)
            nodes.append(load)

    nodes.extend(bundle.power_nodes)

    for device in cfg.loads.devices:
        sink = simplePowerSink.SimplePowerSink()
        sink.ModelTag = f"{name}_dev_{device.name}"
        sink.nodePowerOut = -device.power_w
        apply_params(sink, device.params, f"device load {sink.ModelTag!r}")
        ctx.add_dyn(sink, priority=_NODE_PRIORITY)
        ctx.register_tag(sink.ModelTag, sink)
        nodes.append(sink)

    return nodes


def _build_battery(ctx: SimContext, bundle: SpacecraftBundle, nodes: list[Any]) -> None:
    """Build the battery and connect every power node to it."""
    cfg = bundle.config.power
    assert cfg is not None
    battery = simpleBattery.SimpleBattery()
    battery.ModelTag = f"{bundle.config.name}_battery"
    battery.storageCapacity = cfg.battery.capacity_ws
    battery.storedCharge_Init = cfg.battery.capacity_ws * cfg.battery.initial_fraction
    for node in nodes:
        battery.addPowerNodeToModel(node.nodePowerOutMsg)
    apply_params(battery, cfg.battery.params, f"battery {battery.ModelTag!r}")
    ctx.add_dyn(battery, priority=_STORAGE_PRIORITY)
    ctx.register_tag(battery.ModelTag, battery)


def _build_monitor(ctx: SimContext, bundle: SpacecraftBundle, nodes: list[Any]) -> None:
    """Attach a second accumulator over the same power nodes as the battery."""
    cfg = bundle.config.power
    assert cfg is not None and cfg.monitor is not None
    monitor = simplePowerMonitor.SimplePowerMonitor()
    monitor.ModelTag = f"{bundle.config.name}_{cfg.monitor.name}"
    monitor.storedCharge_Init = cfg.monitor.initial_charge_J
    for node in nodes:
        monitor.addPowerNodeToModel(node.nodePowerOutMsg)
    apply_params(monitor, cfg.monitor.params, f"power monitor {monitor.ModelTag!r}")
    ctx.add_dyn(monitor, priority=_STORAGE_PRIORITY)
    ctx.register_tag(monitor.ModelTag, monitor)


def _unit(vector: list[float]) -> list[float]:
    """Normalize a non-zero vector; the panel scales power by its normal's length."""
    norm = math.sqrt(sum(component * component for component in vector))
    return [component / norm for component in vector]


__all__ = ["build_power", "connect_module_loads"]
