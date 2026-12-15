#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Power build phase: the electrical budget of a craft that declares one.

``[spacecraft.power]`` assembles four Basilisk module families into the
graph the schema promises: one ``SimpleBattery`` (storage, and the single
place the bus balance is kept), one ``SimpleSolarPanel`` (the earner: its
normal, the sun, and the planet's shadow decide the watts), one
``SimplePowerSink`` (the housekeeping demand), and one
``ReactionWheelPower`` per wheel when the craft has wheels and the schema
has not refused them. Each node reports itself onto the bus; the battery
sums them, integrates joules, and says what is left.

Two laws govern this phase, and both are visible in the code:

Absence law. No ``[spacecraft.power]``, no modules - not a module that
does nothing, no modules at all. A scenario that never speaks of watts
keeps the graph, the tick cadence and the trajectory digests it had
before power existed, so every bench written before this phase keeps
reproducing byte for byte.

Read-only law. Power WATCHES the mission and never touches it. The panel
and wheel loads subscribe to state that already exists (hub state, the
sun, the shadow, the wheels' own state messages); nothing here writes a
torque, caps a command or dims a sensor. A dead battery is a loud,
recorded fact for the operator - enforcement (load shedding, brownout
modes) is a different, louder rung and would arrive here as new schema,
never smuggled in as a side effect.

Ordering is the same one the recorder phase trusts: producers get one
priority, the battery that consumes their current-tick outputs gets a
later one, the recorder (priority 100) therefore reads the closed books
of the tick it samples.
"""

from __future__ import annotations

import math
from typing import Any

from Basilisk.simulation import (
    ReactionWheelPower,
    simpleBattery,
    simplePowerMonitor,
    simplePowerSink,
    simpleSolarPanel,
)

from bskforge.build.context import SimContext, SpacecraftBundle
from bskforge.build.environment import ensure_eclipse_msg
from bskforge.build.registry import apply_params

# Producers first, storage second: within one tick the battery must
# integrate the watts its nodes actually reported THIS tick, not last.
_NODE_PRIORITY = 40
_STORAGE_PRIORITY = 60


def build_power(ctx: SimContext) -> None:
    """Build the electrical system of every vehicle declaring one.

    Args:
        ctx: Build context, with spacecraft, environment and effectors
            already built (the panel needs the hub state and the shadow,
            the wheel loads need the wheels).
    """
    for bundle in ctx.bundles.values():
        section = bundle.config.power
        if section is None:
            continue
        nodes = _build_nodes(ctx, bundle)
        _build_battery(ctx, bundle, nodes)
        if section.monitor is not None:
            _build_monitor(ctx, bundle, nodes)


def _build_nodes(ctx: SimContext, bundle: SpacecraftBundle) -> list[Any]:
    """Build every producer and consumer node feeding one battery."""
    cfg = bundle.config.power
    assert cfg is not None  # caller checked; keeps mypy honest
    name = bundle.config.name
    nodes: list[Any] = []

    panel = simpleSolarPanel.SimpleSolarPanel()
    panel.ModelTag = f"{name}_array"
    normal = _unit(cfg.array.nHat_B)
    panel.setPanelParameters(normal, cfg.array.area_m2, cfg.array.efficiency)
    panel.stateInMsg.subscribeTo(bundle.sc.scStateOutMsg)
    panel.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    # The earner must know when it is dark. A scenario that declared an
    # eclipse model shares it; one that did not gets the same penumbra
    # module every later consumer will share, born here, never doubled.
    panel.sunEclipseInMsg.subscribeTo(ensure_eclipse_msg(ctx, bundle))
    apply_params(panel, cfg.array.params, f"array {panel.ModelTag!r}")
    ctx.add_dyn(panel, priority=_NODE_PRIORITY)
    ctx.register_tag(panel.ModelTag, panel)
    nodes.append(panel)

    if cfg.loads.housekeeping_w > 0.0:
        sink = simplePowerSink.SimplePowerSink()
        sink.ModelTag = f"{name}_hk"
        # Basilisk's sign law: a node NEGATIVE is a demand on the bus.
        sink.nodePowerOut = -cfg.loads.housekeeping_w
        ctx.add_dyn(sink, priority=_NODE_PRIORITY)
        ctx.register_tag(sink.ModelTag, sink)
        nodes.append(sink)

    if cfg.loads.wheels and bundle.rw is not None:
        # The effector's per-wheel state messages are the wheels' own
        # books; one power node per wheel, in the factory's order, so a
        # reader can tie a watt back to a device without a second map.
        for index in range(len(bundle.rw.effector.rwOutMsgs)):
            load = ReactionWheelPower.ReactionWheelPower()
            load.ModelTag = f"{name}_rwp{index}"
            load.basePowerNeed = cfg.loads.wheel_base_w
            # A motor's loss is a generator's loss: one number, both
            # directions, so regen can never pay out more than spinning
            # up cost. The module names its halves separately; keep them
            # married here.
            load.elecToMechEfficiency = cfg.loads.wheel_efficiency
            load.mechToElecEfficiency = cfg.loads.wheel_efficiency
            load.rwStateInMsg.subscribeTo(bundle.rw.effector.rwOutMsgs[index])
            ctx.add_dyn(load, priority=_NODE_PRIORITY)
            ctx.register_tag(load.ModelTag, load)
            nodes.append(load)

    return nodes


def _build_battery(ctx: SimContext, bundle: SpacecraftBundle, nodes: list[Any]) -> None:
    """Build the one storage node and hand it every node's books."""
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
    """Normalize a direction, the law the schema promised on ``nHat_B``.

    The panel module multiplies by its normal without looking back, so a
    vector of length 2 would silently double the watts; the schema
    refuses the zero vector at load, so here there is always a direction
    and only the magnitude is the build's to settle.
    """
    norm = math.sqrt(sum(component * component for component in vector))
    return [component / norm for component in vector]


__all__ = ["build_power"]
