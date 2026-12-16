#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Downlink build phase: bytes attempted, delivered, dropped and remaining.

Each ``[[downlinks]]`` entry becomes a ``SimpleStorageUnit`` queue drained by
``DownlinkHandling`` over the ground link's budget. ``LinkBudget`` ignores the
horizon, so ``bitRateRequest`` is held at zero while the station has no access.
"""

from __future__ import annotations

from typing import Any

from Basilisk.simulation import downlinkHandling, simpleStorageUnit
from Basilisk.utilities import macros

from bskforge.build.context import SimContext
from bskforge.errors import BuildError
from bskforge.schema.downlink import DownlinkConfig

# Basilisk does not export the removal-policy enum to Python by name.
_REMOVAL_POLICY: dict[str, int] = {
    "attempted": downlinkHandling.DownlinkHandling.RemovalPolicy_REMOVE_ATTEMPTED,
    "delivered": downlinkHandling.DownlinkHandling.RemovalPolicy_REMOVE_DELIVERED_ONLY,
}


def build_downlinks(ctx: SimContext) -> None:
    """Build every declared downlink over its ground link's budget."""
    for cfg in ctx.config.downlinks:
        _build_one(ctx, cfg)


def _build_one(ctx: SimContext, cfg: DownlinkConfig) -> None:
    """Attach one storage queue and one downlink handler to the link budget."""
    budget = ctx.link_budgets.get((cfg.station, cfg.parent))
    if budget is None:
        raise BuildError(
            f"downlink {cfg.name!r}: spacecraft {cfg.parent!r} has no link to "
            f"{cfg.station!r}; traffic needs a radio path, so declare "
            "[[spacecraft.link]] for that site"
        )
    tag = f"{cfg.parent}_{cfg.name}"
    queue = simpleStorageUnit.SimpleStorageUnit()
    queue.ModelTag = f"{tag}_queue"
    queue.storageCapacity = cfg.bits_available
    queue.setDataBuffer(cfg.bits_available)
    drain = downlinkHandling.DownlinkHandling()
    drain.ModelTag = tag
    drain.nodeDataName = cfg.name
    drain.setBitRateRequest(cfg.bit_rate_request)
    drain.setPacketSizeBits(cfg.packet_size_bits)
    drain.setMaxRetransmissions(cfg.max_retransmissions)
    drain.setRemovalPolicy(_REMOVAL_POLICY[cfg.remove_on])
    drain.linkBudgetInMsg.subscribeTo(budget.linkBudgetOutPayload)
    drain.addStorageUnitToDownlink(queue.storageUnitDataOutMsg)
    queue.addDataNodeToModel(drain.nodeDataOutMsg)
    if cfg.rng_seed is not None:
        drain.RNGSeed = int(cfg.rng_seed)
        queue.RNGSeed = int(cfg.rng_seed)
    ctx.add_dyn(queue)
    ctx.register_tag(queue.ModelTag, queue)
    ctx.add_dyn(drain)
    ctx.register_tag(drain.ModelTag, drain)
    _hold_rate_until_access(ctx, cfg, drain)
    ctx.add_scenario_recorder(f"{cfg.parent}.{cfg.name}", drain.downlinkOutMsg)


def _hold_rate_until_access(
    ctx: SimContext,
    cfg: DownlinkConfig,
    drain: downlinkHandling.DownlinkHandling,
) -> None:
    """Set ``bitRateRequest`` to zero while the station has no access to the vehicle.

    Implemented as a Basilisk event because ``DownlinkHandling`` has no access input.
    """
    access = ctx.ground_access_msgs.get((cfg.station, cfg.parent))
    if access is None:
        raise BuildError(
            f"downlink {cfg.name!r}: station {cfg.station!r} publishes no access "
            f"message for {cfg.parent!r}; ground stations must be built before "
            "station links"
        )
    name = f"{cfg.parent}_{cfg.name}_horizon"
    declared = float(cfg.bit_rate_request)
    read_access = access.addSubscriber()
    open_now = False

    def access_changed(_sim: Any) -> bool:
        """Return True when the handler's state differs from station access."""
        return bool(read_access().hasAccess) != open_now

    def match_access(_sim: Any) -> None:
        """Match the handler's rate to station access and re-arm the event."""
        nonlocal open_now
        open_now = bool(read_access().hasAccess)
        drain.setBitRateRequest(declared if open_now else 0.0)
        ctx.sim.setEventActivity(name, True)

    drain.setBitRateRequest(0.0)
    ctx.sim.createNewEvent(
        name,
        macros.sec2nano(float(ctx.config.simulation.dt.dynamics)),
        eventActive=True,
        conditionFunction=access_changed,
        actionFunction=match_access,
        exactRateMatch=False,
    )


__all__ = ["build_downlinks"]
