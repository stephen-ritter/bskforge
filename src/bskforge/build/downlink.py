#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Downlink build phase: bytes attempted, delivered, dropped and remaining.

One ``[[downlinks]]`` row becomes a queue and a drain. The queue is a finite
``SimpleStorageUnit`` holding the declared volume. The drain is
``DownlinkHandling``, reading the station tie's own link budget: it turns
carrier-to-noise into bit error rate and packet error rate, applies a retry
limit, and removes bits from the queue at the rate the path actually
supports. What reached the ground is a measurement the scenario can report;
assuming it all did is not.

Absence law: no ``[[downlinks]]``, no module. A scenario that never speaks of
bits keeps the dynamics task it had before downlinks existed.
"""

from __future__ import annotations

from Basilisk.simulation import downlinkHandling, simpleStorageUnit

from bskforge.build.context import SimContext
from bskforge.errors import BuildError
from bskforge.schema.downlink import DownlinkConfig

# A packet leaves storage either when it has been attempted or only once it
# has landed; the Basilisk enum is not exported to Python by name.
_REMOVAL_POLICY: dict[str, int] = {
    "attempted": downlinkHandling.DownlinkHandling.RemovalPolicy_REMOVE_ATTEMPTED,
    "delivered": downlinkHandling.DownlinkHandling.RemovalPolicy_REMOVE_DELIVERED_ONLY,
}


def build_downlinks(ctx: SimContext) -> None:
    """Build every declared downlink over its station tie's link budget."""
    for cfg in ctx.config.downlinks:
        _build_one(ctx, cfg)


def _build_one(ctx: SimContext, cfg: DownlinkConfig) -> None:
    """Attach one queued volume and one lossy drain to the tie's budget."""
    budget = ctx.link_budgets.get((cfg.station, cfg.parent))
    if budget is None:
        raise BuildError(
            f"downlink {cfg.name!r}: spacecraft {cfg.parent!r} has no tie to "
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
    ctx.add_scenario_recorder(f"{cfg.parent}.{cfg.name}", drain.downlinkOutMsg)


__all__ = ["build_downlinks"]
