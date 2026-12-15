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

The site's horizon rules the traffic. ``LinkBudget`` prices the distance between
two antennas and knows nothing of the planet between them, so the builder holds
the drain's ``bitRateRequest`` at zero while the site's ``GroundLocation``
verdict says the vehicle is below the horizon. Zero is the module's own idle -
it reports ``linkActive = 0`` and removes nothing - so gating needs no extra
module, and the budget keeps reporting the path it was given.
"""

from __future__ import annotations

from typing import Any

from Basilisk.simulation import downlinkHandling, simpleStorageUnit
from Basilisk.utilities import macros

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
    _horizon_gate(ctx, cfg, drain)
    ctx.add_scenario_recorder(f"{cfg.parent}.{cfg.name}", drain.downlinkOutMsg)


def _horizon_gate(
    ctx: SimContext,
    cfg: DownlinkConfig,
    drain: downlinkHandling.DownlinkHandling,
) -> None:
    """Hold the drain idle while the declared site cannot see the declaring vehicle.

    The gate watches the ``GroundLocation`` access verdict for this pair and mirrors it
    onto the module's ``bitRateRequest``: the declared rate while the site is up, zero
    while it is not. It is watched rather than wired because ``DownlinkHandling`` reads
    only a link budget, and a link budget has no horizon; a Basilisk event is the one
    supported way to read one module's state and set another's between steps.
    """
    access = ctx.ground_access_msgs.get((cfg.station, cfg.parent))
    if access is None:
        raise BuildError(
            f"downlink {cfg.name!r}: site {cfg.station!r} publishes no access "
            f"verdict for {cfg.parent!r}; the ground phase builds verdicts "
            "before ties are wired"
        )
    name = f"{cfg.parent}_{cfg.name}_horizon"
    declared = float(cfg.bit_rate_request)
    read_access = access.addSubscriber()
    open_now = False

    def verdict_changed(_sim: Any) -> bool:
        """True while the drain's state disagrees with the site's verdict."""
        return bool(read_access().hasAccess) != open_now

    def match_verdict(_sim: Any) -> None:
        """Put the drain's rate in agreement with the verdict, and keep watching."""
        nonlocal open_now
        open_now = bool(read_access().hasAccess)
        drain.setBitRateRequest(declared if open_now else 0.0)
        ctx.sim.setEventActivity(name, True)

    drain.setBitRateRequest(0.0)
    ctx.sim.createNewEvent(
        name,
        macros.sec2nano(float(ctx.config.simulation.dt.dynamics)),
        eventActive=True,
        conditionFunction=verdict_changed,
        actionFunction=match_verdict,
        exactRateMatch=False,
    )


__all__ = ["build_downlinks"]
