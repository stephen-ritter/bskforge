#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Comm build phases: RF antennas, link budgets, and ties to a site.

Two surfaces, one module, because both end in the same Basilisk pair:
``[[comm_links]]`` radios two craft to each other, ``[[spacecraft.link]]``
radios a craft to a site the ``[[ground_station]]`` registry already
placed. The site phase therefore runs FIRST: a tie budgets against the
``GroundLocation`` the registry built, never a second module at the same
coordinates. One place, one horizon, one phase centre - the graph says out
loud what the document says on paper.

Direction is worth naming once, because a consumer has to pick: the craft's
antenna enters the budget as antenna 1 (state TX) and the site's as
antenna 2 (state RX), so ``getCNR2()`` is the downlink ratio as the site
receives it while ``getCNR1()`` stays 0 - the module's sentinel for "this
end is not a receiver", not a measurement of a quiet link.
"""

from __future__ import annotations

from typing import Any

from Basilisk.architecture import messaging
from Basilisk.simulation import linkBudget, simpleAntenna

from bskforge.build.context import SimContext
from bskforge.errors import BuildError
from bskforge.schema.comm import (
    AntennaConfig,
    CrosslinkConfig,
    craft_antenna_tag,
    crosslink_tag,
    site_antenna_tag,
)
from bskforge.schema.ground import GroundStationEntry

_ANTENNA_STATE = {
    "tx": simpleAntenna.ANTENNA_TX,
    "rx": simpleAntenna.ANTENNA_RX,
}


def build_comm_links(ctx: SimContext) -> None:
    """Build every ``[[comm_links]]`` crosslink and record its link budget."""
    for link in ctx.config.comm_links:
        if not isinstance(link, CrosslinkConfig):
            continue  # the "downlink" tombstone refuses to load; nothing to build
        tx = _make_antenna(ctx, crosslink_tag(link.name, "tx"), link.tx_antenna, "tx")
        _mount_on_vehicle(ctx, tx, link.transmitter)
        rx = _make_antenna(ctx, crosslink_tag(link.name, "rx"), link.rx_antenna, "rx")
        _mount_on_vehicle(ctx, rx, link.receiver)
        # Crosslinks keep the module's own defaults: they have no schema
        # surface for the loss switches yet, and inventing one for a link
        # nobody has complained about is how defaults get decided twice.
        _make_budget(ctx, link.name, tx, rx, pointing_loss=True, atmos_att=False)


def build_station_links(ctx: SimContext) -> None:
    """Build every ``[[spacecraft.link]]`` tie against its declared site.

    Runs after the ground-station phase, because a tie budgets against the
    site's own ``GroundLocation``. Declares NOTHING when no vehicle ties:
    no antenna, no budget, no recorder, so a scenario that never speaks of
    RF keeps the graph - and the trajectory digests - it had before ties
    existed.

    Args:
        ctx: Build context, with the registry's stations already built.

    Raises:
        BuildError: A tie names a site the station phase did not build, or
            a site with no RF end (normally refused at load).
    """
    sites: dict[str, Any] = {}
    for vehicle, bundle in ctx.bundles.items():
        for tie in bundle.config.link:
            module = ctx.ground_station_mods.get(tie.station)
            if module is None:
                raise BuildError(
                    f"spacecraft {vehicle!r}: tie to {tie.station!r} found no "
                    "GroundLocation; the station phase builds sites before "
                    "ties are wired"
                )
            entry = _registry_entry(ctx, tie.station)
            if entry.antenna is None:
                raise BuildError(
                    f"ground station {tie.station!r}: a tie needs its RF end; "
                    "declare [ground_station.antenna]"
                )
            site_antenna = sites.get(tie.station)
            if site_antenna is None:
                # One RF end per site, shared by every craft that ties to it:
                # the site has one antenna whatever the traffic does.
                site_antenna = _make_antenna(
                    ctx, site_antenna_tag(tie.station), entry.antenna, "rx"
                )
                site_antenna.groundStateInMsg.subscribeTo(
                    module.currentGroundStateOutMsg
                )
                ctx.add_scenario_recorder(
                    f"gs_{tie.station}.antenna", site_antenna.antennaOutMsg
                )
                sites[tie.station] = site_antenna
            craft_antenna = _make_antenna(
                ctx, craft_antenna_tag(vehicle, tie.station), tie.antenna, "tx"
            )
            _mount_on_vehicle(ctx, craft_antenna, vehicle)
            tag = f"{vehicle}_{tie.station}"
            ctx.link_budgets[(tie.station, vehicle)] = _make_budget(
                ctx,
                tag,
                craft_antenna,
                site_antenna,
                pointing_loss=tie.pointing_loss,
                atmos_att=tie.atmos_att,
            )


def _registry_entry(ctx: SimContext, name: str) -> GroundStationEntry:
    """Return the registry row for ``name`` (validation already proved it)."""
    for entry in ctx.config.ground_station:
        if entry.name == name:
            return entry
    raise BuildError(f"ground station {name!r} is not a [[ground_station]] row")


def _make_budget(
    ctx: SimContext,
    tag: str,
    transmit: Any,
    receive: Any,
    *,
    pointing_loss: bool,
    atmos_att: bool,
) -> Any:
    """Wire one ``LinkBudget`` between two antennas and record it."""
    budget = linkBudget.LinkBudget()
    budget.ModelTag = f"{tag}_linkBudget"
    budget.pointingLoss = pointing_loss
    budget.atmosAtt = atmos_att
    budget.antennaInPayload_1.subscribeTo(transmit.antennaOutMsg)
    budget.antennaInPayload_2.subscribeTo(receive.antennaOutMsg)
    ctx.add_dyn(budget)
    ctx.register_tag(budget.ModelTag, budget)
    ctx.add_scenario_recorder(f"{tag}.link", budget.linkBudgetOutPayload)
    return budget


def _make_antenna(
    ctx: SimContext,
    tag: str,
    cfg: AntennaConfig,
    state: str,
) -> Any:
    """Create one ``SimpleAntenna`` with its static state message."""
    ant = simpleAntenna.SimpleAntenna()
    ant.ModelTag = tag
    ant.setAntennaName(tag)
    ant.setAntennaFrequency(cfg.frequency)
    ant.setAntennaBandwidth(cfg.bandwidth)
    ant.setAntennaDirectivity_dB(cfg.directivity_db)
    ant.setAntennaHpbwRatio(cfg.hpbw_ratio)
    ant.setAntennaP_Tx(cfg.tx_power)
    ant.setAntennaRadEfficiency(cfg.radial_efficiency)
    ant.setAntennaEquivalentNoiseTemp(cfg.noise_temperature_K)
    ant.setAntennaP_Rx(0.0)
    ant.setAntennaPositionBodyFrame(list(cfg.position_B))
    ant.setAntennaOrientationBodyFrame(list(cfg.orientation_B))
    if cfg.ambient_temperature_K is not None:
        ant.setAntennaEnvironmentTemperature(cfg.ambient_temperature_K)
    state_payload = messaging.AntennaStateMsgPayload()
    state_payload.antennaState = _ANTENNA_STATE[state]
    state_msg = messaging.AntennaStateMsg().write(state_payload)
    ant.antennaSetStateInMsg.subscribeTo(state_msg)
    ant.sunInMsg.subscribeTo(ctx.ensure_sun_msg())
    ctx.add_dyn(ant)
    ctx.register_tag(ant.ModelTag, ant)
    return ant


def _mount_on_vehicle(ctx: SimContext, antenna: Any, sc_name: str) -> None:
    """Feed the antenna from the spacecraft hub state message."""
    antenna.scStateInMsg.subscribeTo(ctx.bundles[sc_name].sc.scStateOutMsg)
