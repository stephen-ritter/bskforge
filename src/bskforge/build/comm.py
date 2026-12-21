#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Comm build phases: RF antennas and link budgets.

``[[comm_links]]`` connects two spacecraft; ``[[spacecraft.link]]`` connects a
spacecraft to a ``[[ground_station]]`` site and must run after the station
phase. The spacecraft antenna is antenna 1 (TX) and the site antenna 2 (RX), so
``getCNR2()`` is the downlink CNR and ``getCNR1()`` reads 0.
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
    crosslink_tag,
    site_antenna_tag,
    vehicle_antenna_tag,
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
            continue  # removed "downlink" type; rejected at load
        tx = _make_antenna(ctx, crosslink_tag(link.name, "tx"), link.tx_antenna, "tx")
        _mount_on_vehicle(ctx, tx, link.transmitter)
        rx = _make_antenna(ctx, crosslink_tag(link.name, "rx"), link.rx_antenna, "rx")
        _mount_on_vehicle(ctx, rx, link.receiver)
        # Crosslinks use the module's default loss switches.
        _make_budget(ctx, link.name, tx, rx, pointing_loss=True, atmos_att=False)


def build_station_links(ctx: SimContext) -> None:
    """Build every ``[[spacecraft.link]]`` against its ground station's location.

    Raises:
        BuildError: A link names a station that was not built or has no antenna.
    """
    sites: dict[str, Any] = {}
    for vehicle, bundle in ctx.bundles.items():
        for link in bundle.config.link:
            module = ctx.ground_station_mods.get(link.station)
            if module is None:
                raise BuildError(
                    f"spacecraft {vehicle!r}: link to {link.station!r} found no "
                    "GroundLocation; ground stations must be built before "
                    "station links"
                )
            entry = _registry_entry(ctx, link.station)
            if entry.antenna is None:
                raise BuildError(
                    f"ground station {link.station!r}: a station link needs its "
                    "antenna; declare [ground_station.antenna]"
                )
            site_antenna = sites.get(link.station)
            if site_antenna is None:
                # One antenna per site, shared by every linked spacecraft.
                site_antenna = _make_antenna(
                    ctx, site_antenna_tag(link.station), entry.antenna, "rx"
                )
                site_antenna.groundStateInMsg.subscribeTo(
                    module.currentGroundStateOutMsg
                )
                ctx.add_scenario_recorder(
                    f"gs_{link.station}.antenna", site_antenna.antennaOutMsg
                )
                sites[link.station] = site_antenna
            vehicle_antenna = _make_antenna(
                ctx, vehicle_antenna_tag(vehicle, link.station), link.antenna, "tx"
            )
            _mount_on_vehicle(ctx, vehicle_antenna, vehicle)
            tag = f"{vehicle}_{link.station}"
            ctx.link_budgets[(link.station, vehicle)] = _make_budget(
                ctx,
                tag,
                vehicle_antenna,
                site_antenna,
                pointing_loss=link.pointing_loss,
                atmos_att=link.atmos_att,
            )


def _registry_entry(ctx: SimContext, name: str) -> GroundStationEntry:
    """Return the ``[[ground_station]]`` entry named ``name``."""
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
    sun = ctx.placed_sun_msg()
    if sun is not None:
        # Without the Sun, Basilisk takes a uniform space background for sky noise.
        ant.sunInMsg.subscribeTo(sun)
    ctx.add_dyn(ant)
    ctx.register_tag(ant.ModelTag, ant)
    return ant


def _mount_on_vehicle(ctx: SimContext, antenna: Any, sc_name: str) -> None:
    """Feed the antenna from the spacecraft hub state message."""
    antenna.scStateInMsg.subscribeTo(ctx.bundles[sc_name].sc.scStateOutMsg)
    ctx.bundles[sc_name].antennas.append(antenna)
