#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Data downlinks: ``[[downlinks]]``.

Each entry models a finite data volume sent over a ``[[spacecraft.link]]``,
with Basilisk converting link quality into packet loss. The requested rate is
held at zero while the vehicle is below the station's minimum elevation.
"""

from __future__ import annotations

from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import ScenarioModel


class DownlinkConfig(ScenarioModel):
    """One data downlink from a vehicle: ``[[downlinks]]``.

    Attributes:
        name: Link name; the recorded stream is ``{parent}.{name}``.
        parent: Transmitting vehicle (a ``[[spacecraft]]`` name).
        station: Receiving station; the vehicle needs a matching
            ``[[spacecraft.link]]``.
        remove_on: Drop a packet from storage once ``"attempted"`` or only
            once ``"delivered"``.
        rng_seed: Packet-loss RNG seed.
    """

    name: str
    parent: str
    station: str
    bits_available: float = Field(gt=0, description="queued data at t=0 [bits]")
    bit_rate_request: float = Field(gt=0, description="bitRateRequest [bit/s]")
    packet_size_bits: float = Field(256.0, gt=0, description="packetSizeBits [bit]")
    max_retransmissions: int = Field(10, ge=1, description="attempts per packet")
    remove_on: Literal["attempted", "delivered"] = "attempted"
    rng_seed: int | None = None

    @model_validator(mode="after")
    def _packet_fits_the_queue(self) -> DownlinkConfig:
        """Reject a packet larger than the queued volume; it would never be sent."""
        if self.packet_size_bits > self.bits_available:
            raise ValueError(
                f"downlink {self.name!r}: packet_size_bits "
                f"{self.packet_size_bits:g} exceeds bits_available "
                f"{self.bits_available:g}; a partial packet is never sent"
            )
        return self


__all__ = ["DownlinkConfig"]
