#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Downlink as finite bytes: ``[[downlinks]]``.

A contact is not a pipe. A radio path with a given carrier-to-noise ratio
attempts a certain number of bits, delivers fewer, drops some, and the data
queued on the vehicle runs out as it goes. This section declares one such
path: a queued volume, a requested rate, and the station tie that carries
it, so a scenario can say how much reached the ground instead of assuming
everything did.

The physics is Basilisk's: link quality becomes bit error rate, bit error
rate becomes packet error rate, and a retry limit decides what is attempted
versus delivered. The declared seed matters here for the same reason it
matters on an instrument: packet loss is drawn at random, and two links
sharing a seed lose packets in step.

The site's horizon rules the path. Basilisk's link budget prices the distance
between two antennas and not the planet between them, so the builder holds the
requested rate at zero while the site's own verdict says the vehicle is below
its elevation floor.

Omitted means no module: a scenario that never speaks of bits keeps the
graph and the digests it had before downlinks existed.
"""

from __future__ import annotations

from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import ScenarioModel


class DownlinkConfig(ScenarioModel):
    """One data path leaving a vehicle: ``[[downlinks]]``.

    Attributes:
        name: Link name; the ledger stream is ``{parent}.{name}``.
        parent: Transmitting vehicle (a ``[[spacecraft]]`` name).
        station: Receiving site, which the vehicle must also tie to with
            ``[[spacecraft.link]]`` -- the tie is the radio path, this row
            is the traffic on it.
        bits_available: Data queued on the vehicle at t=0 [bits].
        bit_rate_request: Rate the link is asked to carry [bit/s]. A path
            that cannot support it delivers less and drops the rest.
        packet_size_bits: Packet size [bits]. Link quality is applied
            packet by packet, so this sets the granularity of loss.
        max_retransmissions: Attempts per packet before it is given up on.
        remove_on: Whether a packet leaves storage after being attempted
            (``"attempted"``, a radio that clears its buffer to make room)
            or only once it lands (``"delivered"``, a radio that keeps a
            failed packet for the next contact).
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
        """Refuse a packet that can never leave the vehicle.

        A partial packet is not transmitted, so a packet larger than the
        queued volume is a link that reports itself active and delivers
        nothing.
        """
        if self.packet_size_bits > self.bits_available:
            raise ValueError(
                f"downlink {self.name!r}: packet_size_bits "
                f"{self.packet_size_bits:g} exceeds bits_available "
                f"{self.bits_available:g}; a partial packet is never sent"
            )
        return self


__all__ = ["DownlinkConfig"]
