#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Onboard data: ``[spacecraft.data]`` storage, instruments and transmitters."""

from __future__ import annotations

from typing import Literal

from pydantic import Field, model_validator

from bskforge.schema.base import PassthroughModel, ScenarioModel, duplicates

NAME_PATTERN = r"^[a-z][a-z0-9_]*$"


class Window(ScenarioModel):
    """A span of the run [s]."""

    start: float = Field(ge=0)
    stop: float

    @model_validator(mode="after")
    def _check(self) -> Window:
        if self.stop <= self.start:
            raise ValueError(
                f"a window stops after it starts, saw {self.start}-{self.stop}"
            )
        return self


class Switched(PassthroughModel):
    """A device that is on at the start or during ``windows`` only.

    Attributes:
        on: On from the start, when ``windows`` is empty.
        windows: Spans of the run the device is on; replaces ``on``.
        power_w: Electrical draw while on [W], a load on ``[spacecraft.power]``.
    """

    name: str = Field(pattern=NAME_PATTERN)
    on: bool = True
    windows: list[Window] = Field(default_factory=list)
    power_w: float | None = Field(None, gt=0, description="draw while on [W]")


class InstrumentConfig(Switched):
    """One instrument: ``[[spacecraft.data.instrument]]``.

    ``simple`` writes ``rate_bps`` under ``data_name`` while on. ``mapping``
    writes ``rate_bps`` for each ``[spacecraft.ground_mapping]`` point while
    it has access, each under ``<name>_<index>``; it has no off state.

    Attributes:
        data_name: Name of the data it writes, a partition when the storage
            has partitions; defaults to the instrument's name.
    """

    type: Literal["simple", "mapping"] = "simple"
    rate_bps: float = Field(gt=0, description="data rate [bit/s]")
    data_name: str | None = None


class TransmitterConfig(Switched):
    """One transmitter: ``[[spacecraft.data.transmitter]]``.

    Drains the storage at ``rate_bps`` in packets while on. With ``stations``
    it sends only while one of them has access (``spaceToGroundTransmitter``);
    without, it always sends (``simpleTransmitter``).

    Attributes:
        packet_bits: Packet size [bit].
        buffers: Partitions it reads, from the first.
    """

    rate_bps: float = Field(gt=0, description="data rate [bit/s]")
    packet_bits: float = Field(8.0, gt=0, description="packet size [bit]")
    buffers: int = Field(1, ge=1)
    stations: list[str] = Field(default_factory=list)


class DataSection(PassthroughModel):
    """Onboard data: ``[spacecraft.data]``.

    One storage unit takes every instrument's data and feeds every transmitter;
    ``partitions`` makes it a ``partitionedStorageUnit``, else a
    ``simpleStorageUnit``. Streams: ``<vehicle>.storage``, and
    ``<vehicle>.<device>`` for each instrument and transmitter.

    Attributes:
        capacity_bits: Storage capacity [bit].
        initial_bits: Data held at the start [bit].
        initial_name: Partition that holds ``initial_bits``, with partitions.
        partitions: Fixed partitions, in order.
    """

    capacity_bits: float = Field(gt=0, description="storage capacity [bit]")
    initial_bits: float = Field(0.0, ge=0, description="data held at t=0 [bit]")
    initial_name: str = "stored"
    partitions: list[str] = Field(default_factory=list)
    instrument: list[InstrumentConfig] = Field(default_factory=list)
    transmitter: list[TransmitterConfig] = Field(default_factory=list)

    @model_validator(mode="after")
    def _check(self) -> DataSection:
        for inst in self.instrument:
            if inst.type == "mapping" and (inst.windows or not inst.on):
                raise ValueError(
                    f"instrument {inst.name!r}: mappingInstrument has no off state, "
                    "so it takes no windows and no on = false"
                )
        names = [d.name for d in [*self.instrument, *self.transmitter]]
        repeated = duplicates(names)
        if repeated:
            raise ValueError(f"data device names repeat: {repeated}")
        if self.initial_bits > self.capacity_bits:
            raise ValueError(
                f"initial_bits {self.initial_bits:g} exceed capacity_bits "
                f"{self.capacity_bits:g}"
            )
        if self.partitions:
            repeated = duplicates(self.partitions)
            if repeated:
                raise ValueError(f"partitions repeat: {repeated}")
            for inst in self.instrument:
                if inst.type == "mapping":
                    raise ValueError(
                        f"instrument {inst.name!r}: a mapping instrument names its "
                        "data per point, which fixed partitions cannot hold"
                    )
                if (inst.data_name or inst.name) not in self.partitions:
                    raise ValueError(
                        f"instrument {inst.name!r} writes "
                        f"{inst.data_name or inst.name!r}, which is not one of "
                        f"the partitions {self.partitions}"
                    )
            if self.initial_bits > 0 and self.initial_name not in self.partitions:
                raise ValueError(
                    f"initial data goes in {self.initial_name!r}, which is not one "
                    f"of the partitions {self.partitions}"
                )
        return self
