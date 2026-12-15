#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""RF links: antennas, the Basilisk link budget, and station ties.

A LINK is a radio path between two ends, so it is declared where the ends
live: a crosslink between two craft at scenario level, a site-to-craft tie
on the craft that owns the antenna. A SITE is a place, so it is declared
once in ``[[ground_station]]`` and only ever named here - see
:mod:`bskforge.schema.ground`.
"""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import ConfigDict, Field, model_validator

from bskforge.schema.base import ScenarioModel, Vec3


class AntennaConfig(ScenarioModel):
    """One RF antenna end of a link (``simpleAntenna.SimpleAntenna``).

    Directivity is the only shape the beam has: the module derives the
    half-power beamwidth from it (``HPBW = sqrt(16 ln 2 / (D k))``, so
    20 dBi is a ~19 deg cone and 38 dBi a ~2.4 deg one). Duller gain is
    therefore the only way to a wider beam; there is no separate width
    knob to get out of alignment with it.

    There is no omni antenna in this model. ``simpleAntenna`` rejects
    directivity at or below 9 dB, which also puts the widest beam it can
    describe at roughly 68 deg - so a craft that is not aimed at its site
    is never trading a few dB, and that is the case ``pointing_loss``
    exists to leave out. This bound is declared here so a document is
    refused at load instead of throwing mid-build.

    Attributes:
        frequency: Center frequency [Hz].
        bandwidth: Receiver bandwidth [Hz].
        directivity_db: Antenna directivity ``D`` [dB].
        hpbw_ratio: Half-power-beamwidth azimuth/elevation ratio ``k``.
        tx_power: Transmit feed power [W].
        radial_efficiency: Radiation efficiency eta_r [-].
        noise_temperature_K: Equivalent system noise temperature [K].
        position_B: Antenna phase-centre position in the body frame [m].
        orientation_B: MRP of the antenna frame A relative to the
            equipment body frame the link is mounted in.
        ambient_temperature_K: Environment temperature [K]; the module's
            own thermal model is used when unset.
    """

    frequency: float = Field(8.4e9, gt=0, description="Center frequency [Hz]")
    bandwidth: float = Field(20e6, gt=0, description="Bandwidth [Hz]")
    directivity_db: float = Field(
        20.0, gt=9.0, description="Directivity [dB]; the module needs > 9"
    )
    hpbw_ratio: float = Field(1.0, gt=0, description="HPBW ratio k")
    tx_power: float = Field(100.0, ge=0, description="Transmit power [W]")
    radial_efficiency: float = Field(0.95, gt=0, le=1)
    noise_temperature_K: float = Field(290.0, gt=0, description="T_E [K]")
    position_B: Vec3 = [0.0, 0.0, 1.0]
    orientation_B: Vec3 = [0.0, 0.0, 0.0]
    ambient_temperature_K: float | None = Field(None, description="T_Ambient [K]")


class StationLinkConfig(ScenarioModel):
    """One ``[[spacecraft.link]]`` tie: this craft's end of a site link.

    A tie is not a place. The site - where it is, and the horizon it will
    not work below - is declared once in ``[[ground_station]]`` and named
    here; what a tie owns is the FADE: this craft's antenna, and the
    carrier-to-noise ratio its receiver needs. Two craft at one site
    therefore share one horizon and differ in margin, which is exactly
    what the modules model: one ``GroundLocation`` per site, one
    ``LinkBudget`` per antenna pair.

    Basilisk reports the ratio; nobody here compares it. ``min_cnr_db`` is
    carried so a consumer of the verdict can decide with it, the same way
    the site's ``min_elevation`` is carried for ``GroundLocation``.

    Attributes:
        station: The ``[[ground_station]]`` this craft talks to. Must also
            appear in this vehicle's ``ground_stations`` list.
        min_cnr_db: Electrical gate [dB], declared for a consumer to apply.
            Absent means nothing is declared, not that anything passes:
            geometry alone decides, as it did before links existed.
        antenna: The craft's end of this tie.
        pointing_loss: Ask ``LinkBudget`` for its Gaussian pointing-mismatch
            loss [dB] from the antenna boresights. Defaults OFF: with a
            body-mounted, unaimed antenna that term measured 3.4e4 dB on a
            zenith pass - a physically loud way to report a link the model
            says is aimed away - and a silently dead budget is worse than a
            declared omission. Turn it on when the attitude is pointed.
        atmos_att: Ask ``LinkBudget`` for ITU-R P.676 slant-path
            attenuation [dB]. Defaults OFF: the module reads oxygen and
            water-vapour lookup tables for it, and it re-charges the
            low-elevation fade the site's horizon already prices.
    """

    station: str = Field(description="[[ground_station]] name")
    min_cnr_db: float | None = Field(None, description="Electrical gate [dB]")
    antenna: AntennaConfig = Field(default_factory=AntennaConfig)
    pointing_loss: bool = False
    atmos_att: bool = False


class CrosslinkConfig(ScenarioModel):
    """Spacecraft-to-spacecraft RF link: ``type = "crosslink"``."""

    type: Literal["crosslink"] = "crosslink"
    name: str
    transmitter: str = Field(description="Transmitting spacecraft name")
    receiver: str = Field(description="Receiving spacecraft name")
    tx_antenna: AntennaConfig = Field(default_factory=AntennaConfig)
    rx_antenna: AntennaConfig = Field(default_factory=AntennaConfig)


class RemovedDownlinkConfig(ScenarioModel):
    """``type = "downlink"`` is gone; this model exists to say so precisely.

    A downlink used to describe its ground station inline, which let one
    site be written twice with two horizons and no complaint. A site is a
    place, so it is declared once in ``[[ground_station]]``, and the tie to
    it belongs to the craft whose antenna makes the fade. This tombstone
    catches the old shape and names the new one; it is deleted once nobody
    writes the old form.
    """

    model_config = ConfigDict(extra="allow")

    type: Literal["downlink"]
    name: str | None = None
    transmitter: str | None = None

    @model_validator(mode="after")
    def _gone(self) -> RemovedDownlinkConfig:
        """Refuse the old downlink shape, naming the vehicle to edit."""
        where = (
            f' under ``[[spacecraft]]`` name = "{self.transmitter}"'
            if self.transmitter
            else " on the transmitting craft"
        )
        raise ValueError(
            f"comm link {self.name!r}: a downlink is no longer a "
            "scenario-level link with an inline site. Declare the site once "
            "in [[ground_station]] (with ``[ground_station.antenna]`` for its "
            f"RF end) and put the tie on the craft{where}: "
            "``[[spacecraft.link]]`` with ``station``, ``min_cnr_db`` and "
            "``[spacecraft.link.antenna]``"
        )


CommLinkConfig = Annotated[
    CrosslinkConfig | RemovedDownlinkConfig,
    Field(discriminator="type"),
]


# --- Module naming: derived names must survive the module's own buffer -----
#
# Basilisk enforces this in fixed C: antenna names ride the message payloads
# as char[20] arrays (simpleAntenna's setAntennaName refuses length >= 20 -
# exactly the null-terminator arithmetic: 19 characters plus the \0). A name
# too long is not cosmetic in C, it is a buffer overrun, so the module's
# refusal is the physics-adjacent law and the scenarios must obey it. But
# bskforge DERIVES antenna names from scenario identifiers - station,
# vehicle, link - so the bound is really a law on the scenario's names, and
# it belongs at load time, refusing by field name, not a derived string
# meeting a module guard mid-build (v0.11.0 lost a live yard exactly that
# way: a site named bench_gate derived a 21-character name and the world
# died at init). The tags are formatted here, once, so the law below and
# the build can never disagree about what a derived name looks like: the
# law checks the very strings the builder will build.

ANTENNA_NAME_LIMIT = 20  # [-] SimpleAntenna refuses names of this length


def site_antenna_tag(station: str) -> str:
    """The site's one RF end, shared by every craft that ties to it."""
    return f"gs_{station}_ant"


def craft_antenna_tag(vehicle: str, station: str) -> str:
    """The craft's end of a tie; the site names the pair when one craft ties twice."""
    return f"{vehicle}_{station}_tx"


def crosslink_tag(link: str, end: str) -> str:
    """One crosslink antenna end (``end`` is "tx" or "rx")."""
    return f"{link}_{end}"
