#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""RF links: antennas, the Basilisk link budget, and ground-station links.

Crosslinks are declared at scenario level; ground-station links are declared
on the spacecraft and name a ``[[ground_station]]`` entry.
"""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import ConfigDict, Field, model_validator

from bskforge.schema.base import ScenarioModel, Vec3


class AntennaConfig(ScenarioModel):
    """One RF antenna end of a link (``simpleAntenna.SimpleAntenna``).

    The half-power beamwidth is derived from directivity
    (``HPBW = sqrt(16 ln 2 / (D k))``); ``simpleAntenna`` requires D > 9 dB.

    Attributes:
        radial_efficiency: Radiation efficiency eta_r [-].
        position_B: Antenna phase-centre position in the body frame [m].
        orientation_B: MRP of the antenna frame A relative to the body frame.
        ambient_temperature_K: Environment temperature; the module's own
            thermal model is used when unset.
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


class RateStep(ScenarioModel):
    """A downlink data rate, in force while the margin is at least ``min_margin_db``."""

    min_margin_db: float = Field(description="Lowest CNR margin over min_cnr_db [dB]")
    bit_rate: float = Field(gt=0, description="Downlink data rate [bit/s]")


class StationLinkConfig(ScenarioModel):
    """One ``[[spacecraft.link]]``: this spacecraft's link to a ground station.

    One ``LinkBudget`` is built per link; stations are shared.

    Attributes:
        station: Must also appear in this vehicle's ``ground_stations`` list.
        min_cnr_db: Minimum carrier-to-noise ratio, reported for consumers;
            bskforge does not apply it.
        rate_steps: Downlink data rates by margin over ``min_cnr_db``, reported
            for consumers; bskforge does not apply them.
        antenna: This spacecraft's antenna for the link.
        pointing_loss: Include ``LinkBudget``'s pointing-mismatch loss [dB]; off by
            default because an unpointed body-mounted antenna yields huge losses.
        atmos_att: Include ITU-R P.676 slant-path attenuation [dB].
    """

    station: str = Field(description="[[ground_station]] name")
    min_cnr_db: float | None = Field(
        None, description="Minimum carrier-to-noise ratio [dB]"
    )
    rate_steps: list[RateStep] = Field(default_factory=list)
    antenna: AntennaConfig = Field(default_factory=AntennaConfig)
    pointing_loss: bool = False
    atmos_att: bool = False

    @model_validator(mode="after")
    def _steps_need_a_floor(self) -> StationLinkConfig:
        """Refuse rate steps without ``min_cnr_db`` or with a repeated margin."""
        if not self.rate_steps:
            return self
        if self.min_cnr_db is None:
            raise ValueError(
                f"link to {self.station!r}: rate_steps are margins over min_cnr_db, "
                "which is not set"
            )
        margins = [step.min_margin_db for step in self.rate_steps]
        if len(set(margins)) != len(margins):
            raise ValueError(
                f"link to {self.station!r}: rate_steps repeat a min_margin_db"
            )
        return self


class CrosslinkConfig(ScenarioModel):
    """Spacecraft-to-spacecraft RF link: ``type = "crosslink"``."""

    type: Literal["crosslink"] = "crosslink"
    name: str
    transmitter: str = Field(description="Transmitting spacecraft name")
    receiver: str = Field(description="Receiving spacecraft name")
    tx_antenna: AntennaConfig = Field(default_factory=AntennaConfig)
    rx_antenna: AntennaConfig = Field(default_factory=AntennaConfig)


class RemovedDownlinkConfig(ScenarioModel):
    """Rejects ``type = "downlink"`` with a message naming the replacement.

    Ground stations are declared in ``[[ground_station]]`` and linked through
    ``[[spacecraft.link]]``.
    """

    model_config = ConfigDict(extra="allow")

    type: Literal["downlink"]
    name: str | None = None
    transmitter: str | None = None

    @model_validator(mode="after")
    def _reject(self) -> RemovedDownlinkConfig:
        """Reject the inline downlink form, naming the vehicle to edit."""
        where = (
            f' under ``[[spacecraft]]`` name = "{self.transmitter}"'
            if self.transmitter
            else " on the transmitting spacecraft"
        )
        raise ValueError(
            f'comm link {self.name!r}: type = "downlink" is not supported. '
            "Declare the station in [[ground_station]] (with "
            "[ground_station.antenna]) and add a [[spacecraft.link]] with "
            f"station, min_cnr_db and [spacecraft.link.antenna]{where}"
        )


CommLinkConfig = Annotated[
    CrosslinkConfig | RemovedDownlinkConfig,
    Field(discriminator="type"),
]


# --- Antenna names ---------------------------------------------------------
#
# Antenna names travel in char[20] message fields, so SimpleAntenna rejects
# names of 20 characters or more. Names are derived from scenario identifiers;
# the builder and the load-time length check both use these helpers.

ANTENNA_NAME_LIMIT = 20  # [-] SimpleAntenna refuses names of this length


def site_antenna_tag(station: str) -> str:
    """Return the ground-station antenna name, shared by every linked spacecraft."""
    return f"gs_{station}_ant"


def vehicle_antenna_tag(vehicle: str, station: str) -> str:
    """Return the spacecraft antenna name for its link to ``station``."""
    return f"{vehicle}_{station}_tx"


def crosslink_tag(link: str, end: str) -> str:
    """Return a crosslink antenna name (``end`` is "tx" or "rx")."""
    return f"{link}_{end}"
