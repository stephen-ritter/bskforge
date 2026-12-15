#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Downlinks move bytes: what a path delivers, drops, and leaves behind.

A contact is not a pipe. The queue is finite, the path has a carrier-to-noise
ratio, and the bits that arrive are a result rather than an assumption.
"""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner


def document(
    downlinks: list[dict] | None = None, *, site_directivity_db: float = 40.0
) -> dict:
    """One craft tied to one site, optionally carrying one downlink row."""
    site = {
        "name": "mesa",
        "lat": 0.0,
        "long": -105.0,
        "elevation": 1655.0,
        "min_elevation": 5.0,
        "antenna": {"directivity_db": site_directivity_db, "tx_power": 20.0},
    }
    craft = {
        "name": "a",
        "orbit": {
            "type": "elements",
            "elements": {"a": 7000e3, "e": 0.0, "i": 0.0, "raan": 0.0},
        },
        "ground_stations": ["mesa"],
        "link": [{"station": "mesa", "antenna": {"directivity_db": 10.0}}],
    }
    config = {
        "simulation": {"name": "downlink-test", "duration": 300.0},
        "ground_station": [site],
        "spacecraft": [craft],
    }
    if downlinks:
        config["downlinks"] = downlinks
    return config


def ledger(downlinks: list[dict] | None = None, **knobs) -> pd.DataFrame:
    """Fly a document and return the downlink ledger frame."""
    config = validate_scenario(document(downlinks, **knobs))
    return ScenarioRunner(config).run(duration=300.0).frames["a.science"]


def row(frame: pd.DataFrame, column: str) -> np.ndarray:
    """Return one ledger column as an array."""
    return frame[column].to_numpy()


class TestAbsenceLaw:
    def test_no_downlinks_builds_no_downlink_module(self):
        plain = ScenarioRunner(validate_scenario(document())).build()
        loaded = ScenarioRunner(
            validate_scenario(
                document(
                    [
                        {
                            "name": "science",
                            "parent": "a",
                            "station": "mesa",
                            "bits_available": 5.0e6,
                            "bit_rate_request": 2.0e6,
                        }
                    ]
                )
            )
        ).build()
        added = set(loaded.context.modules_by_tag) - set(plain.context.modules_by_tag)
        assert added == {"a_science", "a_science_queue"}


class TestLaws:
    def test_a_downlink_to_a_site_with_no_tie_is_refused(self):
        with pytest.raises(ConfigError, match="ties to no site"):
            validate_scenario(
                document(
                    [
                        {
                            "name": "science",
                            "parent": "a",
                            "station": "nowhere",
                            "bits_available": 1.0e6,
                            "bit_rate_request": 1.0e6,
                        }
                    ]
                )
            )

    def test_a_downlink_on_an_unknown_vehicle_is_refused(self):
        with pytest.raises(ConfigError, match="not a \\[\\[spacecraft\\]\\] name"):
            validate_scenario(
                document(
                    [
                        {
                            "name": "science",
                            "parent": "ghost",
                            "station": "mesa",
                            "bits_available": 1.0e6,
                            "bit_rate_request": 1.0e6,
                        }
                    ]
                )
            )

    def test_an_empty_queue_is_refused(self):
        with pytest.raises(ConfigError):
            validate_scenario(
                document(
                    [
                        {
                            "name": "science",
                            "parent": "a",
                            "station": "mesa",
                            "bits_available": 0.0,
                            "bit_rate_request": 1.0e6,
                        }
                    ]
                )
            )

    def test_a_packet_larger_than_the_queue_is_refused(self):
        with pytest.raises(ConfigError, match="a partial packet is never sent"):
            validate_scenario(
                document(
                    [
                        {
                            "name": "science",
                            "parent": "a",
                            "station": "mesa",
                            "bits_available": 1.0e4,
                            "bit_rate_request": 1.0e6,
                            "packet_size_bits": 2.0e4,
                        }
                    ]
                )
            )


class TestByteLedger:
    def bytes_of(self, *, site_directivity_db: float = 40.0, **fields) -> pd.DataFrame:
        row = {
            "name": "science",
            "parent": "a",
            "station": "mesa",
            "bits_available": 5.0e6,
            "bit_rate_request": 2.0e6,
            "rng_seed": 4242,
        }
        row.update(fields)
        return ledger([row], site_directivity_db=site_directivity_db)

    def test_nothing_moves_before_the_path_is_up(self):
        frame = self.bytes_of()
        active = row(frame, "linkActive")
        delivered = row(frame, "cumulativeDeliveredBits")
        assert delivered[0] == pytest.approx(0.0)
        if not active.any():
            assert delivered.max() == pytest.approx(0.0)
        else:
            first = int(np.argmax(active))
            assert delivered[first] <= delivered[-1]

    def test_bytes_arrive_during_contact_and_the_queue_finite(self):
        frame = self.bytes_of()
        delivered = row(frame, "cumulativeDeliveredBits")
        attempted = row(frame, "cumulativeAttemptedBits")
        removed = row(frame, "cumulativeRemovedBits")
        assert delivered.max() > 0.0, "the path never delivered a bit"
        assert np.all(delivered <= attempted + 1e-6)
        assert np.all(np.diff(delivered) >= -1e-6)
        # The queue is finite: nothing leaves it that was not put in.
        assert removed.max() <= 5.0e6 + 1e-6
        assert delivered.max() <= 5.0e6 + 1e-6

    def test_a_small_queue_empties_and_says_so(self):
        frame = self.bytes_of(bits_available=1.0e4)
        delivered = row(frame, "cumulativeDeliveredBits")
        remaining = row(frame, "estimatedRemainingDataBits")
        assert delivered.max() <= 1.0e4 + 1e-6
        assert delivered.max() > 0.0
        assert remaining[-1] == pytest.approx(0.0, abs=1.0)

    def test_one_seed_delivers_the_same_bits_twice(self):
        first = row(self.bytes_of(), "cumulativeDeliveredBits")
        again = row(self.bytes_of(), "cumulativeDeliveredBits")
        assert first == pytest.approx(again, abs=1e-9)

    def test_a_weak_path_drops_bits_a_strong_one_does_not(self):
        weak = row(self.bytes_of(site_directivity_db=12.0), "cumulativeDroppedBits")
        strong = row(self.bytes_of(), "cumulativeDroppedBits")
        assert weak.max() > strong.max()


class TestRetriesAndRemoval:
    """What a path that cannot carry the request does to the queued bits."""

    def hopeless(self, *, remove_on: str = "attempted", **fields) -> pd.DataFrame:
        """A 2 Mb/s request the site antenna cannot support at all."""
        row = {
            "name": "science",
            "parent": "a",
            "station": "mesa",
            "bits_available": 5.0e6,
            "bit_rate_request": 2.0e6,
            "rng_seed": 4242,
            "remove_on": remove_on,
        }
        row.update(fields)
        return ledger([row], site_directivity_db=20.0)

    def test_the_retry_limit_bounds_attempts_per_packet(self):
        for limit in (1, 2, 10):
            frame = self.hopeless(max_retransmissions=limit)
            attempted = row(frame, "cumulativeAttemptedBits").max()
            assert attempted == pytest.approx(limit * 5.0e6, rel=1e-6)

    def test_a_hopeless_path_loses_the_queue_under_the_default_policy(self):
        frame = self.hopeless()
        assert row(frame, "cumulativeDeliveredBits").max() == pytest.approx(0.0)
        # Attempted is enough: the bits are gone even though none landed.
        assert row(frame, "cumulativeRemovedBits").max() == pytest.approx(5.0e6)

    def test_a_failed_packet_stays_onboard_when_asked(self):
        frame = self.hopeless(remove_on="delivered")
        assert row(frame, "cumulativeDeliveredBits").max() == pytest.approx(0.0)
        assert row(frame, "cumulativeRemovedBits").max() == pytest.approx(0.0)

    def test_dropped_bits_count_attempts_not_data(self):
        frame = self.hopeless(remove_on="delivered")
        dropped = row(frame, "cumulativeDroppedBits").max()
        assert dropped > 5.0e6, "a retained packet is given up on again each pass"
