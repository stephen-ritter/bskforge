#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Downlinks move bytes: what a path delivers, drops, and leaves behind.

A contact is not a pipe. The queue is finite, the path has a carrier-to-noise
ratio, and the bits that arrive are a result rather than an assumption. A
contact is a horizon first: the drain asks for capacity only while the site's
own verdict says it can see the vehicle, because a link budget prices distance
and not the planet standing in the way.
"""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner, ScenarioRunResult
from bskforge.stepping import step_processes


def document(
    downlinks: list[dict] | None = None,
    *,
    site_directivity_db: float = 40.0,
    site_long: float = 30.0,
) -> dict:
    """One craft tied to one site, optionally carrying one downlink row.

    ``site_long`` decides whether the site sees the orbit: 30 deg east of the
    initial sub-point rises about three minutes into a five-minute run, and a
    site past about 45 deg never rises at all.
    """
    site = {
        "name": "mesa",
        "lat": 0.0,
        "long": site_long,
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


def flight(downlinks: list[dict] | None = None, **knobs) -> ScenarioRunResult:
    """Fly a document and return every frame it recorded."""
    config = validate_scenario(document(downlinks, **knobs))
    return ScenarioRunner(config).run(duration=300.0)


def ledger(downlinks: list[dict] | None = None, **knobs) -> pd.DataFrame:
    """Fly a document and return the downlink ledger frame."""
    return flight(downlinks, **knobs).frames["a.science"]


def queued_science(**fields) -> dict:
    """One queued volume asking for less than the path can carry."""
    row = {
        "name": "science",
        "parent": "a",
        "station": "mesa",
        "bits_available": 5.0e6,
        "bit_rate_request": 2.0e6,
        "rng_seed": 4242,
    }
    row.update(fields)
    return row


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


class TestHorizonGate:
    """A site below its own horizon takes nothing, whatever the budget claims."""

    def test_a_site_that_never_rises_delivers_nothing(self):
        frame = ledger([queued_science()], site_long=75.0)
        assert row(frame, "linkActive").max() == 0.0
        assert row(frame, "cumulativeAttemptedBits").max() == pytest.approx(0.0)
        assert row(frame, "cumulativeDeliveredBits").max() == pytest.approx(0.0)
        assert row(frame, "availableDataBits")[-1] == pytest.approx(5.0e6), (
            "a site that never saw the vehicle drained the queue"
        )

    def test_the_gate_holds_the_drain_and_not_the_budget(self):
        frame = ledger([queued_science()], site_long=75.0)
        assert row(frame, "cnr").max() > 0.0, "the budget was muted, not the drain"
        assert row(frame, "linkActive").max() == 0.0

    def test_bytes_wait_for_the_site_to_rise(self):
        frames = flight([queued_science()], site_long=30.0).frames
        up = frames["gs_mesa.a.access"]["hasAccess"].to_numpy(dtype=bool)
        delivered = np.diff(
            np.concatenate([[0.0], row(frames["a.science"], "cumulativeDeliveredBits")])
        )
        assert not up[0] and up.any(), "the seat needs a dark stretch, then a rise"
        rise = int(np.argmax(up))
        assert delivered[:rise].sum() == pytest.approx(0.0), (
            "bits landed before the rise"
        )
        assert int(np.argmax(delivered > 0.0)) > rise, (
            "traffic did not wait for the horizon"
        )
        assert delivered.sum() == pytest.approx(5.0e6)

    def test_the_drain_asks_for_nothing_while_the_site_is_down(self):
        for site_long, moment in ((30.0, "rises"), (-15.0, "sets")):
            frames = flight([queued_science()], site_long=site_long).frames
            up = frames["gs_mesa.a.access"]["hasAccess"].to_numpy(dtype=bool)
            ask = row(frames["a.science"], "bitRateRequest")
            delivered = np.diff(
                np.concatenate(
                    [[0.0], row(frames["a.science"], "cumulativeDeliveredBits")]
                )
            )
            assert up.any() and not up.all(), f"{moment}: no horizon to watch"
            assert ask[up].max() == pytest.approx(2.0e6), f"{moment}: never asked"
            # One logged step carries the ask across the edge: the module publishes
            # before the event reads the verdict that closes it again.
            dark = ~up
            assert int((ask[dark] > 0.0).sum()) <= 1, f"{moment}: asked while dark"
            assert delivered[dark].sum() == pytest.approx(0.0), (
                f"{moment}: bits while dark"
            )

    def test_two_drains_on_one_craft_follow_their_own_sites(self):
        """One open gate does not open the drain beside it."""
        doc = document([queued_science(), queued_science(name="late", station="far")])
        doc["ground_station"].append(
            {**doc["ground_station"][0], "name": "far", "long": 90.0}
        )
        doc["spacecraft"][0]["ground_stations"].append("far")
        doc["spacecraft"][0]["link"].append(
            {"station": "far", "antenna": {"directivity_db": 10.0}}
        )
        frames = ScenarioRunner(validate_scenario(doc)).run(duration=300.0).frames
        lit = row(frames["a.science"], "cumulativeDeliveredBits").max()
        dark = row(frames["a.late"], "cumulativeDeliveredBits").max()
        assert lit == pytest.approx(5.0e6), "the site in view was gated"
        assert dark == pytest.approx(0.0), "a dark site took its neighbour's traffic"
        assert row(frames["a.late"], "availableDataBits")[-1] == pytest.approx(5.0e6)

    def test_a_rig_that_scans_the_plant_itself_gates_too(self):
        """Events ride on a hand-stepped scan, so a lockstep harness is not exempt."""
        doc = document([queued_science()], site_long=30.0)
        doc["simulation"]["dt"] = {"dynamics": 0.5}
        context = ScenarioRunner(validate_scenario(doc)).build().context
        drain = context.modules_by_tag["a_science"]
        read = drain.downlinkOutMsg.addSubscriber()
        context.sim.InitializeSimulation()
        for scan in range(1, 601):
            step_processes(context.sim)
            if scan == 300:
                assert drain.getBitRateRequest() == pytest.approx(0.0), (
                    "open while dark"
                )
                assert read().cumulativeDeliveredBits == pytest.approx(0.0)
        assert drain.getBitRateRequest() == pytest.approx(2.0e6), "never opened"
        assert read().cumulativeDeliveredBits == pytest.approx(5.0e6)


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
        """A 200 Mb/s ask on a 20 dBi site: the path cannot carry it at all."""
        row = {
            "name": "science",
            "parent": "a",
            "station": "mesa",
            "bits_available": 5.0e6,
            "bit_rate_request": 200.0e6,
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
