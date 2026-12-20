"""Instruments gated by pointing: ``[spacecraft.data.instrument.pointing]``."""

from __future__ import annotations

import re
from typing import Any

import pandas as pd
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

RATE_BPS = 1000.0
#: Longitude [deg] of a station that rises about 350 s into the run.
RISING_LONG = -60.0


def document(pointing: dict | None, **fsw: Any) -> dict:
    """An equatorial imager that points at a station and stores what it sees."""
    instrument: dict[str, Any] = {"name": "cam", "rate_bps": RATE_BPS}
    if pointing is not None:
        instrument["pointing"] = pointing
    return {
        "simulation": {
            "name": "instrument-pointing",
            "duration": 600.0,
            "dt": {"dynamics": 0.5, "fsw": 1.0},
        },
        "world": {
            "central_body": "earth",
            "epoch": "2026-01-01 00:00:00.0 TDB",
            "spice": {"enabled": True},
            "gravities": [{"name": "earth", "central": True}],
        },
        "ground_station": [
            {
                "name": "mesa",
                "lat": 0.0,
                "long": RISING_LONG,
                "elevation": 0.0,
                "min_elevation": 5.0,
            }
        ],
        "spacecraft": [
            {
                "name": "a",
                "orbit": {
                    "type": "elements",
                    "elements": {"a": 7000e3, "e": 0.0, "i": 0.0},
                },
                "hub": {
                    "mass": 300.0,
                    "inertia": {"ixx": 400.0, "iyy": 350.0, "izz": 300.0},
                },
                "ground_stations": ["mesa"],
                "effectors": [
                    {
                        "type": "reactionWheels",
                        "inertia": 0.05,
                        "wheels": [
                            {"direction_B": [1, 0, 0]},
                            {"direction_B": [0, 1, 0]},
                            {"direction_B": [0, 0, 1]},
                        ],
                    }
                ],
                "fsw": fsw
                or {
                    "guidance": {
                        "type": "locationPointing",
                        "target_latlon": [0.0, RISING_LONG, 0.0],
                        "point_axis_B": [0, 0, 1],
                    },
                    "control": {"type": "mrpPD"},
                },
                "data": {"capacity_bits": 1e9, "instrument": [instrument]},
            }
        ],
    }


def fly(pointing: dict | None, **fsw: Any) -> dict[str, pd.DataFrame]:
    """Run the imager and return its frames."""
    return ScenarioRunner(validate_scenario(document(pointing, **fsw))).run().frames


def on_times(frames: dict[str, pd.DataFrame]) -> pd.Series:
    """Times the gate holds the instrument on."""
    gate = frames["a.cam.gate"]
    return gate[gate["deviceCmd"] == 1]["time"]


def test_a_scanning_instrument_waits_for_the_station_to_rise():
    """No data before access; on from the first FSW step with access."""
    frames = fly({"target": "mesa", "max_error_deg": 2.0})
    access = frames["gs_mesa.a.access"]
    rise = access[access["hasAccess"] == 1]["time"].min()
    on = on_times(frames)
    assert on.min() >= rise, f"gate opened at {on.min()} s, before the rise at {rise}"
    assert on.min() - rise <= 1.0, (
        f"gate should open within one FSW step of the rise at {rise}, "
        f"opened at {on.min()}"
    )
    stored = frames["a.storage"]["storageLevel"].iloc[-1]
    expected = len(on) * 0.5 * RATE_BPS
    assert stored == pytest.approx(expected), (
        f"storage should hold {expected} bits for {len(on)} samples on, holds {stored}"
    )


def test_a_tight_error_limit_keeps_the_instrument_off():
    """A limit the controller never reaches stores nothing."""
    frames = fly({"target": "mesa", "max_error_deg": 1e-6})
    assert on_times(frames).empty
    assert frames["a.storage"]["storageLevel"].iloc[-1] == 0.0


def test_a_capture_fires_once_after_its_hold():
    """One FSW step of data, hold_s after the conditions first hold."""
    scan = on_times(fly({"target": "mesa", "max_error_deg": 2.0}))
    frames = fly(
        {"target": "mesa", "max_error_deg": 2.0, "mode": "capture", "hold_s": 20.0}
    )
    on = on_times(frames)
    assert on.max() - on.min() <= 1.0, f"a capture lasts one FSW step, saw {on}"
    assert on.min() - scan.min() == pytest.approx(20.0, abs=1.0), (
        f"capture should follow the first chance at {scan.min()} by 20 s, "
        f"came at {on.min()}"
    )
    assert frames["a.storage"]["storageLevel"].iloc[-1] == pytest.approx(RATE_BPS)


def test_a_capture_waits_for_its_time():
    """With ``at``, the capture comes within ``tolerance_s`` of it."""
    frames = fly(
        {
            "target": "mesa",
            "max_error_deg": 2.0,
            "mode": "capture",
            "at": 500.0,
            "tolerance_s": 5.0,
        }
    )
    on = on_times(frames)
    assert 495.0 <= on.min() <= 505.0, f"capture should be near 500 s, was {on.min()}"


def test_a_gated_instrument_follows_the_active_mode():
    """With guidance modes, the gate reads the active mode's error."""
    frames = fly(
        {"target": "mesa", "max_error_deg": 2.0},
        modes=[
            {
                "name": "image",
                "guidance": {
                    "type": "locationPointing",
                    "target_latlon": [0.0, RISING_LONG, 0.0],
                    "point_axis_B": [0, 0, 1],
                },
            }
        ],
        default_mode="image",
        control={"type": "mrpPD"},
    )
    assert not on_times(frames).empty


@pytest.mark.parametrize(
    ("pointing", "fsw", "message"),
    [
        ({"target": "far"}, None, "points at 'far', which is not in"),
        ({"target": "mesa"}, {"control": {"type": "mrpPD"}}, "declare"),
        (
            {"target": "mesa", "hold_s": 5.0},
            None,
            'hold_s and at apply to mode = "capture" only',
        ),
    ],
)
def test_a_gate_refuses_what_it_cannot_follow(pointing, fsw, message):
    """Each refusal names the missing piece."""
    doc = document(pointing, **(fsw or {}))
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(doc)
