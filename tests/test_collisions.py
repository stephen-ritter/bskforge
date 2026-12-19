#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Contact between vehicle hulls."""

from __future__ import annotations

from typing import Any

import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

R = 7.0e6
V = 7546.0


def vehicle(name: str, y: float, vy: float, **extra: Any) -> dict:
    """A vehicle at ``y`` metres along-track, moving at ``vy`` along it."""
    return {
        "name": name,
        "orbit": {"type": "rv", "rv": {"position": [R, y, 0], "velocity": [0, vy, 0]}},
        **extra,
    }


def hull(*spheres: dict) -> dict:
    return {"hull": {"spheres": list(spheres) or [{"radius": 1.0}]}}


def scenario(*vehicles: dict, duration: float = 30.0, dt: float = 0.5) -> dict:
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": dt, "fsw": dt}},
        "world": {"central_body": "earth"},
        "spacecraft": list(vehicles),
    }


def run(doc: dict) -> dict:
    return ScenarioRunner(validate_scenario(doc)).run().frames


def test_two_hulls_that_close_report_one_contact():
    """Clearance falls at the closing speed, then goes negative as they meet."""
    frames = run(
        scenario(vehicle("a", 0.0, V, **hull()), vehicle("b", 20.0, V - 1.0, **hull()))
    )
    contact = frames["collision.a.b"]
    first = contact["clearance_m"].iloc[0]
    assert first == pytest.approx(18.0), f"starting clearance 18 m, saw {first}"
    closing = contact["closing_speed"].iloc[0]
    assert closing == pytest.approx(1.0, abs=1e-3), f"closing 1 m/s, saw {closing}"
    touching = contact[contact["in_contact"] == 1]
    assert touching["time"].iloc[0] == pytest.approx(18.0, abs=0.5), (
        f"contact should begin near 18 s, began at {touching['time'].iloc[0]}"
    )
    assert contact["contacts"].iloc[-1] == 1, "one pass is one contact"
    assert contact["in_contact"].iloc[-1] == 0, "the vehicles pass through"


def test_a_pass_between_samples_still_counts():
    """At 100 m/s a 0.2 m hull crosses the other within one 1 s step."""
    small = hull({"radius": 0.1})
    frames = run(
        scenario(
            vehicle("a", 0.0, V, **small),
            vehicle("b", 550.0, V - 100.0, **small),
            duration=10.0,
            dt=1.0,
        )
    )
    contact = frames["collision.a.b"]
    assert contact["contacts"].iloc[-1] == 1, (
        f"the swept test should see the pass, saw {contact['contacts'].tolist()}"
    )


def test_an_offset_sphere_reaches_further():
    """A sphere 5 m ahead along +y meets the other vehicle 5 s sooner."""
    frames = run(
        scenario(
            vehicle("a", 0.0, V, **hull({"radius": 1.0, "position_B": [0, 5, 0]})),
            vehicle("b", 20.0, V - 1.0, **hull()),
        )
    )
    contact = frames["collision.a.b"]
    began = contact[contact["in_contact"] == 1]["time"].iloc[0]
    assert began == pytest.approx(13.0, abs=0.5), f"contact near 13 s, at {began}"


def test_vehicles_without_a_hull_are_not_checked():
    """Only pairs where both vehicles declare a hull get a stream."""
    frames = run(
        scenario(
            vehicle("a", 0.0, V, **hull()),
            vehicle("b", 20.0, V - 1.0),
            vehicle("c", 40.0, V - 2.0, **hull()),
            duration=5.0,
        )
    )
    streams = sorted(k for k in frames if k.startswith("collision."))
    assert streams == ["collision.a.c"], f"expected only a-c, saw {streams}"


def test_a_hull_needs_a_sphere():
    """An empty hull is refused."""
    doc = scenario(vehicle("a", 0.0, V, hull={"spheres": []}))
    with pytest.raises(ConfigError, match="spheres"):
        validate_scenario(doc)
