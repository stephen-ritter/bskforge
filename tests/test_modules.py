#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Basilisk modules named by class, at world level and on a spacecraft."""

from pathlib import Path

import numpy as np
import pytest

import bskforge.build as build
from bskforge.errors import BuildError, ConfigError
from bskforge.loader import load_scenario, validate_scenario
from bskforge.runner import ScenarioRunner

EXAMPLE = Path(__file__).resolve().parent.parent / "examples" / "module_by_class.toml"
NAV = "Basilisk.simulation.simpleNav.SimpleNav"


def scenario(modules=None, owned=None) -> dict:
    """One spacecraft with world modules ``modules`` and its own ``owned``."""
    craft = {"name": "sc1", "orbit": {"type": "elements", "elements": {"a": 7000e3}}}
    if owned is not None:
        craft["modules"] = owned
    data = {"simulation": {"name": "t", "duration": 10.0}, "spacecraft": [craft]}
    if modules is not None:
        data["modules"] = modules
    return data


def test_a_world_module_reads_a_spacecraft_and_records_its_output():
    """A module outside any spacecraft reads sc1's state; its output is recorded."""
    nav = {
        "module": NAV,
        "name": "nav",
        "inputs": {"scStateInMsg": "sc1.scStateOutMsg"},
        "record": ["transOutMsg"],
    }
    result = ScenarioRunner(validate_scenario(scenario([nav]))).run(duration=10.0)
    frames = result.frames
    assert "nav.transOutMsg" in frames, f"streams: {sorted(frames)}"
    nav_r = np.array(frames["nav.transOutMsg"].filter(like="r_BN_N").iloc[-1])
    state_r = np.array(frames["sc1.state"].filter(like="r_BN_N").iloc[-1])
    assert np.allclose(nav_r, state_r), f"nav {nav_r} against truth {state_r}"


def test_a_spacecraft_module_is_tagged_with_its_owner_and_replaces_readers_sources():
    """The example's filter is tagged sc1_torqueFilter and feeds the wheel allocator."""
    built = ScenarioRunner(load_scenario(EXAMPLE)).build()
    tags = built.context.modules_by_tag
    filt = tags["sc1_torqueFilter"]
    assert tags["sc1_rwMotorTorque"].vehControlInMsg.isSubscribedTo(
        filt.cmdTorqueOutMsg
    )
    assert filt.cmdTorqueInMsg.isSubscribedTo(tags["sc1_mrpFeedback"].cmdTorqueOutMsg)


@pytest.mark.parametrize(
    ("change", "expected"),
    [
        ({"module": "Basilisk.simulation.noSuchModule.Nope"}, "cannot import"),
        ({"module": "Basilisk.simulation.simpleNav.NoClass"}, "has no class"),
        ({"settings": {"PMatrx": 1}}, "did you mean 'PMatrix'"),
        (
            {"inputs": {"scStateInMsgg": "sc1.scStateOutMsg"}},
            "did you mean 'scStateInMsg'",
        ),
        ({"record": ["attOutMessage"]}, "has no recorded output"),
    ],
)
def test_a_wrong_name_fails_before_anything_is_built(monkeypatch, change, expected):
    """Class, setting and message names are checked before the simulation is built."""

    def _bomb(*_args, **_kwargs):
        raise AssertionError("the simulation was built before the modules were checked")

    monkeypatch.setattr(build, "SimContext", _bomb)
    nav = {"module": NAV, "name": "nav", **change}
    with pytest.raises(BuildError, match=expected):
        ScenarioRunner(validate_scenario(scenario(owned=[nav]))).build()


def test_an_unknown_tag_names_the_closest_one():
    """A message from a tag that does not exist names the nearest tag."""
    nav = {
        "module": NAV,
        "name": "nav",
        "inputs": {"scStateInMsg": "sc2.scStateOutMsg"},
    }
    with pytest.raises(BuildError, match="did you mean 'sc1'"):
        ScenarioRunner(validate_scenario(scenario([nav]))).build()


@pytest.mark.parametrize(
    ("modules", "owned", "expected"),
    [
        (
            [{"module": NAV, "name": "a"}, {"module": NAV, "name": "a"}],
            None,
            "module names",
        ),
        (
            None,
            [{"module": NAV, "name": "a"}, {"module": NAV, "name": "a"}],
            "duplicate",
        ),
        (
            [{"module": NAV, "name": "a", "inputs": {"x": "nodot"}}],
            None,
            "tag.messageName",
        ),
        ([{"module": "SimpleNav", "name": "a"}], None, "import path"),
        ([{"module": NAV, "name": "a", "task": "slow"}], None, "task"),
    ],
)
def test_a_malformed_module_is_refused_at_load(modules, owned, expected):
    """Duplicate names, bad endpoints, bare classes and unknown tasks fail to load."""
    with pytest.raises(ConfigError, match=expected):
        validate_scenario(scenario(modules, owned))


def test_a_module_reads_the_sun_ephemeris_by_the_ephemeris_tag():
    """simpleNav fed ``ephemeris.sun`` reports a unit sun heading, SPICE or fixed."""
    nav = {
        "module": NAV,
        "name": "nav",
        "inputs": {
            "scStateInMsg": "sc1.scStateOutMsg",
            "sunStateInMsg": "ephemeris.sun",
        },
        "record": ["attOutMsg"],
    }
    for world in (
        {"central_body": "earth", "sun": {"position": [1.496e11, 0.0, 0.0]}},
        {
            "central_body": "earth",
            "epoch": "2026-09-22 00:00:00.0 TDB",
            "spice": {"enabled": True},
            "gravities": [{"name": "earth", "central": True}, {"name": "sun"}],
        },
    ):
        data = scenario([nav]) | {"world": world}
        result = ScenarioRunner(validate_scenario(data)).run(duration=10.0)
        heading = np.array(
            result.frames["nav.attOutMsg"].filter(like="vehSunPntBdy").iloc[-1]
        )
        assert np.isclose(np.linalg.norm(heading), 1.0), (
            f"sun heading {heading} with world {world}"
        )


def test_reading_a_sun_the_scenario_does_not_place_is_refused():
    """With no SPICE Sun and no [world.sun], a module reading the Sun does not build."""
    nav = {
        "module": NAV,
        "name": "nav",
        "inputs": {
            "scStateInMsg": "sc1.scStateOutMsg",
            "sunStateInMsg": "ephemeris.sun",
        },
    }
    data = scenario([nav]) | {"world": {"central_body": "earth"}}
    with pytest.raises(BuildError, match=r"set \[world.sun\] position"):
        ScenarioRunner(validate_scenario(data)).build()


def test_a_scenario_that_never_reads_the_sun_builds_without_one():
    """An orbit with no Sun-dependent part needs neither SPICE nor [world.sun]."""
    result = ScenarioRunner(validate_scenario(scenario())).run(duration=10.0)
    assert result.frames, "the run should record its spacecraft state"


def test_an_unknown_ephemeris_body_names_the_tag():
    """A body the ephemeris does not publish is refused at build."""
    nav = {
        "module": NAV,
        "name": "nav",
        "inputs": {"sunStateInMsg": "ephemeris.vulcan"},
    }
    with pytest.raises(BuildError, match="'ephemeris' has no message 'vulcan'"):
        ScenarioRunner(validate_scenario(scenario([nav]))).build()
