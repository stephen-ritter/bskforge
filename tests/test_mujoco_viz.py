#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""A ``[[mujoco]]`` scene in the renderer: its bodies, and cameras parented on them."""

from __future__ import annotations

import pytest

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner
from tests.test_mujoco import rv, scenario


def viewed(save_file: str, parent: str = "arm.hub", **camera) -> dict:
    """The arm scene recorded to ``save_file``, with one camera on ``parent``."""
    doc = scenario(4.0)
    doc["visualization"] = {"enabled": True, "save_file": save_file}
    doc["camera"] = [
        {"camera_id": 1, "parent": parent, "resolution": [64, 64], **camera}
    ]
    return doc


def test_each_body_is_sent_to_the_renderer_under_its_parent(tmp_path) -> None:
    """Free bodies go as root entries and jointed bodies as children of their parent."""
    built = ScenarioRunner(validate_scenario(viewed(str(tmp_path / "v.bin")))).build()
    sent = {
        entry.spacecraftName: entry.parentSpacecraftName
        for entry in built.context.viz.scData
    }
    assert sent == {
        "hub": "",
        "arm": "hub",
        "gimbal_outer": "hub",
        "gimbal_inner": "gimbal_outer",
        "target": "",
    }, sent


def test_a_camera_sits_on_a_scene_body(tmp_path) -> None:
    """``parent = "<scene>.<body>"`` mounts the camera on that body by its own name."""
    built = ScenarioRunner(
        validate_scenario(viewed(str(tmp_path / "v.bin"), "arm.gimbal_inner"))
    ).build()
    cam = built.context.cameras[1]
    assert cam.parentName == "gimbal_inner", cam.parentName


def test_a_scene_recording_is_written(tmp_path) -> None:
    """A run with a scene and a camera on one of its bodies writes its recording."""
    target = tmp_path / "v.bin"
    ScenarioRunner(validate_scenario(viewed(str(target)))).run()
    assert target.stat().st_size > 0, f"{target} is empty"


@pytest.mark.parametrize(
    ("parent", "message"),
    [
        ("hub", r"is not a \[\[spacecraft\]\] name or a <scene>\.<body>"),
        ("other.hub", r"is not a \[\[spacecraft\]\] name or a <scene>\.<body>"),
    ],
)
def test_a_camera_parent_names_a_vehicle_or_a_scene_body(parent, message) -> None:
    """A parent that is neither a spacecraft nor ``<scene>.<body>`` is refused."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(viewed("v.bin", parent))


def test_a_camera_on_a_missing_body_fails_the_build(tmp_path) -> None:
    """A scene's body is checked against the model when the scenario is built."""
    doc = viewed(str(tmp_path / "v.bin"), "arm.mast")
    with pytest.raises(BuildError, match=r"'arm\.mast' is not a body of a"):
        ScenarioRunner(validate_scenario(doc)).build()


def test_a_camera_on_a_scene_body_stores_no_frames() -> None:
    """Stored frames need a spacecraft's store, which a scene body has none of."""
    with pytest.raises(ConfigError, match=r"'arm\.hub' is a MuJoCo body"):
        validate_scenario(viewed("v.bin", record_rate=1))


def test_a_body_named_like_a_spacecraft_is_refused(tmp_path) -> None:
    """The renderer draws every entry by name; a body cannot share a vehicle's."""
    doc = viewed(str(tmp_path / "v.bin"))
    doc["spacecraft"] = [{"name": "target", "orbit": rv(-20.0)}]
    with pytest.raises(BuildError, match="target is used more than once"):
        ScenarioRunner(validate_scenario(doc)).build()
