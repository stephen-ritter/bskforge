#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``[visualization].save_file``: which path a recording writes, and that it can.

``vizInterface`` only logs when it cannot open its file, so the directory must
exist before the run. These tests build only and need no renderer.
"""

import math

import pytest

from bskforge.build.viz import recording_path
from bskforge.errors import BuildError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner
from bskforge.schema.root import ScenarioConfig


def viz_scenario(save_file=None, **viz):
    """One spacecraft in orbit with visualization on, recording to ``save_file``."""
    return validate_scenario(
        {
            "simulation": {"name": "tape", "duration": 8.0},
            "spacecraft": [
                {
                    "name": "sc1",
                    "orbit": {
                        "type": "rv",
                        "rv": {
                            "position": [7000e3, 0.0, 0.0],
                            "velocity": [0.0, 7500.0, 0.0],
                        },
                    },
                }
            ],
            "visualization": {"enabled": True, "save_file": save_file, **viz},
        }
    )


class TestRecordingPath:
    def test_a_bin_name_is_written_exactly_there(self, tmp_path):
        # The directory does not exist yet.
        wanted = tmp_path / "runs" / "tonight" / "flight.bin"
        assert recording_path(str(wanted)) == wanted

    def test_the_directory_a_recording_needs_is_made(self, tmp_path):
        wanted = tmp_path / "runs" / "flight.bin"
        recording_path(str(wanted))
        assert wanted.parent.is_dir()

    def test_a_name_without_an_extension_follows_basilisk(self, tmp_path):
        # Basilisk writes a name not ending in .bin into a sibling _VizFiles folder.
        target = recording_path(str(tmp_path / "flight"))
        assert target == tmp_path / "_VizFiles" / "flight_UnityViz.bin"
        assert target.parent.is_dir()

    def test_a_path_that_cannot_hold_a_recording_fails_at_build(self, tmp_path):
        blocker = tmp_path / "not-a-directory"
        blocker.write_bytes(b"")
        with pytest.raises(BuildError, match="cannot create the directory"):
            recording_path(str(blocker / "flight.bin"))


class TestBuild:
    def test_the_module_is_told_to_write_the_named_file(self, tmp_path):
        wanted = tmp_path / "out" / "flight.bin"
        built = ScenarioRunner(viz_scenario(save_file=str(wanted))).build()
        assert bool(built.context.viz.saveFile) is True
        assert built.context.viz.protoFilename == str(wanted)
        # The build creates the directory before the module opens the file.
        assert wanted.parent.is_dir()

    def test_no_recording_named_means_no_file_written(self, tmp_path, monkeypatch):
        # Without save_file the module streams only and writes no file.
        monkeypatch.chdir(tmp_path)
        built = ScenarioRunner(viz_scenario()).build()
        assert bool(built.context.viz.saveFile) is False
        assert list(tmp_path.rglob("*.bin")) == []


def drawn_parts_scenario(save_file: str) -> ScenarioConfig:
    """One spacecraft with a modelled hinge, a modelled two-stage gimbal stage and an
    unmodelled boom, recording to ``save_file``."""
    stage = {"mass_kg": 2.0, "inertia_kg_m2": [0.1, 0.1, 0.1]}
    doc = viz_scenario(save_file=save_file).model_dump(exclude_unset=True)
    craft = doc["spacecraft"][0]
    craft["hinge"] = [
        {
            "name": "array",
            "mass_kg": 5.0,
            "com_distance_m": 0.8,
            "viz": {
                "model": "CUBE",
                "offset": [0.8, 0.0, 0.0],
                "rotation_deg": [0.0, 0.0, 90.0],
                "scale": [1.6, 0.02, 0.8],
                "color": [20, 40, 120, 255],
            },
        }
    ]
    craft["bodies"] = [
        {
            "type": "spinningBodyTwoDOF",
            "name": "gimbal",
            "axes": [
                {**stage, "viz": {"model": "CYLINDER"}},
                {**stage, "axis_S": [0.0, 1.0, 0.0]},
            ],
        },
        {
            "type": "linearTranslationOneDOF",
            "name": "boom",
            "axis": stage,
        },
    ]
    return validate_scenario(doc)


class TestDrawnParts:
    def test_a_modelled_part_is_a_child_of_its_spacecraft(self, tmp_path):
        """A stage with ``viz`` is sent as its spacecraft's child; others are not."""
        built = ScenarioRunner(drawn_parts_scenario(str(tmp_path / "v.bin"))).build()
        sent = [
            (entry.spacecraftName, entry.parentSpacecraftName)
            for entry in built.context.viz.scData
        ]
        assert sent == [("sc1", ""), ("sc1_array", "sc1"), ("sc1_gimbal_1", "sc1")], (
            sent
        )

    def test_a_part_is_drawn_with_its_custom_model(self, tmp_path):
        """The custom model names the part; its rotation is given in radians."""
        built = ScenarioRunner(drawn_parts_scenario(str(tmp_path / "v.bin"))).build()
        models = {
            tuple(m.simBodiesToModify): m
            for m in built.context.viz.settings.customModelList
        }
        assert set(models) == {("sc1_array",), ("sc1_gimbal_1",)}, sorted(models)
        array = models[("sc1_array",)]
        assert array.modelPath == "CUBE"
        assert list(array.offset) == [0.8, 0.0, 0.0]
        assert list(array.rotation) == pytest.approx([0.0, 0.0, math.pi / 2])
        assert list(array.scale) == [1.6, 0.02, 0.8]
        assert list(array.color) == [20, 40, 120, 255]

    def test_a_scene_with_drawn_parts_records(self, tmp_path):
        """A run with drawn parts writes its recording."""
        target = tmp_path / "v.bin"
        ScenarioRunner(drawn_parts_scenario(str(target))).run(duration=4.0)
        assert target.stat().st_size > 0
