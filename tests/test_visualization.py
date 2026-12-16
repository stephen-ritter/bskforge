#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""``[visualization].save_file``: which path a recording writes, and that it can.

``vizInterface`` only logs when it cannot open its file, so the directory must
exist before the run. These tests build only and need no renderer.
"""

import pytest

from bskforge.build.viz import recording_path
from bskforge.errors import BuildError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner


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
