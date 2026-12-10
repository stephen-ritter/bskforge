#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Recording a flight so it can be replayed without the world running.

``[visualization].save_file`` asks ``vizInterface`` to write the scene stream -
the same messages a renderer reads off the socket - into a file. The two things
worth pinning are the ones the module itself will not tell you about: which path
a given name actually writes, and whether that path can be written at all.
``vizInterface`` opens its path, logs ``Unable to open file`` on failure and
simulates on, so a scenario pointing into a directory that was never made
produces a complete run and no recording. These tests build only; nothing here
waits for a renderer.
"""

import pytest

from bskforge.build.viz import recording_path
from bskforge.errors import BuildError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner


def viz_scenario(save_file=None, **viz):
    """One craft in orbit, visualization on, recording to `save_file` if named."""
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
        # The directory does not exist yet: that is the point of the test.
        wanted = tmp_path / "runs" / "tonight" / "flight.bin"
        assert recording_path(str(wanted)) == wanted

    def test_the_directory_a_recording_needs_is_made(self, tmp_path):
        wanted = tmp_path / "runs" / "flight.bin"
        recording_path(str(wanted))
        assert wanted.parent.is_dir()

    def test_a_name_without_an_extension_follows_basilisk(self, tmp_path):
        # Basilisk rewrites anything not ending in .bin into a _VizFiles folder
        # beside it, with its own suffix. Claiming otherwise in a scenario would
        # silently change where the flight lands.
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
        # The promise the module cannot keep for itself: by the time it opens the
        # path, the directory is there, so this run really does leave a recording.
        assert wanted.parent.is_dir()

    def test_no_recording_named_means_no_file_written(self, tmp_path, monkeypatch):
        # The default is the streaming path: the module must not be left with a
        # half-configured writer, and no file may appear where none was asked for.
        monkeypatch.chdir(tmp_path)
        built = ScenarioRunner(viz_scenario()).build()
        assert bool(built.context.viz.saveFile) is False
        assert list(tmp_path.rglob("*.bin")) == []
