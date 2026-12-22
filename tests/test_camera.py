#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``[[camera]]``: validation, build wiring and an optional headless capture.

Build tests do not execute: the interface waits for a renderer at run time. The
capture test runs only when ``BSKFORGE_VIZARD`` names a Vizard binary.
"""

import contextlib
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
from Basilisk.utilities import macros

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

VIZARD = os.environ.get("BSKFORGE_VIZARD")


def camera_scenario(*, enabled=True, store=None, **camera_cfg):
    sc1 = {
        "name": "sc1",
        # A spacecraft at the planet centre breaks the renderer's scene init.
        "orbit": {
            "type": "rv",
            "rv": {"position": [7000e3, 0.0, 0.0], "velocity": [0.0, 7500.0, 0.0]},
        },
    }
    base = {
        "simulation": {"name": "cam", "duration": 8.0},
        "spacecraft": [sc1],
        "visualization": {"enabled": enabled, "no_display": True},
        "camera": [dict({"parent": "sc1"}, **camera_cfg)],
    }
    if store is not None:
        base["store"] = list(store)
    return validate_scenario(base)


#: A sized store row for sc1; every recording camera needs one.
RECORDER = {"parent": "sc1", "capacity_bytes": 1 << 20, "capacity_files": 64}


class TestValidation:
    def test_camera_without_visualization_refused(self):
        with pytest.raises(ConfigError, match=r"\[visualization\]"):
            camera_scenario(enabled=False, camera_id=1)

    def test_unknown_parent_refused(self):
        with pytest.raises(ConfigError, match="is not a \\[\\[spacecraft\\]\\] name"):
            camera_scenario(parent="ghost")

    def test_duplicate_camera_id_refused(self):
        with pytest.raises(ConfigError, match="unique"):
            validate_scenario(
                {
                    "simulation": {"name": "cam", "duration": 8.0},
                    "spacecraft": [{"name": "sc1"}],
                    "visualization": {"enabled": True},
                    "camera": [{"parent": "sc1"}, {"parent": "sc1"}],
                }
            )

    def test_default_camera_stores_nothing(self):
        """A camera with no store settings records and downlinks nothing."""
        doc = camera_scenario()
        assert doc.camera[0].record_rate == 0
        assert doc.camera[0].downlink is False
        assert doc.store == []

    def test_store_and_downlink_accepted_together(self):
        doc = camera_scenario(record_rate=3, downlink=True, store=[RECORDER])
        assert doc.camera[0].record_rate == 3
        assert doc.camera[0].downlink is True
        assert doc.store[0].capacity_bytes == 1 << 20
        assert doc.store[0].capacity_files == 64
        assert doc.store[0].payload == "cam"

    def test_record_mode_defaults_to_cadence(self):
        """``record_mode`` defaults to ``cadence``."""
        doc = camera_scenario()
        assert doc.camera[0].record_mode == "cadence"

    def test_sky_box_takes_one_of_the_named_backgrounds(self):
        """``sky_box`` accepts black, ESO and NASA_SVS and refuses any other name."""
        assert camera_scenario().camera[0].sky_box == "black"
        for name in ("black", "ESO", "NASA_SVS"):
            assert camera_scenario(sky_box=name).camera[0].sky_box == name
        with pytest.raises(ConfigError, match="sky_box"):
            camera_scenario(sky_box="milkyway")

    def test_snap_mode_needs_a_recorder(self):
        """Trigger-only recording writes images, so it needs a store."""
        doc = camera_scenario(record_mode="snap", store=[RECORDER])
        assert doc.camera[0].record_mode == "snap"
        with pytest.raises(ConfigError, match=r"\[\[store\]\]"):
            camera_scenario(record_mode="snap")

    def test_snap_mode_with_cadence_refused(self):
        """``snap`` mode refuses a ``record_rate``."""
        with pytest.raises(ConfigError, match="record_rate must be 0"):
            camera_scenario(record_mode="snap", record_rate=2, store=[RECORDER])

    def test_downlink_accepts_snap_mode(self):
        """Downlink accepts trigger-only recording."""
        doc = camera_scenario(record_mode="snap", downlink=True, store=[RECORDER])
        assert doc.camera[0].downlink is True

    def test_stored_frames_without_recorder_refused(self):
        """A recording camera without a store row is refused."""
        with pytest.raises(ConfigError, match=r"\[\[store\]\]"):
            camera_scenario(record_rate=1)

    def test_zero_capacity_refused(self):
        with pytest.raises(ConfigError, match="capacity_bytes"):
            camera_scenario(record_rate=1, store=[{**RECORDER, "capacity_bytes": 0}])

    def test_zero_file_cap_refused(self):
        with pytest.raises(ConfigError, match="capacity_files"):
            camera_scenario(record_rate=1, store=[{**RECORDER, "capacity_files": 0}])

    def test_store_on_a_vehicle_that_does_not_fly_refused(self):
        with pytest.raises(ConfigError, match="is not a \\[\\[spacecraft\\]\\] name"):
            camera_scenario(store=[{**RECORDER, "parent": "ghost"}])

    def test_duplicate_store_rows_refused(self):
        """Two store rows for one vehicle and payload are refused."""
        with pytest.raises(ConfigError, match="duplicate"):
            camera_scenario(record_rate=1, store=[RECORDER, RECORDER])

    def test_two_cameras_share_one_recorder(self):
        """Two cameras on one vehicle share its single store row."""
        doc = validate_scenario(
            {
                "simulation": {"name": "two cameras", "duration": 8.0},
                "spacecraft": [{"name": "sc1"}],
                "visualization": {"enabled": True, "no_display": True},
                "camera": [
                    {"parent": "sc1", "camera_id": 1, "record_rate": 2},
                    {"parent": "sc1", "camera_id": 2, "record_rate": 3},
                ],
                "store": [RECORDER],
            }
        )
        assert len(doc.camera) == 2
        assert len(doc.store) == 1

    def test_negative_record_rate_refused(self):
        with pytest.raises(ConfigError, match="record_rate"):
            camera_scenario(record_rate=-1)

    def test_downlink_without_store_refused(self):
        """Downlink without recording is refused."""
        with pytest.raises(ConfigError, match="record_rate"):
            camera_scenario(downlink=True)


class TestBuild:
    def test_camera_builds_onto_interface(self):
        built = ScenarioRunner(
            camera_scenario(
                camera_id=7,
                render_rate=1.5,
                resolution=(256, 256),
                sigma_CB=(0.1, 0.2, 0.3),
            )
        ).build()
        cam = built.context.modules_by_tag["sc1_camera7"]
        assert cam.cameraID == 7
        assert list(cam.resolution) == [256, 256]
        assert cam.parentName == "sc1"
        assert cam.renderRate == int(macros.sec2nano(1.5))

    def test_registration_allocates_slots_and_subscribes(self):
        built = ScenarioRunner(
            validate_scenario(
                {
                    "simulation": {"name": "cam", "duration": 8.0},
                    "spacecraft": [{"name": "sc1"}],
                    "visualization": {"enabled": True},
                    "camera": [
                        {"parent": "sc1", "camera_id": 1},
                        {"parent": "sc1", "camera_id": 2, "render_rate": 1.0},
                    ],
                }
            )
        ).build()
        # one slot per camera, allocated in registration order
        assert len(built.context.viz.opnavImageOutMsgs) == 2

    def test_camera_task_paces_at_render_rate(self):
        built = ScenarioRunner(camera_scenario(camera_id=1, render_rate=1.5)).build()
        tasks = {
            task.Name: int(task.TaskData.TaskPeriod)
            for task in built.context.sim.TaskList
        }
        assert tasks["cameraTask0"] == int(macros.sec2nano(1.5))


@pytest.mark.skipif(
    not VIZARD, reason="set BSKFORGE_VIZARD=/path/Vizard.x86_64 to capture"
)
def test_headless_capture_lands_images(tmp_path):
    """The full round trip: Vizard renders, the module receives, PNGs land."""
    assert VIZARD is not None  # the skipif guard above; this narrows the type
    binary = Path(VIZARD).resolve()
    config = camera_scenario(
        camera_id=1,
        render_rate=1.0,
        save_images=True,
        save_dir=str(tmp_path / "cameraImage"),
    )
    built = ScenarioRunner(config).build()
    sim = built.context.sim

    # Init blocks on the Vizard handshake, so the sim runs on a thread and Vizard
    # starts once the interface socket is bound.
    outcome: dict[str, object] = {}

    def _fly() -> None:
        try:
            sim.InitializeSimulation()
            sim.ConfigureStopTime(macros.sec2nano(25.0))
            sim.ExecuteSimulation()
            outcome["ok"] = True
        except BaseException as exc:
            outcome["error"] = exc

    flight = threading.Thread(target=_fly, daemon=True)
    flight.start()
    time.sleep(10)

    # Always under xvfb: on a desktop display Vizard's scene init races the
    # world messages and never renders.
    command = [
        "xvfb-run",
        "-a",
        str(binary),
        "-args",
        "-batchmode",
        "-noDisplay",
        "tcp://127.0.0.1:5556",
    ]
    viz_proc = subprocess.Popen(
        command,
        cwd=binary.parent,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,  # its own process group: the kill takes the tree
    )
    try:
        flight.join(300)
        assert not flight.is_alive(), "scenario never completed (no Vizard handshake?)"
        assert "error" not in outcome, outcome.get("error")
        frames = sorted(tmp_path.glob("cameraImage*.png"))
        assert len(frames) >= 2, f"expected rendered frames, found {len(frames)}"
    finally:
        # Vizard ignores SIGTERM and would steal the next run's handshake, so
        # SIGKILL the whole process group.
        pgid = os.getpgid(viz_proc.pid)
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, signal.SIGTERM)
        time.sleep(2)
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, signal.SIGKILL)
        viz_proc.wait(timeout=30)


def test_build_cameras_without_interface_raises():
    """``build_cameras`` raises on a context whose visualization phase was skipped."""
    from bskforge.build.camera import build_cameras
    from bskforge.build.context import SimContext

    config = camera_scenario(camera_id=1)
    ctx = SimContext(config)  # processes only; no viz phase ran
    assert ctx.viz is None
    with pytest.raises(BuildError, match="needs a renderer"):
        build_cameras(ctx)
