#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""The camera: registration order is the contract.

A ``[[camera]]`` entry is only real if the module landed on a task at the
render rate, points from the declared vehicle, and subscribed to the image
slot its own registration allocated - the slot does not exist before
``addCamMsgToModule`` runs, so slot count after a build is the machine-
checkable trace of that ordering. These tests build only: the interface
waits for a renderer connection at execution time, and no headless renderer
is assumed on a test box. The capture itself runs when ``BSKFORGE_VIZARD``
names a Vizard binary, and skips honestly otherwise.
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
        # The craft must ORBIT the central body, not sit at its default
        # (0,0,0). The renderer builds orbit lines and ground tracks for every
        # spacecraft at scene init; at the planet's center that geometry
        # is degenerate, scene construction throws, and the renderer
        # never sends a frame (the camera module then blocks its task
        # waiting for one). A real orbit is part of a renderable world.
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


#: One vehicle's recorder, sized. Every open outlet needs one.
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

    def test_outlets_default_honest(self):
        """A camera that says nothing about outlets ships zero image bytes."""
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

    def test_outlet_mode_defaults_to_honest_cadence(self):
        """Silence about the mode means the old door: every Nth capture."""
        doc = camera_scenario()
        assert doc.camera[0].record_mode == "cadence"

    def test_snap_mode_needs_a_recorder_like_any_outlet(self):
        """Pulse-only is an open outlet: bytes still land, so size the store."""
        doc = camera_scenario(record_mode="snap", store=[RECORDER])
        assert doc.camera[0].record_mode == "snap"
        with pytest.raises(ConfigError, match=r"\[\[store\]\]"):
            camera_scenario(record_mode="snap")

    def test_snap_mode_with_cadence_refused(self):
        """One outlet, one door: 'snap' plus a cadence is two truths."""
        with pytest.raises(ConfigError, match="one outlet, one door"):
            camera_scenario(record_mode="snap", record_rate=2, store=[RECORDER])

    def test_downlink_accepts_a_pulse_only_outlet(self):
        """Commanded frames are still recorded frames."""
        doc = camera_scenario(record_mode="snap", downlink=True, store=[RECORDER])
        assert doc.camera[0].downlink is True

    def test_open_outlet_without_recorder_refused(self):
        """Bytes that run out need a size asked for before flight."""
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
        """One recorder per vehicle and payload: two rows is two truths."""
        with pytest.raises(ConfigError, match="duplicate"):
            camera_scenario(record_rate=1, store=[RECORDER, RECORDER])

    def test_two_eyes_share_one_recorder(self):
        """A second eye is a second instrument on the same recorder.

        The capacity is a property of the vehicle's store, not of the eye
        that happened to declare it first: sizing it per instrument would
        give one directory two budgets and no way to say which one binds.
        """
        doc = validate_scenario(
            {
                "simulation": {"name": "two eyes", "duration": 8.0},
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
        """An outlet with nothing to downlink is a typo, not a config."""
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

    # Basilisk's init blocks until Vizard completes the handshake, so the
    # scenario runs on a thread while the main thread starts the renderer
    # a few seconds later - once the interface socket is bound and the
    # sim sits in "Waiting for Vizard". Launching Vizard any earlier
    # points its connect retries at an absent socket; its message-load
    # timeout (~30 s after connecting) then expires before the sim starts.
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

    # xvfb-run unconditionally: on a real desktop display Vizard's scene
    # init races the Basilisk world messages (celestial bodies not yet
    # loaded when the spacecraft scene builds), then floods null-reference
    # exceptions and never renders. The virtual X server keeps the
    # llvmpipe path where the handshake is stable.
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
        # xvfb-run exits on SIGTERM and reaps only itself; the Vizard it
        # wraps ignores SIGTERM and survives inside the same group. A
        # survivor keeps dialing 5556 and will steal the handshake of the
        # NEXT sim run - zombie renderers poison future tests, so escalate
        # the whole group to SIGKILL unconditionally, then reap.
        pgid = os.getpgid(viz_proc.pid)
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, signal.SIGTERM)
        time.sleep(2)
        with contextlib.suppress(ProcessLookupError):
            os.killpg(pgid, signal.SIGKILL)
        viz_proc.wait(timeout=30)


def test_build_cameras_without_interface_raises():
    """The phase guard is defensive but real: cameras refuse a missing interface.

    The schema already refuses cameras without ``[visualization].enabled``;
    this drives ``build_cameras`` directly on a context whose visualization
    phase was skipped, which is the one way ``ctx.viz`` stays ``None`` with
    cameras configured.
    """
    from bskforge.build.camera import build_cameras
    from bskforge.build.context import SimContext

    config = camera_scenario(camera_id=1)
    ctx = SimContext(config)  # processes only; no viz phase ran
    assert ctx.viz is None
    with pytest.raises(BuildError, match="needs a renderer"):
        build_cameras(ctx)
