"""Optical navigation on synthetic camera frames."""

from __future__ import annotations

import copy
import re
import zlib
from pathlib import Path

import numpy as np
import pytest
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.build.synthetic_frames import pixel_directions, write_png
from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

#: Camera +z (the body's +z) toward the Earth from a point on the +x axis.
NADIR_BN = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
CNN_NETWORK = (
    Path(__file__).resolve().parents[2]
    / "basilisk/src/fswAlgorithms/imageProcessing/centerRadiusCNN/CAD.onnx"
)


def scenario(opnav: dict, tilt_deg: float = 0.0, duration: float = 60.0, **fsw) -> dict:
    """A vehicle at 40,000 km whose camera looks ``tilt_deg`` off the Earth."""
    dcm_BN = rbk.euler1(np.radians(tilt_deg)) @ NADIR_BN
    return {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.5, "fsw": 1.0}},
        "camera": [
            {
                "parent": "sc",
                "camera_id": 1,
                "render_rate": 10.0,
                "synthetic_body": "earth",
            }
        ],
        "spacecraft": [
            {
                "name": "sc",
                "orbit": {"type": "elements", "elements": {"a": 4.0e7, "e": 0.0}},
                "hub": {
                    "mass": 100.0,
                    "inertia": {"ixx": 10.0, "iyy": 10.0, "izz": 10.0},
                },
                "attitude": {"initial": {"sigma_BN": rbk.C2MRP(dcm_BN).tolist()}},
                "fsw": {"opnav": {"camera": 1, "target": "earth", **opnav}, **fsw},
            }
        ],
    }


def run(doc: dict) -> dict:
    """Run ``doc`` and return its streams."""
    return ScenarioRunner(validate_scenario(doc)).run().frames


def positions(frame, name: str = "r_BN_N") -> np.ndarray:
    """The three components of ``name``, one row per sample."""
    return frame[[f"{name}[{i}]" for i in range(3)]].to_numpy(float)


def truth_at(frames: dict, times) -> np.ndarray:
    """The vehicle's true position at ``times``."""
    state = frames["sc.state"]
    return np.column_stack(
        [np.interp(times, state["time"], state[f"r_BN_N[{i}]"]) for i in range(3)]
    )


def measurement_errors(frames: dict) -> np.ndarray:
    """Distance of each valid measurement from the truth [m]."""
    opnav = frames["sc.opnav"]
    valid = opnav["valid"].to_numpy() == 1
    truth = truth_at(frames, opnav["time"].to_numpy()[valid])
    return np.linalg.norm(positions(opnav)[valid] - truth, axis=1)


def test_a_synthetic_frame_puts_the_body_where_the_pinhole_sees_it(tmp_path) -> None:
    """The ray through the frame's centre is the boresight and a PNG round-trips."""
    rays = pixel_directions((512, 512), np.radians(50.0))
    centre = rays[255:257, 255:257].mean(axis=(0, 1))
    assert np.allclose(centre / np.linalg.norm(centre), [0, 0, 1], atol=1e-6), centre
    image = np.zeros((4, 6), dtype=np.uint8)
    image[1, 2] = 200
    path = tmp_path / "frame.png"
    write_png(path, image)
    data = path.read_bytes()
    assert data.startswith(b"\x89PNG\r\n\x1a\n"), data[:8]
    start = data.index(b"IDAT") + 4
    length = int.from_bytes(data[start - 8 : start - 4], "big")
    rows = np.frombuffer(zlib.decompress(data[start : start + length]), np.uint8)
    assert np.array_equal(rows.reshape(4, 7)[:, 1:], image), rows


def test_hough_circles_measure_the_range_to_within_one_percent() -> None:
    """houghCircles and pixelLineConverter place the vehicle within 1 % of truth.

    A one-pixel step in the found radius moves the range by about 1 %.
    """
    frames = run(scenario({}))
    errors = measurement_errors(frames)
    assert len(errors) == 7, f"expected a measurement per frame, got {len(errors)}"
    assert np.median(errors) < 0.01 * 4.0e7, f"median error {np.median(errors):.3g} m"
    assert errors.max() < 0.025 * 4.0e7, f"largest error {errors.max():.3g} m"
    circles = frames["sc.opnav_circles_primary"]
    radius = circles["circlesRadii[0]"].to_numpy()[circles["valid"].to_numpy() == 1]
    expected = np.tan(np.arcsin(6378.1366e3 / 4.0e7)) / (
        2 * np.tan(np.radians(25)) / 512
    )
    assert np.allclose(radius, expected, atol=3.0), (
        f"radii {radius}, expected {expected:.1f}"
    )


def test_limb_points_measure_the_range_to_within_one_percent() -> None:
    """limbFinding and horizonOpNav place the vehicle within 1 % of truth."""
    errors = measurement_errors(run(scenario({"processing": {"type": "limbFinding"}})))
    assert len(errors) == 7, f"expected a measurement per frame, got {len(errors)}"
    assert errors.max() < 0.01 * 4.0e7, f"largest error {errors.max():.3g} m"


def test_the_orbit_filter_closes_on_the_truth() -> None:
    """relativeODuKF starts 730 km off the truth and ends within 300 km of it."""
    opnav = {
        "filter": {
            "initial_error_m": [5e5, -5e5, 2e5],
            "position_sigma_m": 1e6,
            "velocity_sigma_mps": 10.0,
        }
    }
    frames = run(scenario(opnav, duration=900.0))
    filtered = frames["sc.opnav_filter"]
    truth = truth_at(frames, filtered["time"])
    estimate = positions(filtered, "state")
    error = np.linalg.norm(estimate - truth, axis=1)
    assert error[0] > 7e5, f"initial error {error[0]:.3g} m"
    assert error[-1] < 3e5, f"final error {error[-1]:.3g} m"


def test_fault_detection_merges_two_measurements() -> None:
    """faultDetection combines circles and limb points into one measurement."""
    opnav = {
        "fault_detection": {"processing": {"type": "limbFinding"}, "mode": "merge"}
    }
    frames = run(scenario(opnav))
    errors = measurement_errors(frames)
    assert len(errors) == 7, f"expected a measurement per frame, got {len(errors)}"
    assert errors.max() < 0.01 * 4.0e7, f"largest error {errors.max():.3g} m"
    assert "sc.opnav_limb_secondary" in frames, sorted(frames)


def test_opnav_point_turns_the_camera_onto_the_body() -> None:
    """opNavPoint brings a camera 15 degrees off the Earth to within one degree."""
    doc = scenario(
        {},
        tilt_deg=15.0,
        duration=300.0,
        guidance={"type": "opNavPoint"},
        control={"type": "mrpFeedback", "k": 0.5, "p": 5.0},
    )
    state = run(doc)["sc.state"]
    sigma = positions(state, "sigma_BN")[-1]
    boresight = rbk.MRP2C(sigma).T @ [0.0, 0.0, 1.0]
    to_earth = -positions(state)[-1] / np.linalg.norm(positions(state)[-1])
    angle = np.degrees(np.arccos(np.clip(boresight @ to_earth, -1.0, 1.0)))
    assert angle < 1.0, f"camera {angle:.2f} deg off the Earth"


@pytest.mark.skipif(not CNN_NETWORK.exists(), reason="Basilisk's CAD.onnx is absent")
def test_the_centre_radius_network_finds_a_circle() -> None:
    """centerRadiusCNN reports a circle near the frame's centre on every frame."""
    opnav = {"processing": {"type": "centerRadiusCNN", "network": str(CNN_NETWORK)}}
    circles = run(scenario(opnav, duration=20.0))["sc.opnav_circles_primary"]
    valid = circles[circles["valid"] == 1]
    assert len(valid) == 3, f"expected a circle per frame, got {len(valid)}"
    centre = valid[["circlesCenters[0]", "circlesCenters[1]"]].to_numpy()
    assert np.abs(centre - 255.5).max() < 40.0, f"centres {centre}"


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (
            lambda d: d["spacecraft"][0]["fsw"]["opnav"].update(camera=2),
            "not a [[camera]]",
        ),
        (
            lambda d: d["spacecraft"][0]["fsw"]["opnav"].update(target="mars"),
            "central body",
        ),
        (
            lambda d: d["spacecraft"][0]["fsw"]["opnav"].update(target="moon"),
            "know earth",
        ),
        (
            lambda d: d["spacecraft"][0]["fsw"].update(
                opnav=None, guidance={"type": "opNavPoint"}
            ),
            "opNavPoint points at what",
        ),
        (
            lambda d: (
                d["spacecraft"][0]["fsw"].update(ephemeris_nav={})
                or d["spacecraft"][0]["fsw"]["opnav"].update(filter={})
            ),
            "both give the translation estimate",
        ),
        (lambda d: d["camera"][0].update(record_rate=1), "stores none"),
        (lambda d: d["camera"][0].update(synthetic_body=None), "synthetic_body"),
    ],
)
def test_optical_navigation_refuses_an_inconsistent_scenario(change, message) -> None:
    """Each inconsistency is refused with a message that names it."""
    doc = copy.deepcopy(scenario({}))
    change(doc)
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(doc)


def test_basilisk_still_diverges_the_heading_filter() -> None:
    """``headingSuKF`` is not exposed: it leaves the heading on its first update.

    Basilisk 2.12.2 overflows a buffer in its covariance update (fixed upstream
    in #1597). When this fails, the filter can be offered as a heading estimate.
    """
    from Basilisk.architecture import messaging
    from Basilisk.fswAlgorithms import headingSuKF
    from Basilisk.utilities import SimulationBaseClass, macros

    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("p").addTask(sim.CreateNewTask("t", macros.sec2nano(0.5)))
    module = headingSuKF.headingSuKF()
    module.alpha, module.beta, module.kappa = 0.02, 2.0, 0.0
    module.stateInit = [1.0, 0.2, 0.1, 0.01, 0.001]
    module.covarInit = np.diag([0.1, 0.1, 0.1, 0.01, 0.01]).ravel().tolist()
    module.qNoise = np.diag([1e-4] * 3 + [1e-6] * 2).ravel().tolist()
    sim.AddModelToTask("t", module)
    measurement = messaging.OpNavMsgPayload()
    measurement.valid = 1
    measurement.r_BN_B = [0.9, 0.1, 0.02]
    measurement.covar_B = np.diag([1e-8] * 3).ravel().tolist()
    msg = messaging.OpNavMsg()
    module.opnavDataInMsg.subscribeTo(msg)
    recorder = module.filtDataOutMsg.recorder()
    sim.AddModelToTask("t", recorder)
    sim.InitializeSimulation()
    for step in range(1, 30):
        if step % 10 == 0:
            measurement.timeTag = macros.sec2nano(step * 0.5)
            msg.write(measurement, sim.TotalSim.CurrentNanos)
        sim.ConfigureStopTime(macros.sec2nano(step * 0.5))
        sim.ExecuteSimulation()
    heading = np.asarray(recorder.state)[-1, :3]
    expected = -np.array([0.9, 0.1, 0.02]) / np.linalg.norm([0.9, 0.1, 0.02])
    tracks = bool(np.all(np.isfinite(heading))) and np.allclose(
        heading / np.linalg.norm(heading), expected, atol=0.1
    )
    assert not tracks, f"headingSuKF tracks the heading: {heading}"


def test_basilisk_still_mirrors_the_pixel_line_filter_prediction() -> None:
    """``pixelLineBiasUKF`` is not exposed: it predicts the circle mirrored.

    Started where ``pixelLineConverter`` places the vehicle, Basilisk 2.12.2's
    filter puts the whole 100 px centre offset, doubled, into its bias. When this
    fails, the filter can be offered beside ``relativeODuKF``.
    """
    from Basilisk.architecture import messaging
    from Basilisk.fswAlgorithms import pixelLineBiasUKF, pixelLineConverter
    from Basilisk.utilities import SimulationBaseClass, macros

    camera = messaging.CameraConfigMsgPayload()
    camera.resolution = [512, 512]
    camera.fieldOfView = np.radians(50.0)
    camera_msg = messaging.CameraConfigMsg().write(camera)
    attitude_msg = messaging.NavAttMsg().write(messaging.NavAttMsgPayload())
    circles = messaging.OpNavCirclesMsgPayload()
    circles.valid = 1
    circles.planetIds = [1] + [0] * 9
    circles.circlesCenters = [355.5, 255.5] + [0.0] * 18
    circles.circlesRadii = [90.0] + [0.0] * 9
    circles.uncertainty = np.eye(3).ravel().tolist()
    circles_msg = messaging.OpNavCirclesMsg().write(circles, 0)

    def wired(module):
        module.circlesInMsg.subscribeTo(circles_msg)
        module.cameraConfigInMsg.subscribeTo(camera_msg)
        module.attInMsg.subscribeTo(attitude_msg)
        sim = SimulationBaseClass.SimBaseClass()
        sim.CreateNewProcess("p").addTask(sim.CreateNewTask("t", macros.sec2nano(1)))
        sim.AddModelToTask("t", module)
        return sim

    converter = pixelLineConverter.pixelLineConverter()
    sim = wired(converter)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(0)
    sim.ExecuteSimulation()
    position = list(converter.opNavOutMsg.read().r_BN_N)

    ukf = pixelLineBiasUKF.pixelLineBiasUKF()
    ukf.planetIdInit = 1
    ukf.alpha, ukf.beta, ukf.kappa, ukf.gamma = 0.02, 2.0, 0.0, 0.9
    ukf.stateInit = position + [0.0] * 6
    ukf.covarInit = np.diag([1.0] * 3 + [1e-6] * 3 + [1e6] * 3).ravel().tolist()
    ukf.qNoise = np.diag([1e-12] * 9).ravel().tolist()
    sim = wired(ukf)
    recorder = ukf.filtDataOutMsg.recorder()
    sim.AddModelToTask("t", recorder)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(1))
    sim.ExecuteSimulation()
    bias = np.asarray(recorder.state)[-1, 6]
    assert abs(bias) > 150.0, f"pixelLineBiasUKF agrees with the converter: bias {bias}"


def test_basilisk_still_labels_every_circle_as_mars(tmp_path) -> None:
    """``_PlanetLabel`` (``build/opnav.py``) relabels findings with the target body.

    Basilisk 2.12.2's ``houghCircles``, ``limbFinding`` and ``centerRadiusCNN``
    label every finding as Mars (2). When this fails, drop ``_PlanetLabel``.
    """
    from Basilisk.architecture import messaging
    from Basilisk.fswAlgorithms import houghCircles
    from Basilisk.utilities import SimulationBaseClass, macros

    rays = pixel_directions((256, 256), np.radians(50.0))
    image = np.where(rays[..., 2] > np.cos(np.radians(8.0)), 200, 0).astype(np.uint8)
    path = tmp_path / "earth.png"
    write_png(path, image)
    finder = houghCircles.HoughCircles()
    finder.filename = str(path)
    images = messaging.CameraImageMsg()
    finder.imageInMsg.subscribeTo(images)
    finder.expectedCircles = 1
    finder.cannyThresh, finder.voteThresh = 200, 25
    finder.houghMinDist, finder.houghMinRadius, finder.houghMaxRadius = 50, 10, 0
    finder.blurrSize, finder.dpValue, finder.noiseSF = 9, 1, 1.0
    finder.saveDir = str(tmp_path) + "/"
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("p").addTask(sim.CreateNewTask("t", macros.sec2nano(1)))
    sim.AddModelToTask("t", finder)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(0)
    sim.ExecuteSimulation()
    circles = finder.opnavCirclesOutMsg.read()
    assert circles.valid == 1, "houghCircles found no circle"
    assert circles.planetIds[0] == 2, f"houghCircles labels {circles.planetIds[0]}"
