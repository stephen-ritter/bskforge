"""Flight-software ephemerides: headings, ``planetNav`` errors, uploaded orbits."""

from __future__ import annotations

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

SUN = np.array([1.496e11, 0.0, 0.0])
ORBIT = {"type": "elements", "elements": {"a": 7.0e6, "e": 0.01, "i": 45.0}}


def run(doc: dict) -> dict:
    """Run ``doc`` and return its streams."""
    return ScenarioRunner(validate_scenario(doc)).run().frames


def columns(frame, name: str) -> np.ndarray:
    """The three components of ``name``, one row per sample."""
    return frame[[f"{name}[{i}]" for i in range(3)]].to_numpy(float)


def at(frame, name: str, times: np.ndarray) -> np.ndarray:
    """``name`` interpolated onto ``times``."""
    clock = frame["time"].to_numpy()
    return np.column_stack(
        [np.interp(times, clock, frame[f"{name}[{i}]"].to_numpy()) for i in range(3)]
    )


def test_a_heading_points_at_its_body_in_the_body_frame() -> None:
    """The sun heading of an unrotated vehicle is the inertial sun direction."""
    frames = run(
        {
            "simulation": {"duration": 60.0},
            "world": {"sun": {"position": list(SUN)}},
            "spacecraft": [{"name": "sc", "orbit": ORBIT, "headings": ["sun"]}],
        }
    )
    heading = columns(frames["sc.heading_sun"], "rHat_XB_B")[-1]
    position = columns(frames["sc.state"], "r_BN_N")[-1]
    expected = (SUN - position) / np.linalg.norm(SUN - position)
    assert np.allclose(heading, expected, atol=1e-9), f"heading {heading}"


def test_ephemeris_errors_stay_within_their_bound() -> None:
    """planetNav walks the sun's flight-software position within its bound."""
    doc = {
        "simulation": {"duration": 300.0},
        "world": {
            "sun": {"position": list(SUN)},
            "ephemeris_errors": [
                {"body": "sun", "position_sigma_m": 1e6, "position_bound_m": 1e7}
            ],
        },
        "spacecraft": [
            {
                "name": "sc",
                "orbit": ORBIT,
                "hub": {"inertia": {"ixx": 100.0, "iyy": 100.0, "izz": 100.0}},
                "fsw": {
                    "estimator": {"type": "simpleNav"},
                    "guidance": {"type": "locationPointing", "target_body": "sun"},
                    "control": {"type": "mrpFeedback"},
                },
            }
        ],
    }
    frames = run(doc)
    error = columns(frames["sun.ephemeris_estimate"], "r_BdyZero_N") - SUN
    assert np.abs(error).max() <= 1e7, f"largest error {np.abs(error).max():.3g} m"
    assert np.abs(error).max() > 1e5, "the estimate carries no error"


def uploaded(model: str, gravity: list[dict] | None = None, **fit: object) -> dict:
    """A scenario whose vehicle navigates on an uploaded fit of its orbit."""
    return {
        "simulation": {"duration": 6000.0, "dt": {"dynamics": 1.0, "fsw": 1.0}},
        "world": {"gravities": gravity or []},
        "spacecraft": [
            {
                "name": "sc",
                "orbit": ORBIT,
                "fsw": {
                    "ephemeris_nav": {"model": model} | fit,
                    "estimator": {"type": "simpleNav"},
                    "guidance": {"type": "hillPoint"},
                },
            }
        ],
    }


def fit_error(frames: dict) -> np.ndarray:
    """Distance between the uploaded ephemeris and the truth at each sample."""
    nav = frames["sc.ephemeris_nav"]
    times = nav["time"].to_numpy()
    truth = at(frames["sc.state"], "r_BN_N", times)
    return np.linalg.norm(columns(nav, "r_BN_N") - truth, axis=1)


@pytest.mark.parametrize(
    ("model", "coefficients", "tolerance"),
    [("chebyshev", 12, 1e-3), ("elements", 10, 1e-3)],
)
def test_an_uploaded_two_body_orbit_matches_a_two_body_truth(
    model: str, coefficients: int, tolerance: float
) -> None:
    """On point-mass gravity the fitted orbit and the truth agree to the millimetre."""
    frames = run(uploaded(model, coefficients=coefficients))
    worst = fit_error(frames).max()
    assert worst < tolerance, f"{model} fit is {worst:.3g} m from the truth"


def test_an_uploaded_orbit_parts_from_a_perturbed_truth() -> None:
    """With J2 acting the two-body prediction drifts tens of kilometres in an orbit."""
    gravity = [{"name": "earth", "central": True, "grav_order": 2}]
    error = fit_error(run(uploaded("chebyshev", gravity)))
    assert error[0] < 1e-3, f"the fit starts {error[0]:.3g} m off"
    assert 1e4 < error[-1] < 2e5, f"drift after an orbit {error[-1]:.3g} m"


@pytest.mark.parametrize(
    ("doc", "message"),
    [
        (
            uploaded("chebyshev", records=5),
            "chebyPosEphem holds up to 4 records of 13 coefficients",
        ),
        (
            uploaded("chebyshev")
            | {"world": {"spice": {"zero_base": "sun"}, "epoch": "2026-01-01"}},
            "ephemeris_nav fits the orbit about the central body",
        ),
    ],
    ids=["too-many-records", "origin-off-the-central-body"],
)
def test_an_uploaded_ephemeris_the_modules_cannot_hold_is_refused(
    doc: dict, message: str
) -> None:
    """Each refusal names the limit."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)
