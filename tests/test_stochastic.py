#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Random drag density and the choice of state integrator."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import macros

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU_EARTH = 3.986004418e14
R_LEO = 6378.1363e3 + 250e3


def leo(noise: dict | None = None, dt: float = 1.0, **simulation: Any) -> dict:
    """A vehicle in a 250 km circular orbit with exponential-atmosphere drag."""
    speed = math.sqrt(MU_EARTH / R_LEO)
    drag: dict[str, Any] = {"type": "drag", "area": 2.0, "drag_coeff": 2.2}
    if noise is not None:
        drag["density_noise"] = noise
    return {
        "simulation": {
            "duration": 600.0,
            "dt": {"dynamics": dt, "fsw": dt},
            **simulation,
        },
        "world": {"central_body": "earth"},
        "environment": {"atmosphere": {"type": "exponential"}},
        "spacecraft": [
            {
                "name": "sat",
                "hub": {"mass": 50.0},
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [R_LEO, 0, 0], "velocity": [0, speed, 0]},
                },
                "disturbances": [drag],
            }
        ],
    }


def final_position(doc: dict) -> np.ndarray:
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    state = frames["sat.state"]
    return state[[f"r_BN_N[{i}]" for i in range(3)]].to_numpy()[-1]


def correction_samples(noise: dict, seconds: float, every: float) -> np.ndarray:
    """The density correction state sampled every ``every`` seconds."""
    doc = leo(noise, dt=every, seed=7)
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    module = ctx.modules_by_tag["sat_densityNoise"]
    ctx.sim.InitializeSimulation()
    samples = []
    for step in range(1, int(seconds / every) + 1):
        ctx.sim.ConfigureStopTime(macros.sec2nano(step * every))
        ctx.sim.ExecuteSimulation()
        samples.append(module.getStateValue())
    return np.array(samples)


OU = {"type": "meanReverting", "std": 0.15, "time_constant": 60.0}


def test_a_seed_repeats_the_noisy_run_and_another_seed_does_not():
    first = final_position(leo(OU, seed=1))
    again = final_position(leo(OU, seed=1))
    other = final_position(leo(OU, seed=2))
    assert np.array_equal(first, again), f"expected {first} again, saw {again}"
    assert not np.array_equal(first, other), "expected seed 2 to change the run"


def test_density_noise_moves_the_orbit_off_the_noiseless_one():
    quiet = final_position(leo())
    noisy = final_position(leo(OU, seed=1))
    shift = np.linalg.norm(noisy - quiet)
    assert 1e-3 < shift < 1e3, f"expected a shift of mm to km, saw {shift:.3g} m"


@pytest.mark.parametrize(
    ("noise", "mean"),
    [(OU, 0.0), ({"type": "igbm", "std": 0.15, "time_constant": 60.0}, 0.0)],
)
def test_the_density_correction_has_its_stationary_statistics(noise, mean):
    """Over 100 correlation times the correction averages ``mean`` with std 0.15."""
    samples = correction_samples(noise, seconds=6000.0, every=10.0)
    assert abs(samples.mean() - mean) < 0.05, (
        f"expected mean {mean}, saw {samples.mean():.3f}"
    )
    assert samples.std() == pytest.approx(0.15, rel=0.3), (
        f"expected std 0.15, saw {samples.std():.3f}"
    )


def test_igbm_keeps_the_density_factor_positive():
    big = {"type": "igbm", "std": 0.8, "time_constant": 60.0}
    samples = correction_samples(big, seconds=3000.0, every=10.0)
    assert (1 + samples > 0).all(), f"expected 1 + delta > 0, saw {samples.min()}"


def orbit_energy_error(integrator: str) -> float:
    """Relative energy drift over 600 s at a 20 s step, without drag."""
    doc = leo(dt=20.0, integrator=integrator)
    doc["spacecraft"][0]["disturbances"] = []
    frames = ScenarioRunner(validate_scenario(doc)).run().frames
    state = frames["sat.state"]
    r = np.linalg.norm(state[[f"r_BN_N[{i}]" for i in range(3)]].to_numpy(), axis=1)
    v = np.linalg.norm(state[[f"v_BN_N[{i}]" for i in range(3)]].to_numpy(), axis=1)
    energy = v**2 / 2 - MU_EARTH / r
    return float(abs(energy[-1] - energy[0]) / abs(energy[0]))


def test_the_chosen_integrator_sets_the_accuracy():
    """Euler drifts orders of magnitude more than RK4, and RKF78 least of all."""
    euler, rk4, rkf78 = (orbit_energy_error(n) for n in ("euler", "rk4", "rkf78"))
    assert euler > 100 * rk4, f"expected Euler far worse: {euler:.2e} vs {rk4:.2e}"
    assert rkf78 <= rk4, f"expected RKF78 no worse: {rkf78:.2e} vs {rk4:.2e}"


def test_density_noise_refusals():
    """Each conflicting setup is refused with the reason."""
    with pytest.raises(ConfigError, match="mean sets the igbm"):
        validate_scenario(leo({**OU, "mean": 1.0}))
    with pytest.raises(ConfigError, match="leave it unset"):
        validate_scenario(leo(OU, integrator="rk4"))
    doc = leo()
    doc["spacecraft"][0]["disturbances"] = [
        {
            "type": "drag",
            "model": "faceted",
            "facets": [{"area": 1.0, "normal_B": [1, 0, 0]}],
            "density_noise": OU,
        }
    ]
    with pytest.raises(ConfigError, match="cannonball drag"):
        validate_scenario(doc)
