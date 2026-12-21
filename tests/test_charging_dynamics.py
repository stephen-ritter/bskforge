"""Integrated potentials: ``spacecraftChargingDynamics`` on fixed or faceted areas."""

from __future__ import annotations

import math

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

GEO = 42164e3
SPEED = math.sqrt(3.986004418e14 / GEO)
CUBE = [
    {"area": 4.0, "normal_B": normal}
    for normal in ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1])
]


def vehicle(name: str, offset: float, charging: dict, **extra: object) -> dict:
    """A 500 kg vehicle at GEO, ``offset`` metres outward."""
    return {
        "name": name,
        "hub": {"mass": 500.0, "inertia": {"ixx": 100, "iyy": 100, "izz": 100}},
        "orbit": {
            "type": "rv",
            "rv": {"position": [GEO + offset, 0, 0], "velocity": [0, SPEED, 0]},
        },
        "charging": charging,
        **extra,
    }


def servicer(**charging: object) -> dict:
    """A 3 m sphere with fixed areas."""
    return vehicle(
        "servicer",
        0.0,
        {
            "spheres": [{"radius": 3.0}],
            "potential": "dynamic",
            "surface_area": 4 * math.pi * 9,
            "sunlit_area": math.pi * 9,
        }
        | charging,
    )


def target(**extra: object) -> dict:
    """A 2 m cube 15 m out, its areas from its six faces."""
    return vehicle(
        "target",
        15.0,
        {"spheres": [{"radius": 2.0}], "potential": "dynamic"},
        **({"surface": {"facets": CUBE}} | extra),
    )


def run(spacecraft: list[dict], duration: float = 2.0) -> dict:
    """Run the pair at a 1 ms step: the potentials settle in milliseconds."""
    doc = {
        "simulation": {"duration": duration, "dt": {"dynamics": 0.001, "fsw": 0.01}},
        "world": {"sun": {"position": [1.496e11, 0.0, 0.0]}},
        "spacecraft": spacecraft,
    }
    return ScenarioRunner(validate_scenario(doc)).run().frames


def final(frames: dict, stream: str, column: str) -> float:
    """The last sample of one column."""
    return float(frames[stream][column].iloc[-1])


def test_potentials_settle_where_the_currents_balance() -> None:
    """Each potential settles, and the target's currents sum to zero there."""
    frames = run([servicer(), target()])
    for name in ("servicer", "target"):
        volts = frames[f"{name}.potential"]["voltage"].to_numpy()
        assert abs(volts[-1] - volts[len(volts) // 2]) < 0.05, f"{name} still moving"
    currents = [
        final(frames, f"target.{stream}", "current")
        for stream in (
            "photoelectric_current",
            "plasma_electron_current",
            "plasma_ion_current",
        )
    ]
    assert abs(sum(currents)) < 1e-3 * max(abs(c) for c in currents), currents
    assert final(frames, "target.potential", "voltage") > 0.0, (
        "the sunlit target charges positive as it sheds photoelectrons"
    )


def test_an_electron_beam_charges_the_target_to_the_beam_energy() -> None:
    """A 10 keV beam drives the target near -10 kV, where the beam no longer lands."""
    beam = {"energy_eV": 10000.0, "current_A": 250e-6, "alpha": 0.5}
    frames = run([servicer(beam=beam), target()])
    volts = final(frames, "target.potential", "voltage")
    assert -10100.0 < volts < -9500.0, f"target at {volts:.0f} V"
    assert abs(final(frames, "target.beam_current", "current")) < 1e-6
    force = frames["target.electrostatic_force"].iloc[-1].to_numpy()[1:4]
    assert np.linalg.norm(force) > 1e-6, f"electrostatic force {force}"


def test_faceted_areas_follow_the_sun_and_the_turning_facets() -> None:
    """The cube shows one face to the Sun; a turning panel's sunlit area cycles."""
    panel = {
        "name": "panel",
        "type": "spinningBodyOneDOF",
        "axis": {
            "mass_kg": 1.0,
            "inertia_kg_m2": [0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1],
            "axis_S": [0.0, 0.0, 1.0],
            "angle_rate_init_dps": 10.0,
        },
    }
    turning = {"area": 2.0, "normal_B": [1, 0, 0], "body": "panel", "axis_B": [0, 0, 1]}
    spinner = target(bodies=[panel])
    spinner["surface"]["facets"] = [*CUBE, turning]
    frames = run([servicer(), spinner], duration=36.0)
    surface = frames["target.surface_area"]["area"].to_numpy()
    sunlit = frames["target.sunlit_area"]["area"].to_numpy()
    assert np.allclose(surface[1:], 26.0), f"surface {surface[1]}"
    assert sunlit[1:].min() == pytest.approx(4.0, abs=1e-3), "the cube shows one face"
    assert sunlit.max() == pytest.approx(6.0, abs=0.05), "the panel faces the Sun once"


@pytest.mark.parametrize(
    ("spacecraft", "message"),
    [
        (
            [servicer(), target(), servicer() | {"name": "third"}],
            "integrates one pair",
        ),
        (
            [
                servicer(beam={"energy_eV": 1e3, "current_A": 1e-4}),
                target()
                | {
                    "charging": target()["charging"]
                    | {"beam": {"energy_eV": 1e3, "current_A": 1e-4}}
                },
            ],
            "one vehicle of the pair fires a beam",
        ),
        (
            [servicer(surface_area=None), target()],
            "takes surface_area and sunlit_area together",
        ),
        (
            [servicer(surface_area=None, sunlit_area=None), target()],
            r"or a \[spacecraft.surface\]",
        ),
        (
            [
                servicer(),
                target(
                    surface={
                        "facets": [{**CUBE[0], "body": "arm", "axis_B": [0, 0, 1]}]
                    }
                ),
            ],
            "facet body 'arm' is not one of its spinningBodyOneDOF bodies",
        ),
    ],
    ids=["three-vehicles", "two-beams", "one-area", "no-areas", "unknown-hinge"],
)
def test_a_dynamic_pair_the_model_cannot_integrate_is_refused(
    spacecraft: list[dict], message: str
) -> None:
    """Each refusal names what is wrong."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario({"spacecraft": spacecraft})
