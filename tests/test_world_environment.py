#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Tabular atmospheres, space weather, wind, flux, albedo and custom-body gravity."""

from __future__ import annotations

import math
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import macros, orbitalMotion

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU_EARTH = 3.986004418e14
R_LEO = 6378.1363e3 + 300e3
EPOCH = "2026-03-20 12:00:00.0 TDB"


def leo(**environment: Any) -> dict:
    """One vehicle in a 300 km circular orbit on the sunlit side, 20 s long."""
    speed = math.sqrt(MU_EARTH / R_LEO)
    return {
        "simulation": {"duration": 20.0, "dt": {"dynamics": 1.0, "fsw": 1.0}},
        "world": {"central_body": "earth", "sun": {"position": [1.496e11, 0, 0]}},
        "environment": environment,
        "spacecraft": [
            {
                "name": "sat",
                "hub": {"mass": 100.0},
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [R_LEO, 0, 0], "velocity": [0, speed, 0]},
                },
            }
        ],
    }


def run(doc: dict, path: Path | None = None) -> dict[str, Any]:
    """Run ``doc`` (written to ``path`` when it names files) and return its frames."""
    config = validate_scenario(doc, str(path) if path else "<dict>")
    return ScenarioRunner(config).run().frames


def fly(ctx: Any, seconds: float) -> None:
    """Initialize ``ctx`` and run it for ``seconds``."""
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(macros.sec2nano(seconds))
    ctx.sim.ExecuteSimulation()


def last(frames: dict[str, Any], stream: str, field: str) -> float:
    """The final value of ``field`` in ``stream``."""
    return float(frames[stream][field].iloc[-1])


# --- atmosphere ----------------------------------------------------------------
def drag(doc: dict) -> dict:
    """Give the vehicle a drag disturbance."""
    doc["spacecraft"][0]["disturbances"] = [
        {"type": "drag", "area": 2.0, "drag_coeff": 2.2}
    ]
    return doc


def density(doc: dict) -> float:
    """The density the vehicle's atmosphere reports at the end of the run."""
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    atmosphere = next(
        m for tag, m in ctx.modules_by_tag.items() if tag.startswith("earth_")
    )
    fly(ctx, 20.0)
    return float(atmosphere.envOutMsgs[0].read().neutralDensity)


def test_a_tabular_atmosphere_interpolates_its_inline_profile() -> None:
    """Halfway between two altitudes the density is halfway between theirs."""
    profile = {
        "type": "tabular",
        "altitude_m": [200e3, 400e3],
        "density": [2e-10, 4e-12],
        "temperature_K": [800.0, 1000.0],
    }
    rho = density(drag(leo(atmosphere=profile)))
    expected = 2e-10 + (4e-12 - 2e-10) * (R_LEO - 6378.1363e3 - 200e3) / 200e3
    assert rho == pytest.approx(expected, rel=1e-3), f"density {rho:g}"


def test_a_tabular_atmosphere_reads_a_support_data_table() -> None:
    """The NRLMSISE-00 nominal table gives a 300 km density near 2e-11 kg/m^3."""
    rho = density(
        drag(leo(atmosphere={"type": "tabular", "table": "NRLMSISE00Nominal"}))
    )
    assert 5e-12 < rho < 1e-10, f"density {rho:g} kg/m^3 at 300 km"


@pytest.mark.parametrize(
    ("atmosphere", "message"),
    [
        ({"type": "tabular"}, "names a table, or gives"),
        (
            {"type": "tabular", "table": "EarthGRAMNominal", "density": [1.0]},
            "names a table, or gives",
        ),
        (
            {"type": "tabular", "table": "NeptuneGRAMNominal"},
            "unknown atmosphere table",
        ),
        (
            {
                "type": "tabular",
                "altitude_m": [2.0, 1.0],
                "density": [1.0, 1.0],
                "temperature_K": [1.0, 1.0],
            },
            "must rise",
        ),
        (
            {"type": "exponential", "table": "EarthGRAMNominal"},
            "belong to type tabular",
        ),
        ({"type": "exponential", "space_weather_file": "sw.csv"}, "feeds type msis"),
        (
            {"type": "msis", "ap": 10.0, "space_weather_file": "sw.csv"},
            "ap and space_weather_file",
        ),
    ],
)
def test_an_atmosphere_it_cannot_build_is_refused(
    atmosphere: dict, message: str
) -> None:
    """Each refusal names what is wrong."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(leo(atmosphere=atmosphere))


def weather_file(path: Path, ap: float, f107: float) -> Path:
    """A CelesTrak-style space-weather CSV, constant around the epoch."""
    header = "DATE,AP1,AP2,AP3,AP4,AP5,AP6,AP7,AP8,AP_AVG,F10.7_OBS,F10.7_OBS_CENTER81"
    rows = [header]
    for day in range(14, 25):
        values = ",".join([f"{ap:g}"] * 9 + [f"{f107:g}", f"{f107:g}"])
        rows.append(f"2026-03-{day:02d},{values}")
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    return path


def msis(doc: dict) -> dict:
    """Set the scenario epoch, so MSIS and the space-weather file share a date."""
    doc["world"]["epoch"] = EPOCH
    return doc


def test_msis_reads_its_space_weather_from_a_file(tmp_path: Path) -> None:
    """A constant file matches the same constant Ap and F10.7; a storm thickens air."""
    quiet = weather_file(tmp_path / "quiet.csv", 4.0, 150.0)
    storm = weather_file(tmp_path / "storm.csv", 200.0, 250.0)
    fixed = density(msis(leo(atmosphere={"type": "msis", "ap": 4.0, "f107": 150.0})))
    from_file = density(
        msis(leo(atmosphere={"type": "msis", "space_weather_file": str(quiet)}))
    )
    stormy = density(
        msis(leo(atmosphere={"type": "msis", "space_weather_file": str(storm)}))
    )
    assert from_file == pytest.approx(fixed, rel=1e-9), (
        f"file {from_file:g}, fixed {fixed:g}"
    )
    assert stormy > 2.0 * from_file, f"storm {stormy:g}, quiet {from_file:g}"


def test_corotating_air_moves_with_the_earth() -> None:
    """The drag effector's wind is the Earth's spin crossed with the position."""
    doc = drag(leo(atmosphere={"type": "exponential", "wind": "corotating"}))
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    effector = ctx.modules_by_tag["sat_drag"]
    fly(ctx, 20.0)
    wind = np.asarray(effector.windVelInMsg().v_air_N)
    r = np.asarray(ctx.bundles["sat"].sc.scStateOutMsg.read().r_BN_N)
    expected = np.cross([0.0, 0.0, 7.2921159e-5], r)
    assert np.allclose(wind, expected, atol=1e-6), f"wind {wind}, expected {expected}"


# --- radiation at the vehicle --------------------------------------------------
def test_solar_flux_is_one_solar_constant_at_one_au() -> None:
    """At 1 AU in sunlight the stream reads about 1361 W/m^2."""
    frames = run(leo(solar_flux={}))
    flux = last(frames, "sat.solar_flux", "flux")
    assert flux == pytest.approx(1361.0, rel=0.01), f"flux {flux:g} W/m^2"


def test_solar_flux_drops_to_zero_in_the_earths_shadow() -> None:
    """With an eclipse model, a vehicle behind the Earth sees no flux."""
    doc = leo(solar_flux={}, eclipse={"type": "penumbra"})
    doc["world"]["sun"]["position"] = [-1.496e11, 0, 0]
    flux = last(run(doc), "sat.solar_flux", "flux")
    assert flux == pytest.approx(0.0, abs=1e-6), f"flux {flux:g} W/m^2 in shadow"


def test_earth_radiation_reports_albedo_and_infrared() -> None:
    """Over the sunlit Earth at 300 km both fluxes are hundreds of W/m^2."""
    frames = run(leo(earth_radiation={}))
    infrared = last(frames, "sat.earth_radiation", "irFlux")
    reflected = last(frames, "sat.earth_radiation", "albedoFlux")
    assert 150.0 < infrared < 400.0, f"infrared {infrared:g} W/m^2"
    assert 50.0 < reflected < 1000.0, f"albedo {reflected:g} W/m^2"


def css_toward_earth(doc: dict) -> dict:
    """A coarse sun sensor facing the Earth below the vehicle."""
    doc["spacecraft"][0]["sensors"] = [
        {"type": "coarseSunSensor", "name": "nadir", "boresight_B": [-1.0, 0, 0]}
    ]
    return doc


def css_reading(doc: dict) -> float:
    """The Earth-facing sensor's last output."""
    ctx = ScenarioRunner(validate_scenario(doc)).build().context
    sensor = ctx.modules_by_tag["sat_nadir"]
    fly(ctx, 20.0)
    return float(sensor.cssDataOutMsg.read().OutputData)


def test_albedo_lights_a_sun_sensor_facing_the_earth() -> None:
    """Facing away from the Sun, the sensor reads only the Earth's reflected light."""
    dark = css_reading(css_toward_earth(leo()))
    lit = css_reading(css_toward_earth(leo(albedo={"type": "average", "average": 0.3})))
    mapped = css_reading(
        css_toward_earth(
            leo(albedo={"type": "map", "map": "Earth_ALB_2018_CERES_All_1x1"})
        )
    )
    assert dark == pytest.approx(0.0, abs=1e-9), f"no albedo reads {dark:g}"
    assert lit > 0.05, f"albedo 0.3 reads {lit:g}"
    assert mapped > 0.05, f"the CERES map reads {mapped:g}"


def test_albedo_without_a_sun_sensor_is_refused() -> None:
    """Albedo feeds coarse sun sensors; a vehicle without one cannot use it."""
    from bskforge.errors import BuildError

    with pytest.raises(BuildError, match="it has none"):
        ScenarioRunner(validate_scenario(leo(albedo={}))).build()


# --- custom bodies -------------------------------------------------------------
EROS_MU = 4.46275472004e5
EROS_PERIOD_S = 5.27 * 3600.0


def eros(**body: Any) -> dict:
    """A vehicle 34 km from a spinning Eros drawn by its polyhedral shape."""
    speed = math.sqrt(EROS_MU / 34e3)
    eros_body = {
        "name": "eros",
        "type": "custom",
        "central": True,
        "mu": EROS_MU,
        "radius": 16e3,
        "polyhedral": "eros007790",
        "rotation": {"ra_deg": 11.369, "dec_deg": 17.227, "period_s": EROS_PERIOD_S},
    }
    eros_body.update(body)
    return {
        "simulation": {"duration": 600.0, "dt": {"dynamics": 1.0, "fsw": 1.0}},
        "world": {"central_body": "eros", "gravities": [eros_body]},
        "spacecraft": [
            {
                "name": "probe",
                "hub": {"mass": 500.0},
                "orbit": {
                    "type": "rv",
                    "rv": {"position": [34e3, 0, 0], "velocity": [0, speed, 0]},
                },
            }
        ],
    }


def test_a_probe_orbits_a_spinning_polyhedral_asteroid() -> None:
    """Eros spins about its pole once per 5.27 h; the probe stays near 34 km."""
    ctx = ScenarioRunner(validate_scenario(eros())).build().context
    ephemeris = ctx.modules_by_tag["planetEphemeris"]
    fly(ctx, 1.0)
    first = np.array(ephemeris.planetOutMsgs[0].read().J20002Pfix)
    ctx.sim.ConfigureStopTime(macros.sec2nano(601.0))
    ctx.sim.ExecuteSimulation()
    state = ephemeris.planetOutMsgs[0].read()
    turned = np.array(state.J20002Pfix) @ first.T
    angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(turned) - 1) / 2))))
    assert angle == pytest.approx(600.0 / EROS_PERIOD_S * 360.0, abs=0.05), (
        f"Eros turned {angle:.3f} deg in 600 s"
    )
    assert np.allclose(state.PositionVector, 0.0), "the central asteroid moved"
    r = np.linalg.norm(ctx.bundles["probe"].sc.scStateOutMsg.read().r_BN_N)
    assert 33e3 < r < 35e3, f"probe at {r / 1e3:.2f} km"


def test_the_sun_follows_a_central_body_on_its_own_orbit() -> None:
    """With Eros at perihelion, the Sun sits a(1 - e) away, opposite Eros."""
    orbit = {"a": 1.4583 * orbitalMotion.AU * 1000.0, "e": 0.2227, "f_deg": 0.0}
    ctx = ScenarioRunner(validate_scenario(eros(orbit=orbit))).build().context
    fly(ctx, 0.0)
    sun = np.array(ctx.ensure_sun_msg().read().PositionVector)
    expected = orbit["a"] * (1.0 - orbit["e"])
    assert np.linalg.norm(sun) == pytest.approx(expected, rel=1e-9), (
        f"Sun {np.linalg.norm(sun):.6g} m away, expected {expected:.6g} m"
    )
    assert sun[0] < 0.0, f"the Sun is not opposite Eros: {sun}"


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda d: d["world"]["gravities"][0].update(grav_order=4), "not both"),
        (
            lambda d: d["world"].update(
                gravities=[{"name": "earth", "polyhedral": "eros007790"}],
                central_body="earth",
            ),
            "apply to a custom body",
        ),
        (
            lambda d: d["world"].update(spice={"enabled": True}, epoch=EPOCH),
            "planetEphemeris, which runs without",
        ),
        (
            lambda d: d["world"]["gravities"].append(
                {
                    "name": "moonlet",
                    "type": "custom",
                    "mu": 1.0,
                    "orbit": {"a": 1.5e11},
                }
            ),
            "central body 'eros' needs an orbit too",
        ),
        (
            lambda d: d["world"]["gravities"][0]["rotation"].update(period_s=0.0),
            "must not be zero",
        ),
    ],
)
def test_a_custom_body_the_world_cannot_place_is_refused(
    change: Callable[[dict], None], message: str
) -> None:
    """Shape, orbit and spin belong to custom bodies flown without SPICE."""
    doc = eros()
    change(doc)
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)
