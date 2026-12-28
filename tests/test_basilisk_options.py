#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Orbits from OMM files, midpoint environments, optics, glare and planner choices."""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from Basilisk.utilities import ommHandling, orbitalMotion

from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU = 3.986004418e14
R_EARTH = 6378136.6
LEO = R_EARTH + 500e3
AU = 1.495978707e11
DATA = Path(__file__).parent / "data"
OMM = str(DATA / "two_objects.kvn")
OMM_EPOCH = "2026-09-24 00:00:00.0 UTC"


def craft(name: str, position: list[float], velocity: list[float], **more: Any) -> dict:
    return {
        "name": name,
        "hub": {"mass": 100.0, "inertia": {"ixx": 10.0, "iyy": 10.0, "izz": 10.0}},
        "orbit": {"type": "rv", "rv": {"position": position, "velocity": velocity}},
        **more,
    }


def circular(name: str, radius: float, angle_deg: float = 0.0, **more: Any) -> dict:
    """An equatorial circular orbit, ``angle_deg`` along it from +x."""
    angle, speed = math.radians(angle_deg), math.sqrt(MU / radius)
    return craft(
        name,
        [radius * math.cos(angle), radius * math.sin(angle), 0.0],
        [-speed * math.sin(angle), speed * math.cos(angle), 0.0],
        **more,
    )


def scenario(*vehicles: dict, duration: float = 10.0, dt: float = 1.0, **root) -> dict:
    simulation = {"duration": duration, "dt": {"dynamics": dt, "fsw": dt}}
    simulation.update(root.pop("simulation", {}))
    return {
        "simulation": simulation,
        "world": {"central_body": "earth", **root.pop("world", {})},
        "spacecraft": list(vehicles),
        **root,
    }


def run(doc: dict) -> dict[str, Any]:
    return ScenarioRunner(validate_scenario(doc)).run().frames


def build(doc: dict) -> Any:
    return ScenarioRunner(validate_scenario(doc)).build().context


def vectors(frame: Any, name: str) -> np.ndarray:
    return frame[[f"{name}[{i}]" for i in range(3)]].to_numpy(float)


# --- omm orbits ---------------------------------------------------------------
def from_omm(epoch: str | None = OMM_EPOCH, **orbit: Any) -> dict:
    vehicle = craft("sat", [0, 0, 0], [0, 0, 0])
    vehicle["orbit"] = {"type": "omm", "file": OMM, **orbit}
    return scenario(vehicle, world={"epoch": epoch} if epoch else {})


@pytest.mark.parametrize(
    "pick", [{"norad_id": "999000002"}, {"object_name": "DEMO ECCENTRIC"}]
)
def test_an_omm_record_sets_the_starting_state(pick: dict) -> None:
    """The vehicle starts on the picked record's osculating state."""
    record = ommHandling.satOmm2elem(OMM)[1]
    r, v = orbitalMotion.elem2rv(orbitalMotion.MU_EARTH * 1e9, record.oe)
    hub = build(from_omm(**pick)).bundles["sat"].sc.hub
    assert np.allclose(np.ravel(hub.r_CN_NInit), r, atol=1e-6), f"position {r}"
    assert np.allclose(np.ravel(hub.v_CN_NInit), v, atol=1e-9), f"velocity {v}"


@pytest.mark.parametrize(
    ("doc", "message"),
    [
        (from_omm(), "2 records"),
        (from_omm(norad_id="5"), "0 records"),
        (from_omm(epoch=None, norad_id="999000001"), "2026-09-24 00:00:00.000000 UTC"),
        (
            from_omm(epoch="2026-09-25 00:00:00.0 UTC", norad_id="999000001"),
            "the scenario starts at 2026-09-25",
        ),
        (from_omm(file="missing.kvn"), "'missing.kvn' not found"),
        (from_omm(file=str(DATA / "mujoco_arm.xml")), "cannot read the omm orbit"),
    ],
)
def test_an_omm_orbit_that_names_no_single_state_is_refused(doc, message) -> None:
    with pytest.raises(BuildError, match=re.escape(message)):
        build(doc)


def test_an_omm_orbit_takes_one_selector() -> None:
    with pytest.raises(ConfigError, match="norad_id or object_name, not both"):
        validate_scenario(from_omm(norad_id="1", object_name="A"))


# --- environment --------------------------------------------------------------
def dragged(dt: float, midpoint: bool) -> np.ndarray:
    """Final position after a pass through a 150 km perigee."""
    perigee, apogee = R_EARTH + 150e3, R_EARTH + 1500e3
    a = (perigee + apogee) / 2
    speed = math.sqrt(MU * (2 / apogee - 1 / a))
    vehicle = craft("sat", [apogee, 0, 0], [0, speed, 0])
    vehicle["disturbances"] = [{"type": "drag", "area": 10.0, "drag_coeff": 2.2}]
    doc = scenario(
        vehicle,
        duration=6000.0,
        dt=dt,
        environment={"atmosphere": {"type": "exponential", "midpoint": midpoint}},
    )
    return vectors(run(doc)["sat.state"], "r_BN_N")[-1]


def test_a_midpoint_atmosphere_cuts_drags_step_error() -> None:
    """At 1 s steps the midpoint density lands closer to a 0.5 s run."""
    truth = dragged(0.5, midpoint=True)
    start = np.linalg.norm(dragged(1.0, midpoint=False) - truth)
    middle = np.linalg.norm(dragged(1.0, midpoint=True) - truth)
    assert middle < 0.3 * start, f"{middle:.0f} m off at midpoint, {start:.0f} at start"


def density(position: list[float], **atmosphere: Any) -> float:
    speed = math.sqrt(MU / np.linalg.norm(position))
    vehicle = craft("sat", position, [0, speed, 0])
    vehicle["disturbances"] = [{"type": "drag", "area": 1.0, "drag_coeff": 2.2}]
    world = {"epoch": "2026-11-03 00:00:00.0 UTC"}
    ctx = build(scenario(vehicle, world=world, environment={"atmosphere": atmosphere}))
    module = next(
        m
        for tag, m in ctx.modules_by_tag.items()
        if tag in ("earth_expoAtmo", "earth_msis")
    )
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(int(2e9))
    ctx.sim.ExecuteSimulation()
    return float(module.envOutMsgs[0].read().neutralDensity)


def test_an_oblate_atmosphere_thins_over_the_pole() -> None:
    """The pole is 21 km closer in, so the same radius sits higher above it."""
    pole, equator = [0.0, 0.0, LEO], [LEO, 0.0, 0.0]
    ratio = density(pole, type="exponential", oblate=True) / density(
        pole, type="exponential"
    )
    # One scale height is 8.5 km in Basilisk's Earth preset.
    assert ratio == pytest.approx(math.exp(-21.38e3 / 8.5e3), rel=0.1), f"{ratio:g}"
    same = density(equator, type="exponential", oblate=True) / density(
        equator, type="exponential"
    )
    assert same == pytest.approx(1.0, rel=1e-3), f"equator changed by {same:g}"


def test_apparent_solar_time_moves_the_msis_bulge() -> None:
    """Early November the Sun runs 16 minutes ahead of the mean, shifting density."""
    place = [0.0, LEO, 0.0]
    mean = density(place, type="msis")
    apparent = density(place, type="msis", solar_time="apparent")
    assert apparent != pytest.approx(mean, rel=1e-4, abs=0), f"density stayed {mean:g}"
    assert apparent == pytest.approx(mean, rel=0.2, abs=0), f"{apparent:g}"


def test_ap_history_reads_the_three_hourly_values(tmp_path: Path) -> None:
    """A storm in the 3-hourly Ap raises density though the daily mean is calm."""
    head = "DATE,AP1,AP2,AP3,AP4,AP5,AP6,AP7,AP8,AP_AVG,F10.7_OBS,F10.7_OBS_CENTER81"
    rows = [
        f"2026-{month:02d}-{day:02d},{'200,' * 8}4,150,150"
        for month, day in [(10, d) for d in range(25, 32)]
        + [(11, d) for d in range(1, 10)]
    ]
    path = tmp_path / "sw.csv"
    path.write_text("\n".join([head, *rows]) + "\n", encoding="utf-8")
    place = {"type": "msis", "space_weather_file": str(path)}
    daily = density([0.0, LEO, 0.0], **place)
    history = density([0.0, LEO, 0.0], ap_history=True, **place)
    assert history > 1.3 * daily, f"{history:g} with history, {daily:g} daily"


@pytest.mark.parametrize(
    ("atmosphere", "message"),
    [
        ({"type": "msis", "ap_history": True}, "space_weather_file; name one"),
        ({"type": "exponential", "solar_time": "apparent"}, "belongs to type msis"),
    ],
)
def test_msis_options_without_their_input_are_refused(atmosphere, message) -> None:
    doc = scenario(circular("sat", LEO), environment={"atmosphere": atmosphere})
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)


# --- ground optics --------------------------------------------------------------
def observatory(sun: list[float], angle_deg: float = 5.0, **station: Any) -> dict:
    site = {"name": "site", "lat": 0.0, "long": 0.0, "optical": {}, **station}
    return scenario(
        circular("sat", R_EARTH + 2000e3, angle_deg, ground_stations=["site"]),
        duration=60.0,
        ground_station=[site],
        world={"sun": {"position": sun}},
    )


#: The Sun 20 deg below the horizon of a station on +x.
DUSK = [-AU * math.sin(math.radians(20)), -AU * math.cos(math.radians(20)), 0.0]


@pytest.mark.parametrize(
    ("sun", "angle_deg", "sees"),
    [
        (DUSK, 5.0, 1),
        ([AU, 0.0, 0.0], 5.0, 0),
        ([-AU, 0.0, 0.0], 5.0, 0),
    ],
    ids=["dusk", "noon", "vehicle in shadow"],
)
def test_a_station_sees_a_sunlit_vehicle_from_the_dark(sun, angle_deg, sees) -> None:
    frame = run(observatory(sun, angle_deg))["gs_site.sat.optical"]
    status = frame["deviceStatus"].to_numpy()[2:]
    assert (status == sees).all(), f"expected {sees} throughout, saw {set(status)}"


def test_a_telescope_slews_to_its_target_and_follows_it() -> None:
    """The mount ends on the access module's azimuth and elevation."""
    doc = observatory(DUSK, telescope={"target": "sat"})
    frames = run(doc)
    access = frames["gs_site.sat.access"].iloc[-1]
    azimuth = frames["gs_site.telescope_azimuth"]["theta"].to_numpy()
    elevation = frames["gs_site.telescope_elevation"]["theta"].to_numpy()
    assert azimuth[0] == 0.0, f"started at {azimuth[0]}"
    assert elevation[-1] == pytest.approx(access["elevation"], abs=2e-3)
    off = math.remainder(azimuth[-1] - access["azimuth"], 2 * math.pi)
    assert abs(off) < 2e-3, f"azimuth off by {off} rad"
    fastest = np.abs(np.diff(elevation)).max()
    assert fastest <= math.radians(5.0) + 1e-9, f"moved {fastest} rad in 1 s"


@pytest.mark.parametrize(
    ("station", "message"),
    [
        ({"telescope": {"target": "sat"}, "optical": None}, "add [ground_station.opt"),
        ({"telescope": {"target": "other"}}, "telescope target 'other'"),
        (
            {"telescope": {"target": "sat", "initial_deg": [200.0, 0.0]}},
            "azimuth starts at 200 deg",
        ),
    ],
)
def test_a_telescope_that_cannot_track_is_refused(station, message) -> None:
    with pytest.raises(ConfigError, match=re.escape(message)):
        validate_scenario(observatory(DUSK, **station))


# --- vehicle access ---------------------------------------------------------------
def inspection(**access: Any) -> float:
    """Whether ``eye`` sees ``other`` 200 m out along +x, the Sun along +x too."""
    speed = math.sqrt(MU / LEO)
    eye = craft("eye", [LEO, 0, 0], [0, speed, 0])
    other = craft("other", [LEO + 200.0, 0, 0], [0, speed, 0])
    eye["vehicle_access"] = [
        {
            "vehicles": ["other"],
            "boresight_B": [1.0, 0.0, 0.0],
            "half_angle_deg": 90.0,
            **access,
        }
    ]
    doc = scenario(eye, other, world={"sun": {"position": [AU, 0.0, 0.0]}})
    return float(run(doc)["eye.access.other"]["hasAccess"].iloc[-1])


def test_glare_off_a_surface_refuses_access() -> None:
    """The Sun's reflection off a +x face points back along +x at the viewer."""
    assert inspection() == 1
    assert inspection(avoid_glare=True) == 0
    tilted = [math.cos(math.radians(40)), math.sin(math.radians(40)), 0.0]
    assert inspection(avoid_glare=True, boresight_B=tilted) == 1


def test_a_view_angle_limits_access() -> None:
    """The other vehicle is 40 deg off the tilted normal."""
    tilted = [math.cos(math.radians(40)), math.sin(math.radians(40)), 0.0]
    assert inspection(boresight_B=tilted, max_view_angle_deg=45.0) == 1
    assert inspection(boresight_B=tilted, max_view_angle_deg=35.0) == 0


def test_a_view_angle_needs_a_surface_normal() -> None:
    eye = circular("eye", LEO)
    eye["vehicle_access"] = [{"vehicles": ["other"], "avoid_glare": True}]
    with pytest.raises(ConfigError, match="surface normal, which is unset"):
        validate_scenario(scenario(eye, circular("other", LEO, 1.0)))


# --- formations -------------------------------------------------------------------
def barycenter(averaging: str) -> np.ndarray:
    doc = scenario(
        circular("a", LEO, -20.0),
        circular("b", LEO, 20.0),
        formations=[{"name": "pair", "members": ["a", "b"], "averaging": averaging}],
    )
    return vectors(run(doc)["pair.barycenter"], "r_BN_N")[-1]


def test_averaged_elements_put_the_barycenter_on_the_orbit() -> None:
    """Averaging positions cuts the chord; averaging elements stays on the circle."""
    chord = np.linalg.norm(barycenter("cartesian"))
    orbit = np.linalg.norm(barycenter("equinoctial_prograde"))
    assert chord == pytest.approx(LEO * math.cos(math.radians(20)), rel=1e-4)
    assert orbit == pytest.approx(LEO, rel=1e-4), f"radius {orbit:g}"


def test_an_arc_approach_circles_the_target_and_holds() -> None:
    """The chaser leaves +y, is 50 m out half way round and holds at -10 m."""
    speed = math.sqrt(MU / LEO)
    chaser = craft("chaser", [LEO, 50.0, 0.0], [0, speed, 0])
    chaser["fsw"] = {
        "translation": {
            "type": "inertialCartFeedback",
            "target": "target",
            "approach": {
                "radius_m": 50.0,
                "blend_y_m": -40.0,
                "hold_y_m": -10.0,
                "circle_s": 600.0,
                "blend_s": 100.0,
                "line_s": 300.0,
            },
        }
    }
    target = craft("target", [LEO, 0, 0], [0, speed, 0])
    frames = run(scenario(target, chaser, duration=1200.0))
    chase, hold = frames["chaser.state"], frames["target.state"]
    gap = vectors(chase, "r_BN_N") - vectors(hold, "r_BN_N")
    half = gap[int(np.argmin(np.abs(chase["time"] - 350.0)))]
    side = 50.0 / math.sqrt(2)
    assert np.allclose(half, [side, 0.0, side], atol=1.0), f"half way at {half}"
    assert np.allclose(gap[-1], [0.0, -10.0, 0.0], atol=0.5), f"holds at {gap[-1]}"


def test_an_approach_replaces_the_offset() -> None:
    chaser = circular("chaser", LEO)
    approach = dict.fromkeys(("radius_m", "blend_y_m", "hold_y_m"), 5.0)
    approach |= dict.fromkeys(("circle_s", "blend_s", "line_s"), 10.0)
    chaser["fsw"] = {
        "translation": {
            "type": "inertialCartFeedback",
            "target": "target",
            "offset_N": [1.0, 0.0, 0.0],
            "approach": approach,
        }
    }
    with pytest.raises(ConfigError, match="offset_N or approach, not both"):
        validate_scenario(scenario(circular("target", LEO), chaser))


# --- planners -----------------------------------------------------------------------
def test_a_retrograde_lambert_transfer_turns_the_other_way() -> None:
    """The transfer to a point 90 deg ahead goes the long way when retrograde."""
    period = 2 * math.pi * math.sqrt(LEO**3 / MU)

    def momentum(direction: str) -> float:
        sat = circular("sat", LEO)
        sat["maneuvers"] = [
            {
                "type": "lambert",
                "name": "go",
                "at": 10.0,
                "arrive": 10.0 + (0.25 if direction == "prograde" else 0.75) * period,
                "target_N": [0.0, LEO, 0.0],
                "direction": direction,
                "dv_tolerance": 1e3,
                "max_miss_m": 1e6,
                "min_radius_m": 1e6,
            }
        ]
        state = run(scenario(sat, duration=20.0))["sat.state"]
        r, v = vectors(state, "r_BN_N")[-1], vectors(state, "v_BN_N")[-1]
        return float(np.cross(r, v)[2])

    assert momentum("prograde") > 0, "prograde turns about +z"
    assert momentum("retrograde") < 0, "retrograde turns about -z"


# --- wheels ------------------------------------------------------------------------
def test_wheels_with_their_own_mass_join_the_vehicles_inertia() -> None:
    """A 5 kg wheel 1 m out on x adds 5 kg and 5 kg m^2 about y and z."""
    wheel = {"direction_B": [1, 0, 0], "mass": 5.0, "position_B": [1.0, 0.0, 0.0]}

    def spin(own_mass: bool) -> float:
        """Rate about z after a second of 1 N m."""
        sat = circular("sat", LEO)
        sat["effectors"] = [
            {"type": "reactionWheels", "wheels": [wheel], "own_mass": own_mass}
        ]
        sat["disturbances"] = [{"type": "externalTorque", "torque_B": [0, 0, 1.0]}]
        state = run(scenario(sat, duration=1.0, dt=0.1))["sat.state"]
        return float(state["omega_BN_B[2]"].iloc[-1])

    assert spin(False) == pytest.approx(0.1, rel=0.02)
    # The wheel's offset counts about the shared centre of mass: 100*5/105 kg m^2.
    expected = 1.0 / (10.0 + 100.0 * 5.0 / 105.0)
    assert spin(True) == pytest.approx(expected, rel=0.02)


def test_wheels_with_their_own_mass_need_it_given() -> None:
    sat = circular("sat", LEO)
    sat["effectors"] = [
        {"type": "reactionWheels", "wheels": [{}], "own_mass": True},
    ]
    with pytest.raises(ConfigError, match="set mass on every wheel"):
        validate_scenario(scenario(sat))


# --- renderer and campaigns ----------------------------------------------------------
def test_renderer_waits_reach_the_interface(tmp_path: Path) -> None:
    from Basilisk.utilities import vizSupport

    if not vizSupport.vizFound:
        pytest.skip("this Basilisk build has no vizInterface")
    view = {"enabled": True, "save_file": str(tmp_path / "scene.bin")}
    quiet = build(scenario(circular("sat", LEO), visualization=view)).viz
    assert quiet.startupTimeoutMs == 30000 and not quiet.saveCameraImagesInVizard
    waits = {"startup_timeout_s": 90, "frame_timeout_s": 5}
    view = {**view, **waits, "save_camera_images": True}
    viz = build(scenario(circular("sat", LEO), visualization=view)).viz
    waits = (viz.startupTimeoutMs, viz.headlessTimeoutMs, viz.saveCameraImagesInVizard)
    assert waits == (90000, 5000, True), waits
