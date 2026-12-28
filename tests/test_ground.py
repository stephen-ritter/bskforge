#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Ground-segment tests: station registry rules, build footprint, contact geometry.

Geometry tests run on an analytic world (no SPICE) and derive the expected pass
windows independently of the module.
"""

import math

import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MUE = 3.986004418e14  # [m^3/s^2] Earth gravitational parameter
RE = 6378137.0  # [m] Earth equatorial radius (sphere in these tests)
ALT = 600.0e3  # [m] test orbit altitude
R_ORB = RE + ALT  # [m] test orbit radius
V_CIRC = math.sqrt(MUE / R_ORB)  # [m/s] circular speed at ALT
OMEGA_EARTH = 7.2921159e-5  # [rad/s] sidereal rate of the analytic world


def equatorial_vehicle(name: str, longitude_deg: float) -> dict:
    """A hub-only vehicle on an equatorial circular orbit at ``ALT``."""
    lam = math.radians(longitude_deg)
    return {
        "name": name,
        "orbit": {
            "type": "rv",
            "rv": {
                "position": [
                    R_ORB * math.cos(lam),
                    R_ORB * math.sin(lam),
                    0.0,
                ],
                "velocity": [
                    -V_CIRC * math.sin(lam),
                    V_CIRC * math.cos(lam),
                    0.0,
                ],
            },
        },
    }


def scenario(vehicles: list[dict], stations: list[dict] | None = None) -> dict:
    """A minimal document with vehicles and (optionally) a station registry."""
    data = {
        "simulation": {"name": "ground test", "duration": 300.0},
        "spacecraft": vehicles,
    }
    if stations:
        data["ground_station"] = stations
    return data


def station(name: str = "site", **overrides) -> dict:
    """An equatorial registry row at longitude 0 unless overridden."""
    row = {
        "name": name,
        "lat": 0.0,
        "long": 0.0,
        "elevation": 0.0,
        "min_elevation": 5.0,
    }
    row.update(overrides)
    return row


def configured(data: dict):
    """Validate a test document for the runner."""
    return validate_scenario(data)


class TestRegistry:
    def test_absent_registry_is_todays_document(self):
        config = validate_scenario(scenario([equatorial_vehicle("sc1", 0.0)]))
        assert config.ground_station == []
        assert config.spacecraft[0].ground_stations == []

    def test_reference_loads(self):
        data = scenario(
            [dict(equatorial_vehicle("sc1", 0.0), ground_stations=["site"])],
            [station()],
        )
        config = validate_scenario(data)
        assert config.spacecraft[0].ground_stations == ["site"]

    def test_dangling_reference_names_vehicle_and_station(self):
        data = scenario(
            [dict(equatorial_vehicle("sc1", 0.0), ground_stations=["nowhere"])],
            [station()],
        )
        with pytest.raises(ConfigError, match="sc1"):
            validate_scenario(data)
        with pytest.raises(ConfigError, match="nowhere"):
            validate_scenario(data)

    def test_duplicate_station_names_refused(self):
        data = scenario([equatorial_vehicle("sc1", 0.0)], [station(), station()])
        with pytest.raises(ConfigError, match="duplicate ground station"):
            validate_scenario(data)

    def test_geometry_bounds_enforced(self):
        with pytest.raises(ConfigError, match="min_elevation"):
            validate_scenario(
                scenario(
                    [equatorial_vehicle("sc1", 0.0)], [station(min_elevation=91.0)]
                )
            )
        with pytest.raises(ConfigError, match="long"):
            validate_scenario(
                scenario([equatorial_vehicle("sc1", 0.0)], [station(long=200.0)])
            )


class TestBuildFootprint:
    def test_absent_registry_adds_nothing(self):
        built = ScenarioRunner(
            configured(scenario([equatorial_vehicle("sc1", 0.0)]))
        ).build()
        tags = built.context.modules_by_tag
        assert "analyticPlanetFeed" not in tags
        assert not [tag for tag in tags if tag.startswith("gs_")]
        assert built.context.ground_access_msgs == {}

    def test_station_feed_and_access_are_built(self):
        data = scenario(
            [dict(equatorial_vehicle("sc1", 0.0), ground_stations=["site"])],
            [station()],
        )
        built = ScenarioRunner(configured(data)).build()
        tags = built.context.modules_by_tag
        assert "analyticPlanetFeed" in tags
        assert "gs_site" in tags
        assert list(built.context.ground_access_msgs) == [("site", "sc1")]

    def test_unreferenced_station_stands_alone(self):
        data = scenario([equatorial_vehicle("sc1", 0.0)], [station()])
        built = ScenarioRunner(configured(data)).build()
        assert "gs_site" in built.context.modules_by_tag
        assert built.context.ground_access_msgs == {}

    def test_a_scenario_with_an_unreferenced_station_runs(self):
        data = scenario(
            [dict(equatorial_vehicle("sc1", 0.0), ground_stations=["site"])],
            [station(), station("spare")],
        )
        frames = ScenarioRunner(configured(data)).run().frames
        assert "gs_site.sc1.access" in frames, sorted(frames)

    def test_shared_station_one_module_two_access_messages(self):
        data = scenario(
            [
                dict(equatorial_vehicle("sc1", 0.0), ground_stations=["site"]),
                dict(equatorial_vehicle("sc2", 90.0), ground_stations=["site"]),
            ],
            [station()],
        )
        built = ScenarioRunner(configured(data)).build()
        stations = [
            tag for tag in built.context.modules_by_tag if tag.startswith("gs_")
        ]
        assert stations == ["gs_site"]
        assert sorted(built.context.ground_access_msgs) == [
            ("site", "sc1"),
            ("site", "sc2"),
        ]


class TestContactGeometry:
    """Pass windows checked against an independent geometric prediction.

    A station sees the vehicle while the central angle between them stays
    under ``arccos(RE / R_ORB * cos(el_min)) - el_min``; the closing rate is
    the orbit's inertial angular rate minus the sidereal spin.
    """

    @staticmethod
    def access_half_angle_deg(min_elevation_deg: float) -> float:
        ratio = RE / R_ORB * math.cos(math.radians(min_elevation_deg))
        return math.degrees(math.acos(ratio)) - min_elevation_deg

    @staticmethod
    def closing_deg_per_s() -> float:
        return math.degrees(V_CIRC / R_ORB - OMEGA_EARTH)

    def test_station_underneath_has_access_from_the_epoch(self):
        data = scenario(
            [dict(equatorial_vehicle("sc1", 0.0), ground_stations=["site"])],
            [station()],
        )
        result = ScenarioRunner(configured(data)).run(duration=30.0)
        # row 0 samples the message before the module's first write
        frames = result.frames["gs_site.sc1.access"]
        written = frames.loc[frames["time"] > 0.0]
        assert bool(written["hasAccess"].iloc[0])
        assert float(written["elevation"].iloc[0]) > math.radians(80.0)
        assert float(written["slantRange"].iloc[0]) < ALT * 1.1

    def test_antipodal_station_stays_dark(self):
        data = scenario(
            [dict(equatorial_vehicle("sc1", 180.0), ground_stations=["site"])],
            [station()],
        )
        result = ScenarioRunner(configured(data)).run(duration=200.0)
        frames = result.frames["gs_site.sc1.access"]
        written = frames.loc[frames["time"] > 0.0]
        assert not written["hasAccess"].any()
        assert float(written["elevation"].max()) < 0.0

    def test_aos_arrives_mid_flight(self):
        threshold = self.access_half_angle_deg(5.0)
        start_separation = threshold + self.closing_deg_per_s() * 60.0
        data = scenario(
            [
                dict(
                    equatorial_vehicle("sc1", -start_separation),
                    ground_stations=["site"],
                )
            ],
            [station()],
        )
        result = ScenarioRunner(configured(data)).run(duration=120.0)
        frames = result.frames["gs_site.sc1.access"]
        expected_aos = (start_separation - threshold) / self.closing_deg_per_s()
        dark = frames["time"] < expected_aos - 2.0
        lit = frames["time"] > expected_aos + 5.0
        assert not frames.loc[dark, "hasAccess"].any()
        assert frames.loc[lit, "hasAccess"].all()
        # elevation crosses the threshold as access arrives
        first_lit = frames.loc[lit, "elevation"].iloc[0]
        assert first_lit > math.radians(5.0)


class TestRateSteps:
    def _linked(self, **link):
        return scenario(
            [
                dict(
                    equatorial_vehicle("sc1", 0.0),
                    ground_stations=["site"],
                    link=[{"station": "site", **link}],
                )
            ],
            [dict(station(), antenna={"directivity_db": 30.0})],
        )

    def test_rate_steps_load_with_a_floor(self):
        config = validate_scenario(
            self._linked(
                min_cnr_db=10.0,
                rate_steps=[
                    {"min_margin_db": 0.0, "bit_rate": 4000.0},
                    {"min_margin_db": 6.0, "bit_rate": 64000.0},
                ],
            )
        )
        steps = config.spacecraft[0].link[0].rate_steps
        assert [(s.min_margin_db, s.bit_rate) for s in steps] == [
            (0.0, 4000.0),
            (6.0, 64000.0),
        ]

    def test_rate_steps_without_a_floor_are_refused(self):
        with pytest.raises(ConfigError, match="min_cnr_db"):
            validate_scenario(
                self._linked(rate_steps=[{"min_margin_db": 0.0, "bit_rate": 4000.0}])
            )

    def test_a_repeated_margin_is_refused(self):
        steps = [{"min_margin_db": 0.0, "bit_rate": 4000.0}] * 2
        with pytest.raises(ConfigError, match="repeat"):
            validate_scenario(self._linked(min_cnr_db=10.0, rate_steps=steps))
