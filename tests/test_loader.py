#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Loader and schema tests (no Basilisk import required)."""

from pathlib import Path

import pytest

from bskforge.errors import ConfigError
from bskforge.loader import load_scenario, validate_scenario

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def minimal_scenario(**overrides):
    data = {
        "simulation": {"name": "test", "duration": 100.0},
        "spacecraft": [{"name": "sc1"}],
    }
    data.update(overrides)
    return data


class TestValidation:
    def test_minimal_scenario_validates(self):
        config = validate_scenario(minimal_scenario())
        assert config.spacecraft[0].name == "sc1"
        assert config.world.central_body == "earth"

    def test_unknown_top_level_key_suggests(self):
        data = minimal_scenario(spacecraftX=[{"name": "a"}])
        with pytest.raises(ConfigError, match="unknown key 'spacecraftX'"):
            validate_scenario(data)

    def test_unknown_nested_key_suggests(self):
        data = minimal_scenario()
        data["simulation"]["duratioon"] = 10.0
        with pytest.raises(ConfigError, match="simulation"):
            validate_scenario(data)

    def test_unknown_key_in_sensor_entry_suggests_sensor_field(self):
        data = minimal_scenario()
        data["spacecraft"][0]["sensors"] = [
            {"type": "starTracker", "name": "st", "white_nosie": 1e-5}
        ]
        with pytest.raises(ConfigError, match="did you mean 'white_noise'"):
            validate_scenario(data)

    def test_unknown_key_in_effector_entry_suggests_effector_field(self):
        data = minimal_scenario()
        data["spacecraft"][0]["effectors"] = [{"type": "reactionWheels", "wheel": []}]
        with pytest.raises(ConfigError, match="did you mean 'wheels'"):
            validate_scenario(data)

    def test_duplicate_formation_and_link_names_are_listed(self):
        data = minimal_scenario(
            spacecraft=[{"name": "a"}, {"name": "b"}],
            formations=[
                {"name": "pair", "members": ["a", "b"]},
                {"name": "pair", "members": ["b", "a"]},
            ],
        )
        with pytest.raises(ConfigError, match="duplicate formation names: pair"):
            validate_scenario(data)
        link = {"type": "crosslink", "name": "x", "transmitter": "a", "receiver": "b"}
        data = minimal_scenario(
            spacecraft=[{"name": "a"}, {"name": "b"}], comm_links=[link, link]
        )
        with pytest.raises(ConfigError, match="duplicate comm link names: x"):
            validate_scenario(data)

    def test_inertia_table_normalizes_to_flat(self):
        data = minimal_scenario()
        data["spacecraft"][0]["hub"] = {
            "mass": 500.0,
            "inertia": {"ixx": 9.0, "iyy": 8.0, "izz": 7.0, "ixy": 1.0},
        }
        config = validate_scenario(data)
        assert config.spacecraft[0].hub.inertia == [
            9.0,
            1.0,
            0.0,
            1.0,
            8.0,
            0.0,
            0.0,
            0.0,
            7.0,
        ]

    def test_duplicate_spacecraft_names_rejected(self):
        data = minimal_scenario(spacecraft=[{"name": "sc1"}, {"name": "sc1"}])
        with pytest.raises(ConfigError, match="duplicate spacecraft"):
            validate_scenario(data)

    def test_allocation_requires_reaction_wheels(self):
        data = minimal_scenario()
        data["spacecraft"][0]["fsw"] = {"allocation": {"type": "rwMotorTorque"}}
        with pytest.raises(ConfigError, match="no reactionWheels effector"):
            validate_scenario(data)

    def test_orbit_union_discriminates(self):
        data = minimal_scenario()
        data["spacecraft"][0]["orbit"] = {
            "type": "rv",
            "rv": {"position": [7e6, 0, 0], "velocity": [0, 7.5, 0]},
        }
        config = validate_scenario(data)
        orbit = config.spacecraft[0].orbit
        assert orbit is not None
        assert orbit.type == "rv"

    def test_faceted_drag_requires_facets(self):
        data = minimal_scenario()
        data["spacecraft"][0]["disturbances"] = [{"type": "drag", "model": "faceted"}]
        with pytest.raises(ConfigError, match="requires facets"):
            validate_scenario(data)

    def test_third_body_needs_ephemerides(self):
        """A non-central gravity body needs SPICE, or its position is NaN."""
        data = minimal_scenario()
        data["world"] = {
            "central_body": "earth",
            "gravities": [{"name": "earth", "central": True}, {"name": "sun"}],
        }
        with pytest.raises(ConfigError, match=r"sun.*ephemerides"):
            validate_scenario(data)
        data["world"]["spice"] = {"enabled": True}
        validate_scenario(data)

    def test_custom_gravity_body_requires_mu(self):
        data = minimal_scenario()
        data["world"] = {
            "central_body": "kepler-442",
            "gravities": [{"name": "kepler-442", "type": "custom", "central": True}],
        }
        with pytest.raises(ConfigError, match="mu"):
            validate_scenario(data)


class TestExtends:
    def test_child_overrides_base(self, tmp_path: Path):
        base = tmp_path / "base.toml"
        base.write_text('[simulation]\nname = "base"\nduration = 100.0\n')
        child = tmp_path / "child.toml"
        child.write_text(
            f'extends = "{base.name}"\n'
            "[simulation]\nduration = 50.0\n"
            '[[spacecraft]]\nname = "sc1"\n'
        )
        config = load_scenario(child)
        assert config.simulation.name == "base"
        assert config.simulation.duration == 50.0

    def test_missing_parent_errors(self, tmp_path: Path):
        child = tmp_path / "child.toml"
        child.write_text('extends = "nope.toml"\n')
        with pytest.raises(ConfigError, match="extended file not found"):
            load_scenario(child)

    def test_circular_extends_errors(self, tmp_path: Path):
        (tmp_path / "a.toml").write_text('extends = "b.toml"\n')
        (tmp_path / "b.toml").write_text('extends = "a.toml"\n')
        with pytest.raises(ConfigError, match="circular"):
            load_scenario(tmp_path / "a.toml")


@pytest.mark.parametrize(
    "example",
    sorted(EXAMPLES.glob("*.toml")),
    ids=lambda p: p.name,
)
def test_examples_validate(example: Path):
    config = load_scenario(example)
    assert config.spacecraft, f"{example.name} declares no spacecraft"


class TestGeneratedReference:
    """bskforge reference: schema-derived field documentation."""

    def test_removed_shapes_are_not_advertised(self):
        """``Removed*`` models parse only to be refused and stay out of the docs."""
        from bskforge.reference import generate_markdown

        md = generate_markdown()
        assert "`type` ∈ {`crosslink`}" in md
        comm_section = md.split("## `[[comm_links]]`")[1].split("\n## ")[0]
        assert "downlink" not in comm_section

    def test_markdown_covers_sections_and_unions(self):
        from bskforge.reference import generate_markdown

        md = generate_markdown()
        assert "# `bskforge` scenario format reference" in md
        for heading in (
            "## `[simulation]`",
            "## `[[spacecraft]]`",
            "## `[[comm_links]]` — `crosslink`",
            "## `[[formations]]`",
            "## `[monte_carlo]`",
            "### `[[spacecraft.effectors]]` — `reactionWheels`",
        ):
            assert heading in md, heading
        # discriminated unions list their kinds, defaults are shown
        assert "velocityPoint" in md
        assert "orbit_elements" in md
        assert "gpsReceiver" in md
        assert "`600.0`" in md  # simulation.duration default
        # tables shared by union variants are hoisted once
        assert md.count("### `[[spacecraft.sensors]].recorder`") == 1
        assert md.count("### `[[spacecraft.sensors]]` — ") == 6

    def test_enum_choices_render_as_separate_code_spans(self):
        from bskforge.reference import generate_markdown

        md = generate_markdown()
        assert "| `centered_dipole` / `wmm` |" in md
        nested = [line for line in md.splitlines() if "``" in line]
        assert nested == [], f"nested backticks in: {nested[:3]}"

    def test_committed_reference_matches_the_generator(self):
        from bskforge.reference import generate_markdown

        committed = (EXAMPLES.parent / "REFERENCE.md").read_text()
        assert committed == generate_markdown(), "REFERENCE.md is stale"

    def test_toml_template_lists_fields_with_defaults(self):
        import tomllib

        from bskforge.reference import generate_toml_template

        template = generate_toml_template()
        # every content line is a comment: the template itself is valid TOML
        assert all(
            line.lstrip().startswith("#") or not line.strip()
            for line in template.splitlines()
        )
        tomllib.loads(template)
        for needle in (
            "# name = 'bskforge_scenario'",
            "# duration = 600.0",
            "# -- [[spacecraft.effectors]] --",
            "one entry — reactionWheels",
        ):
            assert needle in template, needle


class TestValidateCli:
    """bskforge validate: summary output and did-you-mean hints."""

    def _write(self, tmp_path, extra: str = "") -> Path:
        text = (
            """
            [simulation]
            name = "cli-demo"
            duration = 30.0

            [[spacecraft]]
            name = "sc1"
            """
            + extra
        )
        path = tmp_path / "scenario.toml"
        path.write_text(text.strip() + "\n")
        return path

    def test_validate_prints_subsystem_summary(self, tmp_path, capsys):
        from bskforge.cli import main

        path = self._write(
            tmp_path,
            """
            [[spacecraft.effectors]]
            type = "reactionWheels"
            inertia = 0.001
            [[spacecraft.effectors.wheels]]
            direction_B = [1.0, 0.0, 0.0]

            [spacecraft.fsw.control]
            type = "mrpPD"

            [monte_carlo]
            runs = 2
            """,
        )
        assert main(["validate", str(path)]) == 0
        out = capsys.readouterr().out
        assert "valid: 'cli-demo' — 1 spacecraft, 30 s" in out
        assert "reactionWheels" in out
        assert "fsw mrpPD" in out
        assert "monte carlo: 2 runs" in out

    def test_unknown_key_suggests_field(self, tmp_path, capsys):
        from bskforge.cli import main

        path = (
            self._write(tmp_path)
            .read_text()
            .replace("duration = 30.0", "duratio = 30.0")
        )
        tmp_path.joinpath("scenario.toml").write_text(path)
        assert main(["validate", str(tmp_path / "scenario.toml")]) == 1
        err = capsys.readouterr().err
        assert "unknown key 'duratio'" in err
        assert "did you mean 'duration'" in err

    def test_bad_discriminator_tag_suggests_kind(self, tmp_path, capsys):
        from bskforge.cli import main

        path = self._write(
            tmp_path,
            """
            [[spacecraft.effectors]]
            type = "reactionWheel"
            inertia = 0.001
            """,
        )
        assert main(["validate", str(path)]) == 1
        err = capsys.readouterr().err
        assert "did you mean 'reactionWheels'" in err

    def test_reference_cli_writes_file(self, tmp_path, capsys):
        from bskforge.cli import main

        out = tmp_path / "REF.md"
        assert main(["reference", "--out", str(out)]) == 0
        assert "# `bskforge` scenario format reference" in out.read_text()
        assert main(["reference", "--toml"]) == 0
        assert "bskforge scenario template" in capsys.readouterr().out


class TestCliErrors:
    def test_library_error_prints_one_line(self, tmp_path, capsys):
        from bskforge.cli import main

        assert main(["validate", str(tmp_path / "missing.toml")]) == 1
        err = capsys.readouterr().err
        assert err.startswith("error: scenario file not found"), err
        assert "Traceback" not in err

    def test_debug_prints_the_traceback(self, tmp_path, capsys):
        from bskforge.cli import main

        assert main(["--debug", "validate", str(tmp_path / "missing.toml")]) == 1
        err = capsys.readouterr().err
        assert "Traceback" in err, err
        assert "error: scenario file not found" in err

    def test_unexpected_error_points_at_debug(self, tmp_path, monkeypatch, capsys):
        import bskforge.loader
        from bskforge.cli import main

        def explode(*_args, **_kwargs):
            raise RuntimeError("boom")

        monkeypatch.setattr(bskforge.loader, "load_scenario", explode)
        assert main(["validate", str(tmp_path / "any.toml")]) == 2
        err = capsys.readouterr().err
        assert "error: RuntimeError: boom" in err, err
        assert "--debug" in err
        assert main(["--debug", "validate", str(tmp_path / "any.toml")]) == 2
        assert "Traceback" in capsys.readouterr().err


class TestAntennaNaming:
    """Derived antenna names must fit SimpleAntenna's char[20] name buffer.

    Overlong names are refused at load by field name; the tests cover the
    19-character boundary for site, spacecraft (vehicle + station) and link tags.
    """

    @staticmethod
    def link_doc(vehicle: str = "a", station: str = "mesa") -> dict:
        """One station with an antenna, one vehicle linked to it."""
        return {
            "simulation": {"name": "links", "duration": 100.0},
            "ground_station": [
                {
                    "name": station,
                    "lat": 0.0,
                    "long": -105.0,
                    "min_elevation": 5.0,
                    "antenna": {"directivity_db": 40.0, "tx_power": 20.0},
                }
            ],
            "spacecraft": [
                {
                    "name": vehicle,
                    "ground_stations": [station],
                    "link": [
                        {
                            "station": station,
                            "antenna": {"directivity_db": 30.0, "tx_power": 100.0},
                        }
                    ],
                }
            ],
        }

    def test_boundary_names_load(self) -> None:
        """19-character derived names load: a 12-char site and a 16-char pair."""
        # gs_gate_station_ant is 19 characters: the longest legal site tag.
        validate_scenario(self.link_doc(vehicle="a", station="gate_station"))
        # twelve_char_mesa_tx is 19 characters: vehicle and station share it.
        validate_scenario(self.link_doc(vehicle="twelve_char", station="mesa"))

    def test_site_name_over_the_limit_is_refused(self) -> None:
        """A site name whose derived tag exceeds 19 characters is refused."""
        with pytest.raises(ConfigError, match="site antenna"):
            validate_scenario(self.link_doc(station="gate_station_x"))

    def test_pair_sum_over_the_limit_is_refused(self) -> None:
        """A legal site with a too-long vehicle name overflows the spacecraft tag."""
        with pytest.raises(ConfigError, match="spacecraft antenna"):
            validate_scenario(self.link_doc(vehicle="twelve_chars"))

    def test_long_crosslink_name_is_refused(self) -> None:
        """A 17-character link name derives a 20-character ``<name>_tx``: refused."""
        doc = minimal_scenario(
            spacecraft=[{"name": "a"}, {"name": "b"}],
            comm_links=[
                {
                    "name": "longcrosslinkname",
                    "type": "crosslink",
                    "transmitter": "a",
                    "receiver": "b",
                }
            ],
        )
        with pytest.raises(ConfigError, match="antenna names"):
            validate_scenario(doc)

    def test_boundary_crosslink_name_loads(self) -> None:
        """A 16-character link name derives a 19-character tag and loads."""
        doc = minimal_scenario(
            spacecraft=[{"name": "a"}, {"name": "b"}],
            comm_links=[
                {
                    "name": "longcrosslinknam",
                    "type": "crosslink",
                    "transmitter": "a",
                    "receiver": "b",
                }
            ],
        )
        validate_scenario(doc)
