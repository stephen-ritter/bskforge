#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Load profiles: ``params`` tables load by default and are refused when audited."""

import inspect

import pytest

from bskforge.errors import AuditError, ConfigError
from bskforge.loader import load_scenario, validate_scenario
from bskforge.profiles import AUDITED, STANDARD


def minimal_scenario(**overrides):
    data = {
        "simulation": {"name": "test", "duration": 100.0},
        "spacecraft": [{"name": "sc1"}],
    }
    data.update(overrides)
    return data


def with_sensor_params() -> dict:
    """A valid document whose one sensor sets a raw ``params`` attribute."""
    return minimal_scenario(
        spacecraft=[
            {
                "name": "sc1",
                "sensors": [
                    {
                        "type": "magnetometer",
                        "name": "mag1",
                        "params": {"mockRate": 0.5},
                    }
                ],
            }
        ]
    )


class TestStandardProfile:
    """The default profile accepts raw ``params``."""

    def test_params_load(self):
        config = validate_scenario(with_sensor_params(), profile=STANDARD)
        assert config.spacecraft[0].sensors[0].params == {"mockRate": 0.5}

    def test_profile_is_keyword_only_so_it_cannot_be_mistaken_for_a_path(self):
        """``profile`` is keyword-only, so a positional string cannot select it."""
        for function in (load_scenario, validate_scenario):
            parameter = inspect.signature(function).parameters["profile"]
            assert parameter.kind is inspect.Parameter.KEYWORD_ONLY


class TestAuditedProfile:
    def test_a_declared_scenario_loads(self):
        config = validate_scenario(minimal_scenario(), profile=AUDITED)
        assert config.spacecraft[0].name == "sc1"

    def test_a_device_attribute_table_is_refused_with_its_path(self):
        with pytest.raises(ConfigError) as excinfo:
            validate_scenario(with_sensor_params(), source="sc.toml", profile=AUDITED)
        message = str(excinfo.value)
        assert "sc.toml" in message
        assert "spacecraft[0].sensors[0].params" in message

    def test_every_use_is_listed_at_once(self):
        """One refusal names every ``params`` table in the document."""
        data = {
            "simulation": {"name": "test", "duration": 10.0},
            "spacecraft": [
                {
                    "name": "sc1",
                    "effectors": [{"type": "mtb", "name": "mtb1", "params": {}}],
                    "sensors": [{"type": "magnetometer", "name": "m", "params": {}}],
                }
            ],
        }
        with pytest.raises(ConfigError) as excinfo:
            validate_scenario(data, profile=AUDITED)
        message = str(excinfo.value)
        assert "2 params table(s)" in message
        assert "spacecraft[0].effectors[0].params" in message
        assert "spacecraft[0].sensors[0].params" in message

    def test_an_empty_table_is_still_refused(self):
        """The audit refuses a present ``params`` table even when it is empty."""
        device = {"type": "magnetometer", "name": "m", "params": {}}
        data = minimal_scenario(spacecraft=[{"name": "sc1", "sensors": [device]}])
        with pytest.raises(ConfigError, match="params"):
            validate_scenario(data, profile=AUDITED)

    def test_inheritance_cannot_hide_an_escape_hatch(self, tmp_path):
        """The audit checks the merged document, including inherited files."""
        base = tmp_path / "base.toml"
        base.write_text(
            '[simulation]\nname = "b"\nduration = 10.0\n\n'
            '[[spacecraft]]\nname = "sc1"\n\n'
            '[[spacecraft.sensors]]\ntype = "magnetometer"\nname = "m"\n'
            "[[spacecraft.sensors.params]]\nmockRate = 0.5\n",
            encoding="utf-8",
        )
        child = tmp_path / "child.toml"
        child.write_text(
            'extends = "base.toml"\n\n[simulation]\nname = "child"\n',
            encoding="utf-8",
        )

        with pytest.raises(ConfigError, match="params"):
            load_scenario(child, profile=AUDITED)


class TestTheRefusalIsCatchableByName:
    """``AuditError`` subclasses ``ConfigError`` and is distinct from schema errors."""

    def test_it_is_its_own_type_and_still_a_config_error(self):
        with pytest.raises(AuditError) as excinfo:
            validate_scenario(with_sensor_params(), profile=AUDITED)
        assert isinstance(excinfo.value, ConfigError)

    def test_a_schema_typo_is_not_an_audit_error(self, tmp_path):
        doc = tmp_path / "bad.toml"
        doc.write_text(
            '[simulation]\nname = "x"\nduration = 1.0\nspacecraft_typo = 1\n',
            encoding="utf-8",
        )
        with pytest.raises(ConfigError) as excinfo:
            load_scenario(doc, profile=AUDITED)
        assert not isinstance(excinfo.value, AuditError)


class TestProfileName:
    def test_a_typo_is_refused_rather_than_loading_as_standard(self):
        """An unknown profile name is refused, not treated as ``standard``."""
        with pytest.raises(ConfigError, match="unknown scenario profile"):
            validate_scenario(minimal_scenario(), profile="auditd")

    def test_the_message_lists_the_known_profiles(self):
        with pytest.raises(ConfigError) as excinfo:
            validate_scenario(minimal_scenario(), profile="strict")
        assert "standard" in str(excinfo.value)
        assert "audited" in str(excinfo.value)
