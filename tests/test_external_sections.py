#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""``external_sections``: top-level sections another tool owns."""

from __future__ import annotations

import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario


def _doc() -> dict:
    return {"simulation": {"name": "external", "duration": 10.0}}


def _message(doc: dict) -> str:
    with pytest.raises(ConfigError) as caught:
        validate_scenario(doc)
    return str(caught.value)


class TestExternalSections:
    def test_declared_sections_are_skipped_and_kept(self):
        doc = _doc()
        doc["external_sections"] = ["events", "objectives"]
        doc["events"] = [{"at": 1.0}]
        config = validate_scenario(doc)
        assert config.external == {"events": [{"at": 1.0}]}
        assert config.external_sections == ["events", "objectives"]

    def test_undeclared_section_is_still_an_error(self):
        doc = _doc()
        doc["external_sections"] = ["events"]
        doc["event"] = [{"at": 1.0}]
        message = _message(doc)
        assert "unknown key 'event' (did you mean 'events'" in message, message

    def test_unknown_section_names_the_declaration(self):
        doc = _doc()
        doc["lessons"] = {}
        assert "listed in external_sections" in _message(doc)

    def test_a_bskforge_section_cannot_be_external(self):
        doc = _doc()
        doc["external_sections"] = ["world"]
        assert "name bskforge sections" in _message(doc)

    def test_declaration_must_be_a_list_of_names(self):
        doc = _doc()
        doc["external_sections"] = "events"
        assert "expected a list of section names" in _message(doc)
