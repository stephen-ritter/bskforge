#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Errors raised by bskforge."""

from __future__ import annotations


class BskForgeError(Exception):
    """Base class for all bskforge errors."""


class ConfigError(BskForgeError):
    """A scenario file failed schema validation or resolution."""


class AuditError(ConfigError):
    """A document used ``[custom]`` or ``params`` under ``profile="audited"``."""


class UnsupportedError(BskForgeError):
    """A configured feature is not supported."""


class BuildError(BskForgeError):
    """The Basilisk simulation graph could not be constructed."""
