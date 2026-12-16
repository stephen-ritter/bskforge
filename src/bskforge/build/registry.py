#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Shared builder helpers: builder lookup and validated parameter passthrough."""

from __future__ import annotations

import difflib
from collections.abc import Mapping
from typing import Any, TypeVar

from bskforge.errors import BuildError, UnsupportedError

B = TypeVar("B")


def apply_params(module: Any, params: dict[str, Any], label: str) -> None:
    """Apply a ``params`` table onto a Basilisk object with ``setattr``.

    Raises:
        BuildError: A parameter name does not exist on ``module``.
    """
    known = set(dir(module))
    for key, value in params.items():
        if key not in known:
            close = difflib.get_close_matches(key, sorted(known), n=1, cutoff=0.6)
            hint = f" (did you mean {close[0]!r}?)" if close else ""
            raise BuildError(
                f"{label}: unknown parameter {key!r}{hint}; check against the "
                "Basilisk module documentation for this build"
            )
        setattr(module, key, value)


def builder_for(builders: Mapping[str, B], kind: str, label: str) -> B:
    """Return the builder registered for ``kind``.

    Raises:
        UnsupportedError: No builder handles ``kind``.
    """
    builder = builders.get(kind)
    if builder is None:
        raise UnsupportedError(
            f"unknown {label} type {kind!r}; supported: {', '.join(sorted(builders))}"
        )
    return builder
