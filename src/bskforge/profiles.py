#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Load profiles: whether a scenario may use the schema escape surface.

``[custom]`` and ``params`` tables reach Basilisk directly, bypassing the declared
schema. ``profile="audited"`` refuses them at load so every device has a type.
"""

from __future__ import annotations

from typing import Any

from bskforge.errors import AuditError

#: The escape surface is available.
STANDARD = "standard"

#: Every device must be a declared type; the escape surface is refused.
AUDITED = "audited"

#: The profiles :func:`bskforge.loader.load_scenario` accepts.
PROFILES = (STANDARD, AUDITED)

# Root-level sections that bypass the schema; a nested key of the same name does not.
_ESCAPE_SECTIONS = frozenset({"custom"})

# Per-device attribute table that bypasses the device schema, at any depth.
_PARAM_TABLE = "params"

_WHY = {
    "custom": "declares Basilisk primitives directly instead of a modelled device",
    "params": "sets Basilisk attributes that the device's schema does not name",
}


def audit_document(
    data: dict[str, Any], source: str = "<dict>", profile: str = AUDITED
) -> None:
    """Refuse a document that leaves the declared schema.

    Args:
        data: the scenario document, with ``extends`` already resolved.
        source: label used in the message.
        profile: the profile being enforced, named in the message.

    Raises:
        AuditError: listing every use of the escape surface.
    """
    uses = _escape_uses(data)
    if not uses:
        return

    lines = [
        f"scenario {source} cannot be loaded with profile '{profile}': "
        f"{len(uses)} use(s) of the escape surface",
    ]
    lines += [f"  {where}  - {_WHY[what]}" for what, where in uses]
    lines.append(
        f"profile '{profile}' requires every device to be a declared type, so "
        "that whatever consumes this scenario can name it and judge what it "
        "produces. If the type you need does not exist yet: prototype it with "
        "the escape surface in a development scenario, add the type upstream "
        "with tests, then declare it here."
    )
    raise AuditError("\n".join(lines))


def _escape_uses(data: Any, path: str = "") -> list[tuple[str, str]]:
    """Every ``(what, where)`` pair where the document steps outside the schema.

    An escape section is reported once and not descended into.
    """
    uses: list[tuple[str, str]] = []
    if isinstance(data, dict):
        for key, value in data.items():
            here = f"{path}.{key}" if path else str(key)
            if (not path and key in _ESCAPE_SECTIONS) or key == _PARAM_TABLE:
                uses.append((str(key), here))
                continue
            uses += _escape_uses(value, here)
    elif isinstance(data, list):
        for index, item in enumerate(data):
            uses += _escape_uses(item, f"{path}[{index}]")
    return uses
