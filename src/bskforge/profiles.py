#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Load profiles: whether a scenario may set raw Basilisk attributes.

A device's ``params`` table reaches Basilisk directly, bypassing the declared
schema. ``profile="audited"`` refuses it at load so every setting has a type.
"""

from __future__ import annotations

from typing import Any

from bskforge.errors import AuditError

#: ``params`` tables are available.
STANDARD = "standard"

#: Every setting must be declared; ``params`` tables are refused.
AUDITED = "audited"

#: The profiles :func:`bskforge.loader.load_scenario` accepts.
PROFILES = (STANDARD, AUDITED)

# Per-device attribute table that bypasses the device schema, at any depth.
_PARAM_TABLE = "params"

_WHY = "sets Basilisk attributes that the device's schema does not name"


def audit_document(
    data: dict[str, Any], source: str = "<dict>", profile: str = AUDITED
) -> None:
    """Refuse a document that leaves the declared schema.

    Args:
        data: the scenario document, with ``extends`` already resolved.
        source: label used in the message.
        profile: the profile being enforced, named in the message.

    Raises:
        AuditError: listing every ``params`` table.
    """
    uses = _escape_uses(data)
    if not uses:
        return

    lines = [
        f"scenario {source} cannot be loaded with profile '{profile}': "
        f"{len(uses)} params table(s)",
    ]
    lines += [f"  {where}  - {_WHY}" for where in uses]
    lines.append(
        f"profile '{profile}' requires every device to be a declared type, so "
        "that whatever consumes this scenario can name it and check what it "
        "produces. If the setting you need does not exist yet: prototype it "
        "with params in a development scenario, add it to the schema upstream "
        "with tests, then declare it here."
    )
    raise AuditError("\n".join(lines))


def _escape_uses(data: Any, path: str = "") -> list[str]:
    """Where each ``params`` table sits in the document; one is not descended into."""
    uses: list[str] = []
    if isinstance(data, dict):
        for key, value in data.items():
            here = f"{path}.{key}" if path else str(key)
            if key == _PARAM_TABLE:
                uses.append(here)
                continue
            uses += _escape_uses(value, here)
    elif isinstance(data, list):
        for index, item in enumerate(data):
            uses += _escape_uses(item, f"{path}[{index}]")
    return uses
