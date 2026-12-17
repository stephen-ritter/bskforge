#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Basilisk modules named by class: ``[[modules]]`` and ``[[spacecraft.modules]]``.

Any importable Basilisk module class runs from TOML, including external modules
(``Basilisk.ExternalModules.<name>.<Class>``). Messages are addressed as
``"tag.messageName"``: a spacecraft's hub has its name as tag, a world module its
``name``, and a spacecraft module ``"<spacecraft>_<name>"``.
"""

from __future__ import annotations

from typing import Any, Literal

from pydantic import Field, field_validator

from bskforge.schema.base import ScenarioModel


class ModuleConfig(ScenarioModel):
    """One Basilisk module instance.

    Attributes:
        module: Import path to the class, e.g.
            ``"Basilisk.ExternalModules.torqueFilter.TorqueFilter"``.
        name: Unique name; the module's ModelTag (prefixed by its spacecraft's
            name inside ``[[spacecraft.modules]]``).
        task: Task the module runs on.
        priority: Model priority on that task (higher runs earlier).
        settings: Attributes set on the module before the simulation starts.
        inputs: The module's input message -> the ``"tag.outMsgName"`` it reads;
            ``"ephemeris.sun"`` and ``"ephemeris.<body>"`` name planet states.
        outputs: The module's output message -> the ``"tag.inMsgName"`` readers
            that read it instead of their current source.
        record: Output messages recorded as ``<tag>.<message>`` streams.
    """

    module: str
    name: str
    task: Literal["dynamics", "fsw"] = "dynamics"
    priority: int = -1
    settings: dict[str, Any] = Field(default_factory=dict)
    inputs: dict[str, str] = Field(default_factory=dict)
    outputs: dict[str, str | list[str]] = Field(default_factory=dict)
    record: list[str] = Field(default_factory=list)

    @field_validator("module")
    @classmethod
    def _class_path(cls, value: str) -> str:
        if value.count(".") < 1 or not all(value.split(".")):
            raise ValueError(
                f"module {value!r} must be an import path ending in the class, "
                "e.g. 'Basilisk.simulation.simpleNav.SimpleNav'"
            )
        return value

    @field_validator("inputs", "outputs")
    @classmethod
    def _endpoints(cls, value: dict[str, Any]) -> dict[str, Any]:
        for target in value.values():
            for endpoint in [target] if isinstance(target, str) else target:
                tag, _, message = endpoint.rpartition(".")
                if not tag or not message:
                    raise ValueError(
                        f"message endpoint {endpoint!r} must be 'tag.messageName'"
                    )
        return value
