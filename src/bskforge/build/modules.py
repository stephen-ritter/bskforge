#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Build phase for ``[[modules]]`` and ``[[spacecraft.modules]]``.

:func:`check_modules` runs before anything is built, so a wrong class, setting or
message name fails at once. :func:`build_modules` runs after every domain block, so
a module can read or replace any message they create.
"""

from __future__ import annotations

import difflib
import importlib
from collections.abc import Iterator
from typing import Any

from bskforge.build.context import DYN_TASK, FSW_TASK, RecorderSpec, SimContext
from bskforge.build.registry import apply_params
from bskforge.errors import BuildError
from bskforge.schema.modules import ModuleConfig
from bskforge.schema.root import ScenarioConfig

TASKS = {"dynamics": DYN_TASK, "fsw": FSW_TASK}


def module_tag(owner: str | None, cfg: ModuleConfig) -> str:
    """The ModelTag of a module: its name, prefixed by its spacecraft's."""
    return f"{owner}_{cfg.name}" if owner else cfg.name


def scenario_modules(
    config: ScenarioConfig,
) -> Iterator[tuple[str | None, ModuleConfig]]:
    """Every module with the spacecraft that owns it; world modules have none."""
    for cfg in config.modules:
        yield None, cfg
    for sc in config.spacecraft:
        for cfg in sc.modules:
            yield sc.name, cfg


def check_modules(config: ScenarioConfig) -> None:
    """Import every module class and check its setting and message names.

    Raises:
        BuildError: A class does not import or a name is not on it.
    """
    for owner, cfg in scenario_modules(config):
        label = f"module {module_tag(owner, cfg)!r}"
        probe = _instantiate(cfg, label)
        known = set(dir(probe))
        names = [
            *(("setting", key) for key in cfg.settings),
            *(("input", key) for key in cfg.inputs),
            *(("output", key) for key in cfg.outputs),
            *(("recorded output", key) for key in cfg.record),
        ]
        for role, key in names:
            if key not in known:
                close = difflib.get_close_matches(key, sorted(known), n=1, cutoff=0.6)
                hint = f" (did you mean {close[0]!r}?)" if close else ""
                raise BuildError(f"{label}: {cfg.module} has no {role} {key!r}{hint}")


def build_modules(ctx: SimContext) -> None:
    """Create every module, then wire its inputs and outputs and record its outputs."""
    built: list[tuple[str | None, ModuleConfig, Any]] = []
    for owner, cfg in scenario_modules(ctx.config):
        tag = module_tag(owner, cfg)
        module = _instantiate(cfg, f"module {tag!r}")
        module.ModelTag = tag
        apply_params(module, cfg.settings, f"module {tag!r}")
        ctx.add_to_task(TASKS[cfg.task], module, cfg.priority)
        ctx.register_tag(tag, module)
        built.append((owner, cfg, module))

    for owner, cfg, module in built:
        tag = module_tag(owner, cfg)
        for in_name, source in cfg.inputs.items():
            getattr(module, in_name).subscribeTo(_message(ctx, source, tag))
        for out_name, readers in cfg.outputs.items():
            for reader in [readers] if isinstance(readers, str) else readers:
                _message(ctx, reader, tag).subscribeTo(getattr(module, out_name))
        for out_name in cfg.record:
            task = TASKS[cfg.task]
            key = f"{owner}.{cfg.name}.{out_name}" if owner else f"{tag}.{out_name}"
            if owner is None:
                ctx.add_scenario_recorder(key, getattr(module, out_name), task=task)
                continue
            recorder = ctx.attach_recorder(getattr(module, out_name), None, task)
            ctx.bundles[owner].recorders.append(
                RecorderSpec(key=key, recorder=recorder)
            )


def _instantiate(cfg: ModuleConfig, label: str) -> Any:
    """Import ``cfg.module`` and create one instance of the class it names."""
    module_path, _, class_name = cfg.module.rpartition(".")
    try:
        found = importlib.import_module(module_path)
    except ImportError as exc:
        raise BuildError(f"{label}: cannot import {module_path!r}: {exc}") from exc
    cls = getattr(found, class_name, None)
    if cls is None:
        raise BuildError(f"{label}: {module_path!r} has no class {class_name!r}")
    return cls()


def _message(ctx: SimContext, endpoint: str, label: str) -> Any:
    """The live message at ``"tag.messageName"``."""
    tag, _, name = endpoint.rpartition(".")
    owner = ctx.modules_by_tag.get(tag)
    if owner is None:
        close = difflib.get_close_matches(
            tag, sorted(ctx.modules_by_tag), n=1, cutoff=0.6
        )
        hint = f" (did you mean {close[0]!r}?)" if close else ""
        raise BuildError(f"module {label!r}: no module tagged {tag!r}{hint}")
    msg = getattr(owner, name, None)
    if msg is None:
        raise BuildError(f"module {label!r}: {tag!r} has no message {name!r}")
    return msg
