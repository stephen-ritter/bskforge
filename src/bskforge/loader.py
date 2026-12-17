#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Scenario file loading: TOML parsing, ``extends`` inheritance, validation."""

from __future__ import annotations

import difflib
import re
import tomllib
import typing
from pathlib import Path
from typing import Any

from pydantic import BaseModel, ValidationError

from bskforge.errors import ConfigError
from bskforge.schema.root import ScenarioConfig


def load_scenario(path: str | Path) -> ScenarioConfig:
    """Load, resolve and validate a scenario file.

    Args:
        path: Filesystem path to a scenario TOML file.

    Returns:
        A validated :class:`ScenarioConfig`.

    Raises:
        ConfigError: The file is missing, unparsable or fails validation.
    """
    path = Path(path)
    if not path.exists():
        raise ConfigError(f"scenario file not found: {path}")
    data = _load_with_extends(path, seen=[])
    return validate_scenario(data, source=str(path))


def validate_scenario(data: dict[str, Any], source: str = "<dict>") -> ScenarioConfig:
    """Validate an in-memory scenario document.

    Args:
        data: Raw scenario mapping (as parsed from TOML).
        source: Label used in error messages.

    Returns:
        A validated :class:`ScenarioConfig`.

    Raises:
        ConfigError: Validation failed; the message carries suggestions.
    """
    data = dict(data)
    data.pop("extends", None)
    external = _take_external(data, source)
    try:
        config = ScenarioConfig(**data)
    except ValidationError as exc:
        declared = [str(name) for name in data.get("external_sections", [])]
        raise ConfigError(
            _format_validation_error(exc, data, source, declared)
        ) from exc
    if source != "<dict>":
        config.set_source_path(source)
    config.set_external(external)
    return config


def _take_external(data: dict[str, Any], source: str) -> dict[str, Any]:
    """Remove the sections ``external_sections`` declares and return them.

    A declared section may be absent; an undeclared unknown section still fails
    validation.
    """
    declared = data.get("external_sections", [])
    if not isinstance(declared, list) or not all(
        isinstance(name, str) for name in declared
    ):
        raise ConfigError(
            f"invalid scenario {source}:\n  external_sections: expected a list of "
            f"section names, got {declared!r}"
        )
    return {
        name: data.pop(name)
        for name in declared
        if name in data and name not in ScenarioConfig.model_fields
    }


def _load_with_extends(path: Path, seen: list[Path]) -> dict[str, Any]:
    """Parse ``path`` and deep-merge any ``extends`` base documents."""
    resolved = path.resolve()
    if resolved in seen:
        chain = " -> ".join(str(p) for p in [*seen, resolved])
        raise ConfigError(f"circular scenario inheritance: {chain}")
    try:
        with open(path, "rb") as handle:
            data = tomllib.load(handle)
    except tomllib.TOMLDecodeError as exc:
        raise ConfigError(f"invalid TOML in {path}: {exc}") from exc

    extends = data.pop("extends", None)
    if extends is None:
        return data
    if isinstance(extends, str):
        extends = [extends]
    if not isinstance(extends, list):
        raise ConfigError(f"{path}: 'extends' must be a string or list of strings")

    merged: dict[str, Any] = {}
    for parent in extends:
        parent_path = (path.parent / str(parent)).resolve()
        if not parent_path.exists():
            raise ConfigError(f"{path}: extended file not found: {parent_path}")
        merged = _deep_merge(merged, _load_with_extends(parent_path, [*seen, resolved]))
    return _deep_merge(merged, data)


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    """Recursively merge ``override`` onto ``base`` (override wins)."""
    out = dict(base)
    for key, value in override.items():
        if key in out and isinstance(out[key], dict) and isinstance(value, dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = value
    return out


# --------------------------------------------------------------------------
# Human-friendly validation errors
# --------------------------------------------------------------------------


def _format_validation_error(
    exc: ValidationError,
    data: dict[str, Any],
    source: str,
    external: list[str] | None = None,
) -> str:
    """Render a pydantic error with did-you-mean hints for unknown keys."""
    lines = [f"invalid scenario {source}:"]
    for err in exc.errors():
        location = ".".join(str(part) for part in err["loc"]) or "<root>"
        message = err["msg"]
        if err["type"] == "extra_forbidden":
            unknown = str(err["loc"][-1])
            known = _known_keys_at(ScenarioConfig, data, err["loc"][:-1])
            if len(err["loc"]) == 1:
                known += external or []
            close = difflib.get_close_matches(unknown, known, n=2, cutoff=0.4)
            hint = (
                " (did you mean "
                + " or ".join(f"{c!r}" for c in close)
                + "? run `bskforge reference` for the full field list)"
                if close
                else ""
            )
            message = f"unknown key {unknown!r}{hint}"
            if len(err["loc"]) == 1:
                message += (
                    "; a section another tool owns is listed in external_sections"
                )
        elif err["type"] in {"union_tag_invalid", "literal_error"}:
            message = _with_value_hint(err)
        lines.append(f"  {location}: {message}")
    return "\n".join(lines)


def _with_value_hint(err: Any) -> str:
    """Append a did-you-mean to tag/enum mistakes ('Input tag X ...')."""
    message = str(err["msg"])
    found: str | None = None
    candidates: list[str] = []
    if err["type"] == "union_tag_invalid":
        ctx = err.get("ctx") or {}
        found = str(ctx.get("inputValue") or ctx.get("discriminatorValue") or "")
        tags = ctx.get("expectedTags") or {}
        candidates = sorted(tags) if isinstance(tags, dict) else [str(t) for t in tags]
        if not candidates:
            found_match = re.search(r"Input tag '([^']+)'", message)
            tags_match = re.search(r"expected tags: (.+)$", message)
            if found_match:
                found = found_match.group(1)
            if tags_match:
                candidates = [
                    t.strip().strip("'\"") for t in tags_match.group(1).split(",")
                ]
    elif err["type"] == "literal_error":
        found = str(err.get("input", ""))
        permitted = str((err.get("ctx") or {}).get("permitted", ""))
        candidates = [p.strip().strip("'\"") for p in permitted.split(",") if p.strip()]
    if found and candidates:
        close = difflib.get_close_matches(str(found), candidates, n=1, cutoff=0.5)
        if close:
            message += f" (did you mean {close[0]!r}?)"
    return message


def _known_keys_at(
    model: type[BaseModel], data: Any, loc: tuple[Any, ...]
) -> list[str]:
    """Walk the schema along a validated document path to list field names.

    Discriminated unions are resolved by reading the ``type`` value in the
    raw document ``data`` at that position.
    """
    annotation: Any = model
    node: Any = data
    for part in loc:
        if isinstance(part, int):
            annotation = _list_item(annotation)
            node = node[part] if isinstance(node, list) and part < len(node) else None
            continue
        current = _resolve_model(annotation, node)
        if current is None:
            return []
        if part in current.model_fields:
            annotation = current.model_fields[part].annotation
            node = node.get(part) if isinstance(node, dict) else None
        elif isinstance(node, dict) and node.get("type") == part:
            # Pydantic inserts the discriminator tag into the error location.
            annotation = current
        else:
            return []
    current = _resolve_model(annotation, node)
    return list(current.model_fields) if current is not None else []


def _unwrap(annotation: Any) -> Any:
    """Strip ``Annotated`` metadata from a type."""
    while typing.get_origin(annotation) is typing.Annotated:
        annotation = typing.get_args(annotation)[0]
    return annotation


def _is_model(annotation: Any) -> bool:
    return isinstance(annotation, type) and issubclass(annotation, BaseModel)


def _list_item(annotation: Any) -> Any:
    """Return the element type of a (possibly optional) list annotation."""
    annotation = _unwrap(annotation)
    for candidate in (annotation, *typing.get_args(annotation)):
        candidate = _unwrap(candidate)
        if typing.get_origin(candidate) is list:
            return typing.get_args(candidate)[0]
    return None


def _resolve_model(annotation: Any, node: Any) -> type[BaseModel] | None:
    """Reduce an annotation to the concrete model for the given data."""
    annotation = _unwrap(annotation)
    if _is_model(annotation):
        return annotation
    models = [
        arg for arg in map(_unwrap, typing.get_args(annotation)) if _is_model(arg)
    ]
    if len(models) == 1:
        return models[0]
    if isinstance(node, dict) and "type" in node:
        for candidate in models:
            tag = candidate.model_fields.get("type")
            if tag is not None and tag.default == node["type"]:
                return candidate
    return None
