#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Pointing modes of one vehicle: switch the reference and set its parameters.

Every mode's guidance module runs from the start; a switch re-subscribes the
tracking error (or the control input, for a mode that emits the error itself)
to the active mode. Call these between simulation steps.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from typing import Any

from bskforge.errors import ModeError
from bskforge.schema.fsw import (
    GuidanceConfig,
    ParameterKind,
    did_you_mean,
    runtime_parameters,
)


@dataclass
class GuidanceMode:
    """One built mode.

    Attributes:
        name: Mode name from the scenario.
        config: The mode's guidance block.
        module: The Basilisk guidance module.
        out_msg: Its output: an ``AttRefMsg`` or, for ``kind == "guid"``, an
            ``AttGuidMsg``.
        kind: ``"ref"`` or ``"guid"``.
        handles: Objects the runtime parameters act on.
    """

    name: str
    config: GuidanceConfig
    module: Any
    out_msg: Any
    kind: str
    handles: dict[str, Any] = field(default_factory=dict)

    @property
    def parameters(self) -> dict[str, ParameterKind]:
        """Runtime parameter names and kinds for this mode."""
        return runtime_parameters(self.config)


class FswModes:
    """The modes of one vehicle and the one control chain they share.

    Args:
        vehicle: Vehicle name, for error messages.
        modes: Built modes in scenario order.
        default: Name of the mode wired at build.
        tracking_error: The shared ``attTrackingError`` module, or ``None``
            when every mode emits its error directly.
        error_inputs: Message readers that take the active tracking error.
        target_msgs: Translation message of every vehicle a ``vehiclePoint``
            mode may switch to, by name.
    """

    def __init__(
        self,
        vehicle: str,
        modes: list[GuidanceMode],
        default: str,
        tracking_error: Any,
        error_inputs: list[Any],
        target_msgs: Mapping[str, Any],
    ) -> None:
        """Hold the built modes; the default mode is the active one."""
        self.vehicle = vehicle
        self._modes = {mode.name: mode for mode in modes}
        self._tracking_error = tracking_error
        self._error_inputs = list(error_inputs)
        self._target_msgs = dict(target_msgs)
        self._active = default
        self.switches = 0

    @property
    def names(self) -> list[str]:
        """Mode names in scenario order."""
        return list(self._modes)

    @property
    def active(self) -> str:
        """Name of the mode the controller follows."""
        return self._active

    def mode(self, name: str) -> GuidanceMode:
        """Return the built mode ``name``.

        Raises:
            ModeError: No such mode.
        """
        found = self._modes.get(name)
        if found is None:
            raise ModeError(
                f"spacecraft {self.vehicle!r}: no mode {name!r}"
                f"{did_you_mean(name, self.names)}; modes: {self.names}"
            )
        return found

    def parameters(self, name: str) -> dict[str, ParameterKind]:
        """Return the runtime parameters of mode ``name`` and their kinds."""
        return self.mode(name).parameters

    def values(self, name: str) -> dict[str, Any]:
        """Return the current value of every runtime parameter of mode ``name``."""
        mode = self.mode(name)
        out: dict[str, Any] = {}
        for param in mode.parameters:
            out[param] = _READERS[param](mode)
        return out

    def select(self, name: str, **params: Any) -> None:
        """Make ``name`` the active mode, after applying ``params`` to it.

        Raises:
            ModeError: Unknown mode, parameter or value; nothing changes then.
        """
        mode = self.mode(name)
        self.set_parameters(name, **params)
        if mode.kind == "ref":
            self._tracking_error.attRefInMsg.subscribeTo(mode.out_msg)
            source = self._tracking_error.attGuidOutMsg
        else:
            source = mode.out_msg
        for reader in self._error_inputs:
            reader.subscribeTo(source)
        if name != self._active:
            self.switches += 1
        self._active = name

    def set_parameters(self, name: str, **params: Any) -> None:
        """Set runtime parameters of mode ``name``, active or not.

        Every value is checked before any is applied.

        Raises:
            ModeError: Unknown parameter or out-of-range value.
        """
        mode = self.mode(name)
        known = mode.parameters
        checked: dict[str, Any] = {}
        for param, value in params.items():
            kind = known.get(param)
            if kind is None:
                options = sorted(known)
                raise ModeError(
                    f"spacecraft {self.vehicle!r}: mode {name!r} "
                    f"({mode.config.type}) has no parameter {param!r}"
                    f"{did_you_mean(param, options)}; parameters: "
                    f"{options or 'none'}"
                )
            checked[param] = self._check(name, param, kind, value)
        for param, value in checked.items():
            _WRITERS[param](mode, value, self._target_msgs)

    def add_error_input(self, reader: Any) -> None:
        """Make ``reader`` follow the active tracking error from here on."""
        reader.subscribeTo(self.guidance_msg)
        self._error_inputs.append(reader)

    @property
    def guidance_msg(self) -> Any:
        """The ``AttGuidMsg`` the controller reads in the active mode."""
        mode = self._modes[self._active]
        if mode.kind == "ref":
            return self._tracking_error.attGuidOutMsg
        return mode.out_msg

    @property
    def reference_msg(self) -> Any:
        """The active mode's ``AttRefMsg``; ``None`` for a mode that emits the error."""
        mode = self._modes[self._active]
        return mode.out_msg if mode.kind == "ref" else None

    def _check(self, name: str, param: str, kind: ParameterKind, value: Any) -> Any:
        """Return ``value`` in its stored form, or raise naming what is wrong."""
        label = f"spacecraft {self.vehicle!r}: mode {name!r} parameter {param!r}"
        if kind == "vehicle":
            target = str(value)
            options = sorted(self._target_msgs)
            if target not in self._target_msgs:
                raise ModeError(
                    f"{label}: {target!r} is not a vehicle this mode can point at"
                    f"{did_you_mean(target, options)}; vehicles: {options}"
                )
            return target
        if kind == "vec3":
            try:
                vector = [float(v) for v in value]
            except (TypeError, ValueError) as exc:
                raise ModeError(f"{label}: expected 3 numbers, got {value!r}") from exc
            if len(vector) != 3 or not all(math.isfinite(v) for v in vector):
                raise ModeError(f"{label}: expected 3 finite numbers, got {value!r}")
            return vector
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise ModeError(f"{label}: expected a number, got {value!r}") from exc
        bounds = _BOUNDS.get(param, (-math.inf, math.inf))
        if not math.isfinite(number) or not bounds[0] <= number <= bounds[1]:
            raise ModeError(
                f"{label}: {number!r} is outside [{bounds[0]:g}, {bounds[1]:g}]"
            )
        return number


#: Accepted range of each numeric parameter.
_BOUNDS: dict[str, tuple[float, float]] = {
    "lat": (-90.0, 90.0),
    "lon": (-360.0, 360.0),
    "alt": (-1.0e4, 1.0e8),
}


def _set_point(mode: GuidanceMode, index: int, value: float) -> None:
    writer = mode.handles["ground_state"]
    point = list(writer.point)
    point[index] = value
    writer.set_point(*point)


def _set_target_position(mode: GuidanceMode, value: list[float]) -> None:
    from Basilisk.architecture import messaging

    payload = messaging.NavTransMsgPayload()
    payload.r_BN_N = value
    mode.handles["target_msg"].write(payload)
    # The message keeps pointers into the payload, so the payload stays referenced.
    mode.handles.update(payload=payload, target_position_N=value)


def _set_target(mode: GuidanceMode, value: str, targets: Mapping[str, Any]) -> None:
    mode.module.scTargetInMsg.subscribeTo(targets[value])
    mode.handles["target"] = value


_WRITERS: dict[str, Callable[[GuidanceMode, Any, Mapping[str, Any]], None]] = {
    "sigma_R0N": lambda mode, value, _: setattr(mode.module, "sigma_R0N", value),
    "lat": lambda mode, value, _: _set_point(mode, 0, value),
    "lon": lambda mode, value, _: _set_point(mode, 1, value),
    "alt": lambda mode, value, _: _set_point(mode, 2, value),
    "target_position_N": lambda mode, value, _: _set_target_position(mode, value),
    "target": _set_target,
}

_READERS: dict[str, Callable[[GuidanceMode], Any]] = {
    "sigma_R0N": lambda mode: [float(v) for v in mode.module.sigma_R0N],
    "lat": lambda mode: float(mode.handles["ground_state"].point[0]),
    "lon": lambda mode: float(mode.handles["ground_state"].point[1]),
    "alt": lambda mode: float(mode.handles["ground_state"].point[2]),
    "target_position_N": lambda mode: list(mode.handles["target_position_N"]),
    "target": lambda mode: mode.handles["target"],
}
