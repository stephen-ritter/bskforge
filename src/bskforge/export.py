#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Data export: Basilisk recorders → pandas frames → CSV/parquet/npz files.

Recorder fields are discovered from the recorder's own storage vectors.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

from bskforge.build.context import RecorderSpec
from bskforge.schema.root import ScenarioConfig

_NS_TO_S = 1e-9


def frames_from_recorders(recorders: list[RecorderSpec]) -> dict[str, pd.DataFrame]:
    """Convert recorder logs into per-stream pandas frames.

    Args:
        recorders: Registered recorders from a built scenario.

    Returns:
        Mapping of stream key (e.g. ``"sc1.state"``) to a DataFrame with a
        ``time`` column in seconds plus one column per recorded payload
        field (array fields expand to ``field[i]``).
    """
    frames: dict[str, pd.DataFrame] = {}
    for spec in recorders:
        frame = _frame(spec.recorder)
        if not frame.empty:
            frames[spec.key] = frame
    return frames


def _cumulative_impulse(frame: pd.DataFrame) -> np.ndarray:
    """Integrate the magnitude of a recorded force column, in N s."""
    axes = [f"forceRequestInertial[{i}]" for i in range(3)]
    magnitude = np.linalg.norm(frame[axes].to_numpy(float), axis=1)
    time = frame["time"].to_numpy(float)
    steps = np.zeros(len(time))
    steps[1:] = 0.5 * (magnitude[1:] + magnitude[:-1]) * np.diff(time)
    return np.cumsum(steps)


def hold_frames(
    frames: dict[str, pd.DataFrame], config: ScenarioConfig
) -> dict[str, pd.DataFrame]:
    """Add each holding vehicle's station-keeping budget as ``<name>.hold``.

    ``demanded_impulse_Ns`` is what the controller requested and
    ``applied_impulse_Ns`` what the dynamics received; they differ by the
    demand that falls while the deadband rests and by thruster pulse
    quantisation. Under ideal force authority ``pulses_open`` is
    zero and ``fuel_kg`` is constant.

    Args:
        frames: Streams from :func:`frames_from_recorders`.
        config: Scenario configuration, which names the holding vehicles.

    Returns:
        One DataFrame per vehicle declaring ``[spacecraft.fsw.translation]``.
    """
    budgets: dict[str, pd.DataFrame] = {}
    for sc in config.spacecraft:
        if sc.fsw is None or sc.fsw.translation is None:
            continue
        name = sc.name
        demand = frames.get(f"{name}.hold_demand")
        applied = frames.get(f"{name}.hold_applied")
        pulses = frames.get(f"{name}.hold_pulses")
        if demand is None or applied is None or pulses is None:
            continue
        frame = pd.DataFrame({"time": demand["time"].to_numpy(float)})
        frame["demanded_impulse_Ns"] = _cumulative_impulse(demand)
        frame["applied_impulse_Ns"] = _cumulative_impulse(applied)
        columns = [c for c in pulses.columns if c.startswith("OnTimeRequest")]
        on_times = pulses[columns].to_numpy(float)
        frame["on_time_s"] = on_times.sum(axis=1)
        frame["pulses_open"] = (on_times > 0.0).sum(axis=1)
        frame["firing_decisions"] = np.cumsum((on_times > 0.0).any(axis=1))
        fuel = frames.get(f"{name}.fuel")
        if fuel is not None:
            mass = next((c for c in fuel.columns if "mass" in c.lower()), None)
            if mass is not None:
                times = fuel["time"].to_numpy(float)
                series = fuel[mass].to_numpy(float)
                # Samples before the tank's first write read zero.
                published = np.flatnonzero(series > 0.0)
                if published.size:
                    start = int(published[0])
                    frame["fuel_kg"] = np.interp(
                        frame["time"], times[start:], series[start:]
                    )
                    frame["fuel_used_kg"] = float(series[start]) - frame["fuel_kg"]
        budgets[f"{name}.hold"] = frame
    return budgets


def write_frames(
    frames: dict[str, pd.DataFrame], directory: Path, format: str = "csv"
) -> list[Path]:
    """Write frames to ``directory`` in the chosen container format.

    Args:
        frames: Streams from :func:`frames_from_recorders`.
        directory: Output directory (created if needed).
        format: ``"csv"``, ``"parquet"`` or ``"npz"``.

    Returns:
        Paths of the files written.
    """
    directory.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    for key, frame in frames.items():
        if frame.empty:
            continue
        safe = key.replace("/", "_")
        if format == "csv":
            path = directory / f"{safe}.csv"
            frame.to_csv(path, index=False)
        elif format == "parquet":
            path = directory / f"{safe}.parquet"
            frame.to_parquet(path, index=False)
        elif format == "npz":
            path = directory / f"{safe}.npz"
            np.savez(path, **{c: frame[c].to_numpy() for c in frame.columns})
        else:  # pragma: no cover - guarded by schema Literal
            raise ValueError(f"unsupported export format {format!r}")
        written.append(path)
    return written


def _frame(recorder: Any) -> pd.DataFrame:
    """Build one DataFrame from a Basilisk recorder's field vectors."""
    if recorder.size() == 0:
        return pd.DataFrame()
    columns: dict[str, Any] = {
        "time": np.asarray(recorder.times(), dtype=float) * _NS_TO_S
    }
    for field in _recorded_fields(recorder):
        array = _field_array(recorder, field)
        if array is None:
            continue
        if array.ndim == 1:
            columns[field] = array
        else:
            # A matrix per sample becomes its row-major elements.
            array = array.reshape(len(array), -1)
            for index in range(array.shape[1]):
                columns[f"{field}[{index}]"] = array[:, index]
    return pd.DataFrame(columns)


def _field_array(recorder: Any, field: str) -> np.ndarray | None:
    """One field's samples as floats; a list that grows pads with NaN.

    Returns None for a field that is not numeric.
    """
    try:
        return np.asarray(getattr(recorder, field), dtype=float)
    except ValueError:
        rows = getattr(recorder, f"_{field}_list", None)
        if rows is None:
            return None
        try:
            samples = [np.asarray(row, dtype=float).ravel() for row in rows()]
        except ValueError:
            return None
        width = max((len(row) for row in samples), default=0)
        array = np.full((len(samples), width), np.nan)
        for index, row in enumerate(samples):
            array[index, : len(row)] = row
        return array


def _recorded_fields(recorder: Any) -> list[str]:
    """List payload field names backed by recorder storage.

    Float fields have ``_<name>_array`` storage; integer fields and fixed-width
    list fields are only a public array holding one row per sample; a list whose
    length varies has ``_<name>_list`` storage.
    """
    fields = set()
    samples = recorder.size()
    for name in dir(recorder):
        if name.startswith("_") and name.endswith("_array"):
            fields.add(name[1 : -len("_array")])
        elif not name.startswith("_") and name not in _RECORDER_ATTRIBUTES:
            try:
                value = getattr(recorder, name, None)
            except ValueError:
                # A list whose length varies between samples.
                if hasattr(recorder, f"_{name}_list"):
                    fields.add(name)
                continue
            if (
                isinstance(value, np.ndarray)
                and value.dtype.kind in "biuf"
                and value.shape[:1] == (samples,)
            ):
                fields.add(name)
    return sorted(fields)


#: Recorder attributes that are not payload fields.
_RECORDER_ATTRIBUTES = frozenset(
    {"this", "thisown", "bskLogger", "moduleID", "RNGSeed"}
)
