#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""``type = "omm"`` orbits: a vehicle's state from an Orbit Mean-Elements Message."""

from __future__ import annotations

import datetime as dt
from typing import Any

from Basilisk.utilities import ommHandling, orbitalMotion, simHelpers

from bskforge.build.context import SimContext
from bskforge.errors import BuildError
from bskforge.schema.orbit import OmmOrbit

#: Largest difference between the scenario's epoch and the record's [s].
EPOCH_TOLERANCE_S = 1.0


def omm_state(ctx: SimContext, orbit: OmmOrbit) -> tuple[list[float], list[float]]:
    """J2000 position and velocity of the record at its epoch [m, m/s]."""
    central = ctx.config.world.central_body.lower()
    if central != "earth":
        raise BuildError(f"an omm orbit is about Earth; the central body is {central}")
    record = _record(ctx, orbit)
    _check_epoch(ctx, record)
    # ommHandling forms the elements with this value of mu.
    mu = orbitalMotion.MU_EARTH * 1e9
    r_N, v_N = orbitalMotion.elem2rv(mu, record.oe)
    return [float(c) for c in r_N], [float(c) for c in v_N]


def _record(ctx: SimContext, orbit: OmmOrbit) -> Any:
    """The one record of the file the orbit names."""
    path = ctx.scenario_path(orbit.file)
    try:
        records = ommHandling.satOmm2elem(str(path))
    except (OSError, ValueError) as exc:
        raise BuildError(f"cannot read the omm orbit {orbit.file!r}: {exc}") from exc
    names = [f"{r.satName} ({r.noradID or 'no catalog number'})" for r in records]
    if orbit.norad_id is not None:
        wanted = orbit.norad_id.lstrip("+0")
        records = [r for r in records if r.noradID.lstrip("+0") == wanted]
    elif orbit.object_name is not None:
        records = [r for r in records if r.satName == orbit.object_name]
    if len(records) != 1:
        raise BuildError(
            f"{len(records)} records of {orbit.file!r} match the omm orbit; pick one "
            f"by norad_id or object_name: {', '.join(names)}"
        )
    return records[0]


def _check_epoch(ctx: SimContext, record: Any) -> None:
    """Refuse a scenario that starts at another time than the record's state."""
    wanted = record.ommEpoch.replace(tzinfo=None)
    advice = f'set [world].epoch = "{wanted:%Y-%m-%d %H:%M:%S.%f} UTC"'
    epoch = ctx.config.world.epoch
    if epoch is None:
        raise BuildError(f"the omm orbit is a state at a date; {advice}")
    utc = simHelpers.timeStringToGregorianUTCMsg(epoch).read()
    start = dt.datetime(utc.year, utc.month, utc.day, utc.hours, utc.minutes)
    start += dt.timedelta(seconds=float(utc.seconds))
    if abs((start - wanted).total_seconds()) > EPOCH_TOLERANCE_S:
        raise BuildError(
            f"the scenario starts at {start} UTC and the omm orbit is the state of "
            f"{record.satName} at {wanted} UTC; {advice}"
        )
