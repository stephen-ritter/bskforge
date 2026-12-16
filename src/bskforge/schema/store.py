#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Onboard data recorder: ``[[store]]``."""

from __future__ import annotations

from pydantic import Field

from bskforge.schema.base import ScenarioModel


class StoreSection(ScenarioModel):
    """``[[store]]``: one payload's recorder on one vehicle.

    Bounded by both volume and file count, since frame size varies with the
    scene. All cameras of one payload share the store.

    Attributes:
        parent: Vehicle whose recorder this is (a ``[[spacecraft]]`` name).
        payload: The payload that owns the data.
        capacity_files: Files held before the oldest confirmed-received file is
            removed.
    """

    parent: str
    payload: str = "cam"
    capacity_bytes: int = Field(
        gt=0, description="Recorder capacity [bytes]; 0 stores nothing"
    )
    capacity_files: int = Field(
        gt=0, description="Files the store holds before the oldest makes room"
    )
