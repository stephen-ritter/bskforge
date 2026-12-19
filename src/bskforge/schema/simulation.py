#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Top-level ``[simulation]`` section models."""

from __future__ import annotations

from typing import Literal

from pydantic import Field

from bskforge.schema.base import ScenarioModel


class DtConfig(ScenarioModel):
    """Task rates for the simulation processes.

    Attributes:
        dynamics: Integration rate for the dynamics process.
        fsw: Execution rate for the flight-software process.
    """

    dynamics: float = Field(0.1, gt=0, description="Dynamics task rate [s]")
    fsw: float = Field(1.0, gt=0, description="FSW task rate [s]")


class SimulationSection(ScenarioModel):
    """``[simulation]``: global run parameters.

    Attributes:
        name: Human-readable label used for outputs.
        duration: Total simulated time.
        dt: Dynamics and FSW task rates.
        integrator: Each vehicle's state integrator; unset keeps Basilisk's
            RK4. Vehicles joined by ``[[constraints]]`` use RKF45, and those
            with drag density noise a stochastic integrator.
        seed: Seed of the stochastic integrators; unset draws a new one each
            run. Each vehicle adds its index.
    """

    name: str = "bskforge_scenario"
    duration: float = Field(600.0, gt=0, description="Simulated duration [s]")
    dt: DtConfig = Field(default_factory=DtConfig)
    integrator: Literal["euler", "rk2", "rk4", "rkf45", "rkf78"] | None = None
    seed: int | None = Field(None, ge=0)
