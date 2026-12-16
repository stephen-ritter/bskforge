#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Single-step helpers for harnesses that drive the simulation themselves.

Basilisk checks events only inside ``ExecuteSimulation()``; ``step_processes``
checks them before each ``SingleStepProcesses()`` scan, at the same point.
"""

from __future__ import annotations

from Basilisk.utilities import SimulationBaseClass


def run_events(sim: SimulationBaseClass.SimBaseClass) -> None:
    """Check every active event once, at the current simulated time.

    An action that changes which events are active takes effect on the next call.
    """
    now = sim.TotalSim.CurrentNanos
    for event in sim.activeEvents():
        if event.shouldBeChecked(now):
            event.checkEvent(sim)


def step_processes(sim: SimulationBaseClass.SimBaseClass) -> None:
    """Advance one Basilisk process scan, events included."""
    run_events(sim)
    sim.TotalSim.SingleStepProcesses()


__all__ = ["run_events", "step_processes"]
