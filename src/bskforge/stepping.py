#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Stepping for harnesses that drive the plant themselves.

Basilisk checks events only inside ``ExecuteSimulation()``. A harness that calls
``TotalSim.SingleStepProcesses()`` -- a lockstep rig, an acceptance probe, a
hardware-in-the-loop bridge -- never checks one, so every event the scenario
declared stays silently inert. ``step_processes`` puts the check back on the
scan, at the point ``ExecuteSimulation()`` makes it: verdicts at ``t`` act on
the plant before the scan that leaves ``t``.
"""

from __future__ import annotations

from Basilisk.utilities import SimulationBaseClass


def run_events(sim: SimulationBaseClass.SimBaseClass) -> None:
    """Check every active event once, at the current simulated time.

    ``activeEvents()`` returns an immutable snapshot, so an action that changes
    which events are active takes effect on the next call rather than re-opening
    the one that ran -- the same at-most-once-per-cycle rule
    ``ExecuteSimulation()`` enforces.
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
