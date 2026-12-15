#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of
#  Colorado at Boulder
#
#  See LICENSE for full terms.

"""Hinged structure: an appendage that stores and returns angular momentum.

A declared hinge is a real dynamic element: it is in the vehicle's mass
properties, it swings with a period set by its own stiffness and inertia, and
it trades momentum with the bus. A stiffened hinge settles at its reference
angle; an undamped one keeps its swing.

The recorder stream is the hinge angle and rate, so pointing error can be
attributed to the structure instead of to the estimator.
"""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

INIT_ANGLE_DEG = 5.0


def document(hinges: list[dict] | None, *, rate: list[float] | None = None) -> dict:
    """One 500 kg bus, optionally with hinged appendages and a body rate."""
    craft = {
        "name": "sc1",
        "hub": {"mass": 500.0, "inertia": {"ixx": 100.0, "iyy": 90.0, "izz": 80.0}},
        "orbit": {"type": "elements", "elements": {"a": 7000e3}},
    }
    if rate is not None:
        craft["attitude"] = {"initial": {"omega_BN_B": rate}}
    if hinges:
        craft["hinge"] = hinges
    return {
        "simulation": {"duration": 200.0, "dt": {"dynamics": 0.05}},
        "spacecraft": [craft],
    }


def panel(**fields) -> dict:
    """A 20 kg panel on a 50 N·m/rad hinge, released 5 deg off reference."""
    hinge = {
        "name": "array",
        "mass_kg": 20.0,
        "com_distance_m": 1.5,
        "inertia_kg_m2": [1.0, 1.0, 1.0],
        "stiffness_Nm_per_rad": 50.0,
        "damping_Nm_s_per_rad": 0.0,
        "angle_init_deg": INIT_ANGLE_DEG,
    }
    hinge.update(fields)
    return hinge


def hinge_frame(vehicle: dict, name: str = "array") -> pd.DataFrame:
    """The recorded hinge states of a flown document."""
    result = ScenarioRunner(validate_scenario(vehicle)).run(duration=200.0)
    return result.frames[f"sc1.hinge_{name}"]


def peaks(frame: pd.DataFrame) -> np.ndarray:
    """Local maxima of the hinge angle, ignoring the noise floor."""
    angle = frame["theta"].to_numpy()
    return np.array(
        [
            angle[i]
            for i in range(1, len(angle) - 1)
            if angle[i] > angle[i - 1] and angle[i] >= angle[i + 1] and angle[i] > 1e-4
        ]
    )


def flown(hinges: list[dict] | None, seconds: float, rate: list[float] | None = None):
    """Fly a document for ``seconds`` and return its frames."""
    return (
        ScenarioRunner(validate_scenario(document(hinges, rate=rate)))
        .run(duration=seconds)
        .frames
    )


class TestAbsenceLaw:
    def test_no_hinge_declared_builds_no_module(self):
        rigid = ScenarioRunner(validate_scenario(document(None))).build()
        flexed = ScenarioRunner(validate_scenario(document([panel()]))).build()
        added = set(flexed.context.modules_by_tag) - set(rigid.context.modules_by_tag)
        assert added == {"sc1_array"}

    def test_no_hinge_declared_records_no_hinge_stream(self):
        rigid = flown(None, 20.0)
        flexed = flown([panel()], 20.0)
        added = set(flexed) - set(rigid)
        assert added == {"sc1.hinge_array"}


class TestLaws:
    def test_duplicate_hinge_names_are_refused(self):
        with pytest.raises(ConfigError, match="duplicate component names"):
            validate_scenario(document([panel(), panel()]))

    def test_a_massless_appendage_is_refused(self):
        with pytest.raises(ConfigError):
            validate_scenario(document([panel(mass_kg=0.0)]))

    def test_a_zero_inertia_is_refused(self):
        with pytest.raises(ConfigError):
            validate_scenario(document([panel(inertia_kg_m2=[0.0, 1.0, 1.0])]))


class TestPanelDynamics:
    def test_the_panel_is_in_the_vehicle_mass(self):
        rigid = ScenarioRunner(validate_scenario(document(None))).build()
        rigid.context.sim.InitializeSimulation()
        before = rigid.context.bundles["sc1"].sc.scMassOutMsg.read().massSC
        flexed = ScenarioRunner(validate_scenario(document([panel()]))).build()
        flexed.context.sim.InitializeSimulation()
        after = flexed.context.bundles["sc1"].sc.scMassOutMsg.read().massSC
        assert before == pytest.approx(500.0)
        assert after == pytest.approx(520.0)

    def test_an_undamped_panel_keeps_its_swing(self):
        frame = hinge_frame(document([panel()]))
        angle = frame["theta"].to_numpy()
        # The hinge is initialized from the declaration, not from a zeroed
        # message: its first sample is the declared angle.
        assert angle[0] == pytest.approx(np.radians(INIT_ANGLE_DEG), rel=1e-9)
        maxima = peaks(frame)
        assert len(maxima) > 10, "the panel never oscillated"
        assert maxima[0] == pytest.approx(np.radians(INIT_ANGLE_DEG), rel=0.02)
        assert maxima[-1] == pytest.approx(maxima[1], rel=0.02)
        assert angle.min() == pytest.approx(-np.radians(INIT_ANGLE_DEG), rel=0.02)

    def test_damping_leaves_the_panel_at_its_reference(self):
        frame = hinge_frame(document([panel(damping_Nm_s_per_rad=2.0)]))
        maxima = peaks(frame)
        assert maxima[1] > maxima[len(maxima) // 2] > maxima[-1]
        assert abs(frame["theta"].to_numpy()[-1]) < 1e-3
        assert abs(frame["thetaDot"].to_numpy()[-1]) < 1e-3

    def test_a_swinging_panel_moves_the_bus(self):
        """The panel is coupled, not decorative: the hub answers for it."""
        tumbling = [0.02, 0.01, 0.005]
        rigid = flown(None, 120.0, rate=tumbling)
        flexed = flown([panel(angle_init_deg=8.0)], 120.0, rate=tumbling)
        columns = [f"sigma_BN[{i}]" for i in range(3)]
        gap = np.abs(
            flexed["sc1.state"][columns].to_numpy()
            - rigid["sc1.state"][columns].to_numpy()
        ).max()
        assert gap > 0.05, "the hub never felt the panel"
        spin = [f"omega_BN_B[{i}]" for i in range(3)]
        rigid_drift = np.abs(
            rigid["sc1.state"][spin].to_numpy()[-1]
            - rigid["sc1.state"][spin].to_numpy()[1]
        ).max()
        flexed_drift = np.abs(
            flexed["sc1.state"][spin].to_numpy()[-1]
            - flexed["sc1.state"][spin].to_numpy()[1]
        ).max()
        assert flexed_drift > 5.0 * rigid_drift
