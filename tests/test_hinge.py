#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Hinged appendages: coupled dynamics that exchange angular momentum with the bus.

A damped hinge settles at its reference angle; an undamped one keeps swinging.
"""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from bskforge.build.context import DYN_TASK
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
    """The recorded hinge states of a run."""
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
    """Run a document for ``seconds`` and return its frames."""
    return (
        ScenarioRunner(validate_scenario(document(hinges, rate=rate)))
        .run(duration=seconds)
        .frames
    )


class TestAbsentSection:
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


class TestValidation:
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
        # The first sample is the declared initial angle.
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
        """A swinging panel changes the hub's attitude motion."""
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


def test_the_panel_lies_along_minus_s1_from_its_hinge():
    """The panel's center of mass is ``com_distance_m`` along ``-s1`` from the hinge."""
    vehicle = document([panel(angle_init_deg=0.0, hinge_location_B=[0.5, 0.0, 0.0])])
    built = ScenarioRunner(validate_scenario(vehicle)).build()
    ctx = built.context
    # The panel writes its state log only while something subscribes to it.
    log = ctx.modules_by_tag["sc1_array"].hingedRigidBodyConfigLogOutMsg.recorder()
    ctx.sim.AddModelToTask(DYN_TASK, log)
    ctx.sim.InitializeSimulation()
    ctx.sim.ConfigureStopTime(int(0.2e9))
    ctx.sim.ExecuteSimulation()
    hub = ctx.bundles["sc1"].sc.scStateOutMsg.read()
    offset = np.subtract(log.r_BN_N[-1], hub.r_BN_N)
    assert offset == pytest.approx([0.5 - 1.5, 0.0, 0.0], abs=1e-6), offset
