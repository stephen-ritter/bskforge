"""Faceted SRP, spin guidance, mrpPDRust, boresights, elements, merged states, Δv."""

from __future__ import annotations

import math

import numpy as np
import pytest

from bskforge.build import build_scenario
from bskforge.errors import BuildError, ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

HUB = {"mass": 100.0, "inertia": {"ixx": 100.0, "iyy": 100.0, "izz": 100.0}}
ORBIT = {"type": "elements", "elements": {"a": 7.0e6, "e": 0.01, "i": 30.0}}
NORMALS = ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1])


def run(doc: dict) -> dict:
    """Run ``doc`` and return its streams."""
    return ScenarioRunner(validate_scenario(doc)).run().frames


def last(frames: dict, stream: str, name: str) -> np.ndarray:
    """The last sample of a three-component column."""
    return frames[stream][[f"{name}[{i}]" for i in range(3)]].iloc[-1].to_numpy(float)


def test_surface_srp_matches_the_fixed_facet_model() -> None:
    """facetedSRPEffector on a fixed cube moves the orbit as facetSRP does."""

    def light(name: str, disturbance: dict, **extra: object) -> dict:
        return {
            "name": name,
            "hub": {"mass": 10.0, "inertia": {"ixx": 1, "iyy": 1, "izz": 1}},
            "orbit": {"type": "elements", "elements": {"a": 4.2e7}},
            "disturbances": [disturbance] if disturbance else [],
            **extra,
        }

    fixed = [
        {"area": 10.0, "nHat_B": n, "location_B": [0.1 * x for x in n]} for n in NORMALS
    ]
    surface = [
        {"area": 10.0, "normal_B": n, "location_B": [0.1 * x for x in n]}
        for n in NORMALS
    ]
    srp = {"type": "solarRadiationPressure"}
    frames = run(
        {
            "simulation": {"duration": 3600.0, "dt": {"dynamics": 1.0, "fsw": 1.0}},
            "world": {"sun": {"position": [1.496e11, 0.0, 0.0]}},
            "spacecraft": [
                light("bare", {}),
                light("fixed", srp | {"model": "faceted", "facets": fixed}),
                light(
                    "surface", srp | {"model": "surface"}, surface={"facets": surface}
                ),
            ],
        }
    )
    bare = last(frames, "bare.state", "r_BN_N")
    drift = {
        name: np.linalg.norm(last(frames, f"{name}.state", "r_BN_N") - bare)
        for name in ("fixed", "surface")
    }
    assert drift["fixed"] > 10.0, f"solar pressure moved the orbit {drift['fixed']} m"
    assert drift["surface"] == pytest.approx(drift["fixed"], rel=0.02), drift


@pytest.mark.parametrize("control", ["mrpPD", "mrpPDRust"])
def test_spin_guidance_holds_the_commanded_rate(control: str) -> None:
    """inertial3DSpin under either PD build settles on a 0.5 deg/s spin."""
    frames = run(
        {
            "simulation": {"duration": 600.0},
            "spacecraft": [
                {
                    "name": "sc",
                    "hub": HUB,
                    "orbit": ORBIT,
                    "fsw": {
                        "estimator": {"type": "simpleNav"},
                        "guidance": {
                            "type": "inertial3DSpin",
                            "rate_deg_s": [0, 0, 0.5],
                        },
                        "control": {"type": control, "k": 5.0, "p": 50.0},
                    },
                }
            ],
        }
    )
    rate = np.degrees(last(frames, "sc.state", "omega_BN_B"))
    assert np.allclose(rate, [0.0, 0.0, 0.5], atol=2e-3), f"rate {rate} deg/s"


def outputs_doc() -> dict:
    """A pushed vehicle with boresights, elements and Δv, and a second vehicle."""
    return {
        "simulation": {"duration": 100.0},
        "world": {"sun": {"position": [1.496e11, 0.0, 0.0]}},
        "spacecraft": [
            {
                "name": "a",
                "hub": HUB,
                "orbit": ORBIT,
                "elements": True,
                "boresights": [
                    {"name": "x_sun", "boresight_B": [1, 0, 0], "body": "sun"},
                    {"name": "y_up", "boresight_B": [0, 1, 0], "heading_N": [0, 0, 1]},
                ],
                "sensors": [{"type": "imuSensor", "name": "imu"}],
                "disturbances": [
                    {
                        "type": "externalTorque",
                        "name": "push",
                        "torque_B": [0, 0, 0],
                        "force_B": [1.0, 0, 0],
                    }
                ],
                "fsw": {"dv_accumulation": {}},
            },
            {
                "name": "b",
                "hub": HUB,
                "orbit": {"type": "elements", "elements": {"a": 7.1e6}},
            },
        ],
        "merged_states": [{"name": "ab", "attitude": "a", "translation": "b"}],
    }


def test_derived_streams_describe_the_vehicle() -> None:
    """Boresight angles, elements, a merged state and IMU Δv come out as computed."""
    frames = run(outputs_doc())
    sun = frames["a.boresight_x_sun"]["missAngle"].iloc[-1]
    up = frames["a.boresight_y_up"]["missAngle"].iloc[-1]
    assert sun < 1e-4, f"+x is {sun} rad off the Sun"
    assert up == pytest.approx(math.pi / 2, abs=1e-9), f"+y is {up} rad off +z"
    elements = frames["a.elements"].iloc[-1]
    assert elements["e"] == pytest.approx(0.01, abs=1e-3)
    assert elements["i"] == pytest.approx(math.radians(30.0), abs=1e-6)
    merged = frames["ab.state"]
    assert np.allclose(
        last(frames, "ab.state", "r_BN_N"), last(frames, "b.state", "r_BN_N")
    )
    assert np.allclose(
        merged[[f"sigma_BN[{i}]" for i in range(3)]].iloc[-1],
        frames["a.state"][[f"sigma_BN[{i}]" for i in range(3)]].iloc[-1],
    )
    dv = last(frames, "a.accumulated_dv", "vehAccumDV")
    assert dv == pytest.approx([1.0, 0.0, 0.0], abs=0.02), f"Δv {dv} m/s"


def test_dv_accumulation_names_a_missing_imu() -> None:
    """Accumulating from an IMU the vehicle lacks is a build error naming it."""
    doc = outputs_doc()
    doc["spacecraft"][0]["fsw"]["dv_accumulation"] = {"imu": "imu2"}
    with pytest.raises(BuildError, match="reads imuSensor 'imu2'"):
        build_scenario(validate_scenario(doc))


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (
            lambda d: d["spacecraft"][0]["disturbances"].append(
                {"type": "solarRadiationPressure", "model": "surface"}
            ),
            r'solar pressure model "surface" reads \[spacecraft.surface\]',
        ),
        (
            lambda d: d["spacecraft"][0]["boresights"][0].update(heading_N=[1, 0, 0]),
            "takes a body or a heading_N",
        ),
        (
            lambda d: d["merged_states"][0].update(translation="c"),
            "translation 'c' is not a",
        ),
        (
            lambda d: d["merged_states"][0].update(name="a"),
            "shares a vehicle's name",
        ),
    ],
    ids=[
        "srp-without-surface",
        "two-boresight-targets",
        "unknown-vehicle",
        "name-clash",
    ],
)
def test_an_output_the_scenario_cannot_build_is_refused(change, message: str) -> None:
    """Each refusal names what is wrong."""
    doc = outputs_doc()
    change(doc)
    with pytest.raises(ConfigError, match=message):
        validate_scenario(doc)


def test_basilisk_still_leaves_the_body_frame_facets_unwritten_at_reset() -> None:
    """``build/surface.py`` writes each facet's body-frame geometry before the run.

    Basilisk 2.12.2's ``FacetedSpacecraftModel`` writes its facets only when it
    updates, and ``FacetedSRPEffector`` refuses at reset a facet not yet written.
    When this fails, drop the up-front ``facetElementBodyOutMsgs`` writes.
    """
    from Basilisk.architecture import bskLogging, messaging
    from Basilisk.simulation import (
        facetedSpacecraftModel,
        facetedSRPEffector,
        spacecraft,
    )
    from Basilisk.utilities import SimulationBaseClass, macros

    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("proc").addTask(sim.CreateNewTask("task", macros.sec2nano(1)))
    facet = messaging.FacetElementMsgPayload()
    facet.area = 1.0
    facet.nHat_F = [1.0, 0.0, 0.0]
    facet.dcm_F0B = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    facet_msg = messaging.FacetElementMsg().write(facet)
    model = facetedSpacecraftModel.FacetedSpacecraftModel()
    model.setNumTotalFacets(1)
    model.facetElementInMsgs[0].subscribeTo(facet_msg)
    area_msg = messaging.ProjectedAreaMsg().write(messaging.ProjectedAreaMsgPayload())  # ty: ignore
    sun = messaging.SpicePlanetStateMsgPayload()  # ty: ignore
    sun.PositionVector = [1.496e11, 0.0, 0.0]
    sun_msg = messaging.SpicePlanetStateMsg().write(sun)
    srp = facetedSRPEffector.FacetedSRPEffector()
    srp.setNumFacets(1)
    srp.facetElementBodyInMsgs[0].subscribeTo(model.facetElementBodyOutMsgs[0])
    srp.facetProjectedAreaInMsgs[0].subscribeTo(area_msg)
    srp.sunStateInMsg.subscribeTo(sun_msg)
    vehicle = spacecraft.Spacecraft()
    vehicle.addDynamicEffector(srp)
    sim.AddModelToTask("task", model, 10)
    sim.AddModelToTask("task", vehicle, 0)
    sim.AddModelToTask("task", srp, 0)
    with pytest.raises(bskLogging.BasiliskError, match="was not written"):  # ty: ignore
        sim.InitializeSimulation()


def test_basilisk_still_hides_the_thrust_group_data() -> None:
    """``sunSafeACS`` and ``dvAttEffect`` stay unexposed while their map is opaque.

    When this fails, Basilisk wraps ``ThrustGroupData``: the two laws can be
    offered as thruster allocations.
    """
    from Basilisk.fswAlgorithms import sunSafeACS

    data = sunSafeACS.sunSafeACS().thrData
    assert not hasattr(data, "thrOnMap"), (
        "sunSafeACS.thrData exposes thrOnMap; offer sunSafeACS and dvAttEffect"
    )
