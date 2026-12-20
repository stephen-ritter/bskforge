#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""GEO plasma, vehicle potentials and the electrostatic force between vehicles."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

MU_EARTH = 3.986004418e14
R_GEO = 42164e3
K_COULOMB = 8.9875517923e9


def geo_pair(
    leader: dict | None, follower: dict | None, gap: float = 20.0, **root: Any
) -> dict:
    """Two vehicles ``gap`` metres apart along-track in GEO, 100 s long."""
    speed = math.sqrt(MU_EARTH / R_GEO)

    def vehicle(name: str, offset: float, charging: dict | None) -> dict:
        sc = {
            "name": name,
            "hub": {"mass": 500.0},
            "orbit": {
                "type": "rv",
                "rv": {"position": [R_GEO, offset, 0], "velocity": [0, speed, 0]},
            },
        }
        if charging is not None:
            sc["charging"] = charging
        return sc

    return {
        "simulation": {"duration": 100.0, "dt": {"dynamics": 10.0, "fsw": 10.0}},
        "world": {"central_body": "earth", "sun": {"position": [1.496e11, 0, 0]}},
        "spacecraft": [
            vehicle("leader", 0.0, leader),
            vehicle("follower", -gap, follower),
        ],
        **root,
    }


def sphere(voltage: float | None = None, **extra: Any) -> dict:
    """A one-sphere vehicle of radius 1 m, fixed at ``voltage`` when given."""
    cfg: dict[str, Any] = {"spheres": [{"radius": 1.0}], **extra}
    if voltage is not None:
        cfg["voltage"] = voltage
    return cfg


def run(doc: dict) -> dict[str, Any]:
    return ScenarioRunner(validate_scenario(doc)).run().frames


def force(frames: dict, name: str) -> np.ndarray:
    frame = frames[f"{name}.electrostatic_force"]
    return frame[[f"forceRequestInertial[{i}]" for i in range(3)]].to_numpy()[-1]


@pytest.mark.parametrize(
    ("leader_v", "follower_v", "toward"),
    [(-500.0, 500.0, True), (500.0, 500.0, False)],
)
def test_charged_vehicles_attract_or_repel_by_coulomb(leader_v, follower_v, toward):
    """Unlike potentials pull the vehicles together, like ones push them apart."""
    frames = run(geo_pair(sphere(leader_v), sphere(follower_v)))
    on_leader = force(frames, "leader")
    on_follower = force(frames, "follower")
    assert np.allclose(on_leader, -on_follower, rtol=1e-6), (
        f"expected equal and opposite forces, saw {on_leader} and {on_follower}"
    )
    # The follower sits at -y from the leader; a pull on the leader points to -y.
    assert (on_leader[1] < 0) == toward, (
        f"expected the leader pushed {'toward' if toward else 'away from'} the "
        f"follower, saw {on_leader}"
    )
    # Two 1 m spheres 20 m apart: each charge is near 4*pi*eps0*R*V, give or take
    # the charge the other sphere induces.
    gap = np.linalg.norm(
        frames["leader.state"][["r_BN_N[0]", "r_BN_N[1]"]].to_numpy()[-1]
        - frames["follower.state"][["r_BN_N[0]", "r_BN_N[1]"]].to_numpy()[-1]
    )
    q_leader, q_follower = leader_v / K_COULOMB, follower_v / K_COULOMB
    expected = K_COULOMB * abs(q_leader * q_follower) / gap**2
    assert abs(on_leader[1]) == pytest.approx(expected, rel=0.2), (
        f"expected about {expected:.3e} N, saw {abs(on_leader[1]):.3e} N"
    )


def test_potentials_are_recorded():
    frames = run(geo_pair(sphere(-500.0), sphere(250.0)))
    seen = (
        frames["leader.potential"]["voltage"].iloc[-1],
        frames["follower.potential"]["voltage"].iloc[-1],
    )
    assert seen == (-500.0, 250.0), f"expected (-500, 250) V, saw {seen}"


def test_an_uncharged_vehicle_has_no_electrostatic_stream():
    doc = geo_pair(sphere(-500.0), sphere(500.0))
    doc["spacecraft"].append({**doc["spacecraft"][1], "name": "bystander"})
    del doc["spacecraft"][2]["charging"]
    frames = run(doc)
    assert "bystander.electrostatic_force" not in frames, (
        f"expected no stream for the uncharged vehicle, saw {sorted(frames)}"
    )


def test_geo_plasma_charges_vehicles_to_an_equilibrium():
    """Without emission yields the GEO electrons drive both vehicles negative."""
    equilibrium = sphere(potential="equilibrium")
    frames = run(geo_pair(equilibrium, equilibrium, plasma={"kp": "2+"}))
    flux = frames["plasma.flux"]
    electrons = flux[[c for c in flux.columns if c.startswith("meanElectronFlux")]]
    low_energy = electrons.to_numpy()[-1][:5]
    assert (low_energy > 0).all(), f"expected low-energy electrons, saw {low_energy}"
    for name in ("leader", "follower"):
        volts = frames[f"{name}.potential"]["voltage"].iloc[-1]
        assert -1e4 < volts < 0, (
            f"expected {name} negative in the kV range, saw {volts}"
        )
    assert (force(frames, "leader")[1] > 0) and (force(frames, "follower")[1] < 0), (
        "expected like-charged vehicles to repel, saw "
        f"{force(frames, 'leader')} and {force(frames, 'follower')}"
    )


def test_emission_yields_raise_the_equilibrium_potential():
    """Secondary emission makes up for collected electrons and lifts the potential."""
    equilibrium = sphere(potential="equilibrium")

    def potential(yields: float) -> float:
        plasma = {
            "yields": {
                "see_electron": [yields] * 30,
                "see_ion": [yields] * 30,
                "backscattered": [yields] * 30,
            }
        }
        frames = run(geo_pair(equilibrium, sphere(0.0), plasma=plasma))
        return frames["leader.potential"]["voltage"].iloc[-1]

    dark, emitting = potential(0.0), potential(0.5)
    assert emitting > dark, f"expected yields to lift {dark} V, saw {emitting} V"


def test_an_equilibrium_pair_is_exactly_two_vehicles():
    doc = geo_pair(sphere(potential="equilibrium"), sphere(1.0), plasma={})
    doc["spacecraft"].append({**doc["spacecraft"][1], "name": "third"})
    with pytest.raises(ConfigError, match="exactly two charged vehicles, saw 3"):
        validate_scenario(doc)


@pytest.mark.parametrize(
    ("leader", "root", "message"),
    [
        (sphere(potential="equilibrium"), {}, "there is none"),
        (sphere(), {}, "a fixed potential takes a voltage"),
        (sphere(100.0, potential="equilibrium"), {}, "solves its own potential"),
        (sphere(100.0, sunlit_area=2.0), {}, "sunlit_area feeds"),
        ({"spheres": []}, {}, "spheres"),
        (sphere(100.0), {}, "at least two vehicles"),
        (sphere(100.0), {"plasma": {"kp": "2"}}, "unknown Kp index"),
        (
            sphere(100.0),
            {
                "plasma": {
                    "yields": {
                        "see_electron": [0.1],
                        "see_ion": [],
                        "backscattered": [],
                    }
                }
            },
            "need 30 entries",
        ),
    ],
)
def test_charging_refusals(leader, root, message):
    """Each malformed charging setup is refused with the reason."""
    with pytest.raises(ConfigError, match=message):
        validate_scenario(geo_pair(leader, None, **root))
