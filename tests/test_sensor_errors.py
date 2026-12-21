#
#  MIT License
#
#  Copyright (c) 2026 Stephen Ritter
#
#  See LICENSE for full terms.

"""Sensor error models: declared noise, bias, scale, clip and faults reach the module.

A sensor without an error model stays ideal.
"""

import math

import numpy as np
import pytest
from Basilisk.simulation import coarseSunSensor, magnetometer
from Basilisk.utilities import RigidBodyKinematics as rbk

from bskforge.errors import ConfigError
from bskforge.loader import validate_scenario
from bskforge.runner import ScenarioRunner

GYRO_BIAS = [0.002, 0.0, 0.0]


def matrix(value) -> np.ndarray:
    """Read a Basilisk Eigen matrix back as a numpy array."""
    return np.array(value, dtype=float)


def imu_scenario(**error) -> dict:
    """A spinning spacecraft with one IMU using ``error`` as its error model."""
    imu = {"type": "imuSensor", "name": "imu", "gyro_bias": GYRO_BIAS}
    imu.update(error)
    return {
        "simulation": {"duration": 10.0},
        "spacecraft": [
            {
                "name": "sc1",
                "attitude": {"initial": {"omega_BN_B": [0.01, 0.0, 0.0]}},
                "sensors": [imu],
            }
        ],
    }


def build_module(document, tag):
    """Build a scenario and return the module registered under ``tag``."""
    built = ScenarioRunner(validate_scenario(document)).build()
    return built.context.modules_by_tag[tag]


def gyro_rate(result) -> np.ndarray:
    """Recorded gyro rate on the axis the scenario spins about."""
    return result.frames["sc1.imu"]["AngVelPlatform[0]"].to_numpy()


def lag_one_correlation(values: np.ndarray) -> float:
    """Lag-one autocorrelation of a series."""
    values = values - values.mean()
    return float(np.dot(values[:-1], values[1:]) / np.dot(values, values))


class TestImuErrorModel:
    def run_error(self, **error) -> np.ndarray:
        """Run with ``error`` on the IMU and return the gyro rate error."""
        result = ScenarioRunner(validate_scenario(imu_scenario(**error))).run(
            duration=30.0
        )
        return gyro_rate(result) - 0.01 - GYRO_BIAS[0]

    def test_absent_error_model_leaves_the_instrument_ideal(self):
        sensor = build_module(imu_scenario(), "sc1_imu")
        assert np.allclose(matrix(sensor.AMatrixGyro), np.zeros((3, 3)))
        assert np.allclose(matrix(sensor.PMatrixGyro), np.zeros((3, 3)))
        assert np.allclose(list(sensor.gyroScale), [1.0, 1.0, 1.0])
        assert sensor.senRotMax > 1e5

    def test_absent_error_model_reports_only_the_declared_bias(self):
        error = self.run_error()
        assert np.abs(error[10:]).max() < 1e-9

    def test_error_model_adds_no_module(self):
        plain = ScenarioRunner(validate_scenario(imu_scenario())).build()
        noisy = ScenarioRunner(
            validate_scenario(
                imu_scenario(gyro_noise_sigma=1e-4, gyro_correlation_time_s=600.0)
            )
        ).build()
        assert set(noisy.context.modules_by_tag) == set(plain.context.modules_by_tag)

    def test_declared_drift_lands_as_gauss_markov_matrices(self):
        sigma, tau, dt = 1e-4, 900.0, 0.1
        sensor = build_module(
            imu_scenario(gyro_noise_sigma=sigma, gyro_correlation_time_s=tau),
            "sc1_imu",
        )
        phi = math.exp(-dt / tau)
        assert np.allclose(matrix(sensor.AMatrixGyro), np.eye(3) * phi)
        assert np.allclose(
            matrix(sensor.PMatrixGyro), np.eye(3) * sigma * math.sqrt(1 - phi * phi)
        )

    def test_sigma_is_the_stationary_error_at_any_task_rate(self):
        sigma, tau = 1e-4, 900.0
        stationary = []
        for dt in (0.05, 0.5):
            document = imu_scenario(gyro_noise_sigma=sigma, gyro_correlation_time_s=tau)
            document["simulation"]["dt"] = {"dynamics": dt}
            sensor = build_module(document, "sc1_imu")
            phi = matrix(sensor.AMatrixGyro)[0][0]
            step = matrix(sensor.PMatrixGyro)[0][0]
            stationary.append(step / math.sqrt(1 - phi * phi))
        assert stationary[0] == pytest.approx(stationary[1], rel=1e-12)
        assert stationary[0] == pytest.approx(sigma, rel=1e-9)

    def test_correlation_time_without_sigma_is_refused(self):
        with pytest.raises(ConfigError, match="gyro_noise_sigma"):
            validate_scenario(imu_scenario(gyro_correlation_time_s=600.0))

    def test_a_correlation_time_gives_the_error_memory(self):
        remembered = self.run_error(gyro_noise_sigma=2e-3, gyro_correlation_time_s=2.0)
        assert lag_one_correlation(remembered[10:]) > 0.5

    def test_error_without_a_correlation_time_is_redrawn(self):
        redrawn = self.run_error(gyro_noise_sigma=2e-3)
        assert abs(lag_one_correlation(redrawn[10:])) < 0.2
        assert np.abs(redrawn[10:]).max() < 5 * 2e-3

    def test_the_error_settles_near_its_declared_sigma(self):
        error = self.run_error(gyro_noise_sigma=2e-3, gyro_correlation_time_s=2.0)
        assert 0.3 * 2e-3 < error[10:].std() < 3 * 2e-3

    def test_declared_seed_picks_the_realization(self):
        error = {"gyro_noise_sigma": 1e-3, "gyro_correlation_time_s": 300.0}
        first = gyro_rate(
            ScenarioRunner(validate_scenario(imu_scenario(**error, rng_seed=4242))).run(
                duration=10.0
            )
        )
        again = gyro_rate(
            ScenarioRunner(validate_scenario(imu_scenario(**error, rng_seed=4242))).run(
                duration=10.0
            )
        )
        other = gyro_rate(
            ScenarioRunner(validate_scenario(imu_scenario(**error, rng_seed=9999))).run(
                duration=10.0
            )
        )
        assert np.array_equal(first, again)
        assert not np.array_equal(first, other)

    def test_scale_error_multiplies_the_reading(self):
        document = imu_scenario(gyro_scale=[2.0, 1.0, 1.0])
        frames = ScenarioRunner(validate_scenario(document)).run(duration=10.0).frames
        sensed = frames["sc1.imu"]["AngVelPlatform[0]"].to_numpy()
        truth = frames["sc1.state"]["omega_BN_B[0]"].to_numpy()
        assert sensed[-1] == pytest.approx(2.0 * (truth[-1] + GYRO_BIAS[0]), abs=1e-6)

    def test_output_limit_clips_the_reading(self):
        document = imu_scenario(gyro_limit=0.005)
        document["spacecraft"][0]["attitude"]["initial"]["omega_BN_B"] = [
            0.5,
            0.0,
            0.0,
        ]
        frames = ScenarioRunner(validate_scenario(document)).run(duration=10.0).frames
        sensed = frames["sc1.imu"]["AngVelPlatform[0]"].to_numpy()
        assert sensed[10:].max() == pytest.approx(0.005, abs=1e-9)


class TestStarTrackerErrorModel:
    @staticmethod
    def document(**error) -> dict:
        tracker = {"type": "starTracker", "name": "st"}
        tracker.update(error)
        return {
            "simulation": {"duration": 20.0},
            "spacecraft": [
                {
                    "name": "sc1",
                    "attitude": {"initial": {"sigma_BN": [0.01, -0.02, 0.03]}},
                    "sensors": [tracker],
                }
            ],
        }

    def test_absent_error_model_leaves_the_attitude_exact(self):
        frames = (
            ScenarioRunner(validate_scenario(self.document())).run(duration=5.0).frames
        )
        sensed = frames["sc1.st"][
            ["qInrtl2Case[0]", "qInrtl2Case[1]", "qInrtl2Case[2]", "qInrtl2Case[3]"]
        ].to_numpy()
        truth = frames["sc1.state"][
            ["sigma_BN[0]", "sigma_BN[1]", "sigma_BN[2]"]
        ].to_numpy()
        truth_quat = np.array([rbk.MRP2EP(s) for s in truth])
        assert np.abs(sensed[10:] - truth_quat[10:]).max() < 1e-12

    def test_declared_correlation_lands_on_the_sensor(self):
        sensor = build_module(
            self.document(white_noise=1e-3, correlation_time_s=600.0), "sc1_st"
        )
        phi = math.exp(-0.1 / 600.0)
        assert np.allclose(matrix(sensor.getAMatrix()), np.eye(3) * phi)
        assert np.allclose(
            matrix(sensor.PMatrix), np.eye(3) * 1e-3 * math.sqrt(1 - phi * phi)
        )

    def test_correlated_error_remembers(self):
        frames = (
            ScenarioRunner(
                validate_scenario(
                    self.document(white_noise=1e-3, correlation_time_s=2.0)
                )
            )
            .run(duration=30.0)
            .frames
        )
        sensed = frames["sc1.st"]["qInrtl2Case[0]"].to_numpy()
        assert lag_one_correlation(sensed[10:]) > 0.5

    def test_correlation_without_a_sigma_is_refused(self):
        with pytest.raises(ConfigError, match="white_noise"):
            validate_scenario(self.document(correlation_time_s=600.0))


def magnetic_scenario(**error) -> dict:
    """A spacecraft with one magnetometer using ``error``."""
    probe = {"type": "magnetometer", "name": "tam"}
    probe.update(error)
    return {
        "simulation": {"duration": 20.0},
        "environment": {"magnetic_field": {"type": "centered_dipole"}},
        "spacecraft": [{"name": "sc1", "sensors": [probe]}],
    }


class TestMagnetometerErrorModel:
    def test_absent_error_model_leaves_the_probe_ideal(self):
        sensor = build_module(magnetic_scenario(), "sc1_tam")
        assert np.allclose(np.array(sensor.senNoiseStd).flatten(), [-1.0] * 3)
        assert np.allclose(matrix(sensor.getAMatrix()), np.zeros((3, 3)))
        assert sensor.scaleFactor == 1.0
        assert sensor.maxOutput > 1e100
        assert [sensor.getFaultState(i) for i in range(3)] == [magnetometer.NOMINAL] * 3

    def test_declared_correlated_bias_lands_on_the_probe(self):
        sigma, tau = 5e-9, 1800.0
        sensor = build_module(
            magnetic_scenario(noise_sigma=sigma, correlation_time_s=tau), "sc1_tam"
        )
        phi = math.exp(-0.1 / tau)
        assert np.array(sensor.senNoiseStd).flatten()[0] == pytest.approx(
            sigma * math.sqrt(1 - phi * phi)
        )
        assert np.allclose(matrix(sensor.getAMatrix()), np.eye(3) * phi)

    def test_a_stuck_axis_reports_the_declared_value(self):
        nominal = (
            ScenarioRunner(validate_scenario(magnetic_scenario()))
            .run(duration=5.0)
            .frames["sc1.tam"]["tam_S[0]"]
            .to_numpy()
        )
        document = magnetic_scenario(
            fault_state="stuck_value", axis=0, stuck_value=[1e-3, 0.0, 0.0]
        )
        sensor = build_module(document, "sc1_tam")
        assert sensor.getFaultState(0) == magnetometer.MAG_FAULT_STUCK_VALUE
        assert sensor.getFaultState(1) == magnetometer.NOMINAL
        stuck = (
            ScenarioRunner(validate_scenario(document))
            .run(duration=5.0)
            .frames["sc1.tam"]["tam_S[0]"]
            .to_numpy()
        )
        assert stuck[10:] == pytest.approx(1e-3)
        assert nominal[-1] != pytest.approx(1e-3)

    def test_a_spiking_probe_multiplies_the_field(self):
        nominal = (
            ScenarioRunner(validate_scenario(magnetic_scenario()))
            .run(duration=5.0)
            .frames["sc1.tam"]["tam_S[2]"]
            .to_numpy()
        )
        document = magnetic_scenario(
            fault_state="spiking", spike_probability=1.0, spike_amount=100.0
        )
        sensor = build_module(document, "sc1_tam")
        assert sensor.getFaultState(0) == magnetometer.MAG_FAULT_SPIKING
        spiked = (
            ScenarioRunner(validate_scenario(document))
            .run(duration=5.0)
            .frames["sc1.tam"]["tam_S[2]"]
            .to_numpy()
        )
        assert spiked[10:] == pytest.approx(100.0 * nominal[10:], rel=1e-6)

    def test_output_limit_clips_the_reading(self):
        frame = (
            ScenarioRunner(validate_scenario(magnetic_scenario(output_limit=1e-12)))
            .run(duration=5.0)
            .frames["sc1.tam"]
        )
        seen = [
            np.abs(frame[column].to_numpy()[10:]).max()
            for column in ("tam_S[0]", "tam_S[1]", "tam_S[2]")
        ]
        assert max(seen) <= 1e-11

    def test_correlation_without_a_sigma_is_refused(self):
        with pytest.raises(ConfigError, match="noise_sigma"):
            validate_scenario(magnetic_scenario(correlation_time_s=600.0))


def css_cluster(**error) -> dict:
    """An eight-unit CSS pyramid sensitive to a sun line along body +X."""
    boresights = [
        [0.7071, -0.5, 0.5],
        [0.7071, -0.5, -0.5],
        [0.7071, 0.5, -0.5],
        [0.7071, 0.5, 0.5],
        [-0.7071, 0.0, 0.7071],
        [-0.7071, 0.7071, 0.0],
        [-0.7071, 0.0, -0.7071],
        [-0.7071, -0.7071, 0.0],
    ]
    sensors = [
        {"type": "coarseSunSensor", "name": f"c{i}", "boresight_B": b, "fov_deg": 50}
        for i, b in enumerate(boresights)
    ]
    for sensor in sensors:
        sensor.update(error)
    return {
        "simulation": {"duration": 10.0},
        "world": {"sun": {"position": [1.496e11, 0.0, 0.0]}},
        "spacecraft": [
            {
                "name": "sc1",
                "orbit": {"type": "elements", "elements": {"a": 7000e3}},
                "sensors": sensors,
                "css_constellations": [
                    {"name": "group", "members": [f"c{i}" for i in range(8)]}
                ],
                "fsw": {"estimator": {"type": "cssWlsEst", "cluster": "group"}},
            }
        ],
    }


def css_sense(**error) -> np.ndarray:
    """Run a cluster with ``error`` and return the estimated sun line."""
    result = ScenarioRunner(validate_scenario(css_cluster(**error))).run(duration=10.0)
    return result.frames["sc1.nav_state"][
        ["vehSunPntBdy[0]", "vehSunPntBdy[1]", "vehSunPntBdy[2]"]
    ].to_numpy()[-1]


class TestCoarseSunSensorErrorModel:
    def test_absent_error_model_leaves_the_sensor_nominal(self):
        sensor = build_module(css_cluster(), "sc1_c0")
        assert sensor.senNoiseStd == 0.0
        assert sensor.scaleFactor == 1.0
        assert sensor.faultState == coarseSunSensor.NOMINAL

    def test_declared_correlation_lands_on_the_sensor(self):
        sensor = build_module(
            css_cluster(noise_sigma=1e-3, correlation_time_s=300.0), "sc1_c0"
        )
        phi = math.exp(-0.1 / 300.0)
        assert np.allclose(matrix(sensor.getAMatrix()), [[phi]])
        assert sensor.senNoiseStd == pytest.approx(1e-3 * math.sqrt(1 - phi * phi))

    def test_scale_error_lands_on_the_sensor(self):
        sensor = build_module(css_cluster(scale=0.9, max_output=0.8), "sc1_c0")
        assert sensor.scaleFactor == pytest.approx(0.9)
        assert sensor.maxOutput == pytest.approx(0.8)

    def test_a_dead_sensor_is_refused_by_the_estimator(self):
        blind = css_sense(fault_state="off")
        assert np.linalg.norm(blind - np.array([1.0, 0.0, 0.0])) > 0.2

    def test_the_nominal_cluster_finds_the_sun(self):
        sun = css_sense()
        assert np.linalg.norm(sun - np.array([1.0, 0.0, 0.0])) < 0.1

    def test_correlation_without_a_sigma_is_refused(self):
        with pytest.raises(ConfigError, match="noise_sigma"):
            validate_scenario(css_cluster(correlation_time_s=300.0))


@pytest.mark.parametrize(
    ("sensor", "sigma_key", "tau_key"),
    [
        ({"type": "coarseSunSensor"}, "noise_sigma", "correlation_time_s"),
        ({"type": "starTracker"}, "white_noise", "correlation_time_s"),
        ({"type": "magnetometer"}, "noise_sigma", "correlation_time_s"),
        ({"type": "imuSensor"}, "gyro_noise_sigma", "gyro_correlation_time_s"),
        ({"type": "imuSensor"}, "accel_noise_sigma", "accel_correlation_time_s"),
    ],
)
def test_zero_sigma_with_a_correlation_time_is_accepted(sensor, sigma_key, tau_key):
    entry = {**sensor, sigma_key: 0.0, tau_key: 60.0}
    config = validate_scenario({"spacecraft": [{"name": "sc1", "sensors": [entry]}]})
    loaded = getattr(config.spacecraft[0].sensors[0], sigma_key)
    assert loaded == 0.0, f"{sigma_key} was {loaded}"
    assert getattr(config.spacecraft[0].sensors[0], tau_key) == 60.0
