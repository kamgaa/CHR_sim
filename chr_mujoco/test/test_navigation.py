"""Deterministic navigation checks. No ROS graph or viewer required."""

from dataclasses import replace

import numpy as np
import pytest

from chr_mujoco.navigation import ErrorStateEKF, Navigation
from chr_mujoco.sensors import FixStatus, Imu, RtkMeasurement, SensorConfig, yaw


DT = 0.002
P0 = np.array([0., 0., 1.2])
G = np.array([0., 0., -9.81])
ZERO = np.zeros(3)
IDEAL = SensorConfig(accel_noise_density=0., gyro_noise_density=0.,
                     accel_bias_std=0., gyro_bias_std=0., accel_bias_walk=0.,
                     gyro_bias_walk=0., gyro_lpf_hz=0., accel_lpf_hz=0.)


def navigation(cfg):
    return Navigation(cfg, DT, P0, G)


def test_stationary_and_free_fall():
    nav = navigation(replace(IDEAL, rtk_dropout_probability=1.))
    for _ in range(500):
        nav.step(-G, ZERO, P0)
    np.testing.assert_allclose(nav.current.position, P0)
    np.testing.assert_allclose(nav.current.velocity, ZERO)
    for _ in range(100):
        nav.step(ZERO, ZERO, P0)
    np.testing.assert_allclose(nav.current.velocity, G * 0.2)
    np.testing.assert_allclose(nav.current.position, P0 + G * 0.2**2 / 2)


def test_gyro_heading_is_independent_of_gps_during_tilt_and_turn():
    aided = navigation(IDEAL)
    outage = navigation(replace(IDEAL, rtk_dropout_probability=1.))
    for i in range(500):
        rate = np.array([0.07, -0.03, 0.4])
        sample, _, _ = aided.step(-G, rate, P0 + np.array([0.1, 0., 0.]))
        outage.step(-G, rate, P0)
        assert yaw(aided.current.quaternion) == pytest.approx(sample.heading, abs=1e-12)
        assert yaw(outage.current.quaternion) == pytest.approx(sample.heading, abs=1e-12)
    assert abs(sample.heading - 0.4) < 0.004
    assert np.linalg.norm(aided.current.position - outage.current.position) > 0.02


def test_reproducible_white_noise_and_lpf_attenuation():
    cfg = replace(SensorConfig(), accel_bias_std=0., gyro_bias_std=0.,
                  gyro_calibration_s=0., accel_bias_walk=0., gyro_bias_walk=0.)
    first = Imu(cfg, DT, np.random.default_rng(12))
    second = Imu(cfg, DT, np.random.default_rng(12))
    samples = [first.read(ZERO, ZERO) for _ in range(4000)]
    np.testing.assert_array_equal(samples[0].raw, second.read(ZERO, ZERO).raw)
    raw = np.array([s.raw for s in samples])
    filtered = np.array([s.filtered for s in samples])
    np.testing.assert_allclose(raw.var(axis=0), first.raw_variance, rtol=0.1)
    np.testing.assert_allclose(filtered.var(axis=0), first.filtered_variance, rtol=0.15)
    assert np.all(filtered.std(axis=0) < 0.65 * raw.std(axis=0))


def test_gyro_preflight_zero_and_random_walk():
    cfg = replace(IDEAL, gyro_bias_std=0.1, gyro_bias_walk=0.0001)
    imu = Imu(cfg, DT, np.random.default_rng(90))
    s1 = imu.read(-G, ZERO)
    s2 = imu.read(-G, ZERO)
    assert np.linalg.norm(s1.raw[3:]) > 0.01
    assert np.linalg.norm(s1.filtered[3:]) < 0.0001
    assert 0 < np.linalg.norm(s2.filtered - s1.filtered) < 0.0001


def test_rtk_latency_replay_and_stamp():
    immediate = navigation(replace(IDEAL, rtk_delay_s=0.))
    delayed = navigation(IDEAL)
    # t=0.08 delivers the t=0 fix. Both must then have the same state at 0.082.
    for i in range(41):
        antenna = P0 + np.array([0.02, 0., 0.])
        force = -G + np.array([1., 0., 0.])
        immediate.step(force, ZERO, antenna, i)
        _, fix, fused = delayed.step(force, ZERO, antenna, i)
        if i < 40:
            assert fix is None and not fused
    assert fused and fix.tick == 0 and fix.stamp == 0
    np.testing.assert_allclose(immediate.current.position, delayed.current.position, atol=1e-12)
    np.testing.assert_allclose(immediate.current.velocity, delayed.current.velocity, atol=1e-12)


def test_float_outage_and_innovation_gate():
    cfg = replace(IDEAL, rtk_delay_s=0., rtk_float_probability=1.)
    nav = navigation(cfg)
    _, fix, fused = nav.step(-G, ZERO, P0)
    assert fused and fix.status == FixStatus.FLOAT
    assert fix.variance[2] == pytest.approx((cfg.rtk_z_std_m * cfg.rtk_float_scale)**2)
    ekf = ErrorStateEKF(cfg, DT, P0, G)
    outlier = RtkMeasurement(0, None, FixStatus.FIXED, P0 + 99., np.ones(3) * 0.01)
    assert not ekf.correct(outlier)
    assert not ekf.correct(replace(outlier, position=P0, status=FixStatus.NO_FIX))
    np.testing.assert_array_equal(ekf.state.position, P0)


def test_stationary_fusion_covariance_and_noninteger_rate():
    nav = navigation(SensorConfig(rtk_hz=7.))
    received = accepted = 0
    errors = []
    for _ in range(2500):
        _, fix, fused = nav.step(-G, ZERO, P0)
        received += int(fix is not None)
        accepted += int(fused)
        errors.append(nav.current.position - P0)
    assert accepted == received == 35
    assert np.sqrt(np.mean(np.sum(np.square(errors), axis=1))) < 0.04
    assert np.linalg.eigvalsh(nav.ekf.P).min() >= -1e-12
    np.testing.assert_allclose(nav.ekf.P, nav.ekf.P.T, atol=1e-12)
    assert np.linalg.norm(nav.current.quaternion) == pytest.approx(1.)


@pytest.mark.parametrize('kwargs', [
    dict(rtk_delay_s=-0.01), dict(rtk_hz=0.), dict(gyro_lpf_hz=250.),
    dict(rtk_float_probability=0.4, rtk_dropout_probability=0.7),
    dict(accel_bias_walk=float('nan')), dict(rtk_z_std_m=0.)])
def test_invalid_parameters(kwargs):
    with pytest.raises(ValueError):
        navigation(SensorConfig(**kwargs))
