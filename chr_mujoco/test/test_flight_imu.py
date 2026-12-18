"""Spectral checks of the bundled synthetic IMU profile."""

from dataclasses import replace
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import yaml

from chr_mujoco.imu_model import IntervalAverage
from chr_mujoco.sensors import Imu, SensorConfig


def profile():
    path = Path(get_package_share_directory('chr_mujoco')) / 'config' / 'simulator.yaml'
    cfg = SensorConfig(**yaml.safe_load(path.read_text())['chr_mujoco']['ros__parameters']['sensors'])
    cfg.validate(.002)
    return cfg


def test_fractional_logging():
    average = IntervalAverage(187.5, .002)
    records = [y for _ in range(5000) if (y := average.add(np.ones(6))) is not None]
    assert len(records) == 1875
    np.testing.assert_allclose(records, 1., atol=1e-12)
    average = IntervalAverage(200., .002)
    records = [y[0] for i in range(5) if (y := average.add(np.full(6, i))) is not None]
    np.testing.assert_allclose(records, [0.8, 3.2])


def test_vibration_follows_effort_and_seed():
    cfg = profile()
    on, off = (Imu(replace(cfg, vibration_scale=scale), .002, np.random.default_rng(11))
               for scale in (1., 0.))
    zero = np.zeros(3)
    for _ in range(150):
        np.testing.assert_array_equal(on.read(zero, zero, 0.).raw, off.read(zero, zero, 0.).raw)
    observed = np.array([on.read(zero, zero, 1.).raw for _ in range(1500)])
    assert np.min(observed[-500:, :3].std(0)) > .35
    stopped = np.array([on.read(zero, zero, 0.).raw for _ in range(1000)])
    assert np.max(stopped[-300:, :3].std(0)) < .08


def test_hover_spectrum_and_lpf():
    cfg = profile()
    imu = Imu(cfg, .002, np.random.default_rng(123))
    axis = np.zeros(3)
    data = [imu.read(axis, axis, 1.) for _ in range(10500)][500:]
    raw = np.stack([s.raw for s in data])
    filtered = np.stack([s.filtered for s in data])
    combined = np.stack([s.combined for s in data if s.combined is not None])
    assert np.all(filtered.std(0) < raw.std(0) * .35)
    for values, fs in [(raw, 500.), (combined, cfg.combined_hz)]:
        f = np.fft.rfftfreq(len(values), 1 / fs)
        psd = np.abs(np.fft.rfft(values, axis=0))**2
        band = (f > 70.) & (f < 125.)
        center = (psd[band] * f[band, None]).sum(0) / psd[band].sum(0)
        np.testing.assert_allclose(center, cfg.rotor_band_hz, atol=4.)
    # Independent synthetic axes should not exhibit strong cross-axis correlations.
    assert np.max(np.abs(np.corrcoef(raw.T) - np.eye(6))) < .2
    np.testing.assert_allclose(raw.std(0), np.sqrt(imu.raw_variance), rtol=.16)
    np.testing.assert_allclose(filtered.std(0), np.sqrt(imu.filtered_variance), rtol=.20)


@pytest.mark.parametrize('config', [
    dict(rotor_width_hz=(0.,)*6), dict(broadband_rms=(0.,)*3), dict(gyro_offset=(0.,)),
    dict(lpf_order=0), dict(combined_hz=600.)])
def test_invalid_profile(config):
    with pytest.raises(ValueError):
        replace(profile(), **config).validate(.002)
