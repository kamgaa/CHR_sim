"""IMU electronics and a local ENU RTK receiver, driven by physics ticks."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math

import mujoco
import numpy as np

from .imu_model import AirframeVibration, ImuLowPass, IntervalAverage


@dataclass(frozen=True)
class SensorConfig:
    seed: int = 42
    accel_noise_density: float = 0.002
    gyro_noise_density: float = 0.0002
    accel_bias_std: float = 0.02
    gyro_bias_std: float = 0.001
    accel_bias_walk: float = 0.0003
    gyro_bias_walk: float = 0.00002
    accel_lpf_hz: float = 30.0
    gyro_lpf_hz: float = 45.0
    lpf_order: int = 1
    combined_hz: float = 0.
    vibration_scale: float = 0.
    rotor_band_hz: tuple = (100.,) * 6
    rotor_width_hz: tuple = (8.,) * 6
    rotor_rms: tuple = (0.,) * 6
    broadband_rms: tuple = (0.,) * 6
    gyro_resonance_rms: tuple = (0.,) * 3
    gyro_offset: tuple = (0.,) * 3
    gyro_calibration_s: float = 2.0
    initial_yaw_rad: float = 0.0
    rtk_hz: float = 10.0
    rtk_delay_s: float = 0.08
    rtk_xy_std_m: float = 0.015
    rtk_z_std_m: float = 0.03
    rtk_float_scale: float = 10.0
    rtk_float_probability: float = 0.0
    rtk_dropout_probability: float = 0.0
    rtk_gate_squared: float = 25.0

    def validate(self, dt: float) -> None:
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('physics dt must be finite and positive')
        for name, value in vars(self).items():
            if name in ('rotor_band_hz', 'rotor_width_hz', 'rotor_rms', 'broadband_rms',
                        'gyro_offset', 'gyro_resonance_rms'):
                v = np.asarray(value)
                length = 3 if name.startswith('gyro_') else 6
                if v.shape != (length,) or not np.all(np.isfinite(v)):
                    raise ValueError(f'invalid IMU vector {name}')
                if name != 'gyro_offset' and np.any(v < 0):
                    raise ValueError(f'negative IMU parameter {name}')
                continue
            if not math.isfinite(value) or (name != 'initial_yaw_rad' and value < 0):
                raise ValueError(f'invalid sensor parameter {name}={value}')
        if self.lpf_order not in (1, 2) or self.combined_hz > 1 / dt:
            raise ValueError('invalid LPF order or IMU logging rate')
        if self.vibration_scale and (min(self.rotor_width_hz) <= 0 or
                                     min(self.rotor_band_hz) <= 0 or
                                     max(self.rotor_band_hz) >= 0.5 / dt):
            raise ValueError('rotor bands must be positive and below Nyquist')
        if max(self.gyro_lpf_hz, self.accel_lpf_hz) >= 0.5 / dt:
            raise ValueError('LPF cutoff must be below half the IMU rate (0 bypasses LPF)')
        if not 0 < self.rtk_hz <= 1 / dt:
            raise ValueError('rtk_hz must be positive and at most the physics rate')
        if min(self.rtk_xy_std_m, self.rtk_z_std_m, self.rtk_gate_squared) <= 0:
            raise ValueError('RTK standard deviations and innovation gate must be positive')
        if self.rtk_float_scale < 1 or self.rtk_dropout_probability + self.rtk_float_probability > 1:
            raise ValueError('invalid RTK float scale or sum of RTK probabilities')

    @property
    def gyro_residual_std(self) -> float:
        if self.gyro_calibration_s == 0:
            return self.gyro_bias_std
        return self.gyro_noise_density / math.sqrt(self.gyro_calibration_s)


def yaw(q: np.ndarray) -> float:
    """ZYX heading of a body-to-world quaternion (w, x, y, z)."""
    w, x, y, z = q
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def yaw_quaternion(angle: float) -> np.ndarray:
    return np.array([math.cos(angle / 2), 0., 0., math.sin(angle / 2)])


@dataclass(frozen=True)
class ImuSample:
    raw: np.ndarray         # specific force (m/s²), body rate (rad/s)
    filtered: np.ndarray    # same order, with preflight gyro zero removed
    attitude: np.ndarray    # gyro integration, independent of the RTK solution
    heading: float
    combined: np.ndarray | None = None


class Imu:
    def __init__(self, cfg: SensorConfig, dt: float, rng: np.random.Generator):
        self.dt = dt
        self._rng = rng
        self._bias = rng.normal(size=6) * np.repeat([cfg.accel_bias_std, cfg.gyro_bias_std], 3)
        self._bias[3:] += cfg.gyro_offset
        self._walk = np.repeat([cfg.accel_bias_walk, cfg.gyro_bias_walk], 3) * math.sqrt(dt)
        self._white = np.repeat(
            [cfg.accel_noise_density, cfg.gyro_noise_density], 3) / math.sqrt(dt)
        self._vibration = AirframeVibration(cfg, dt) if cfg.vibration_scale else None
        self._filter = ImuLowPass(cfg, dt, self._white**2, self._vibration)
        self.raw_variance, self.filtered_variance = self._filter.variances(0.)
        self._combined = IntervalAverage(cfg.combined_hz, dt) if cfg.combined_hz else None
        self._attitude = yaw_quaternion(cfg.initial_yaw_rad)
        # Equivalent to the mean of a preflight, zero-rate batch with constant bias.
        # Neither the true bias nor the plant attitude is passed to the filter.
        self._zero = np.zeros(3)
        if cfg.gyro_calibration_s:
            self._zero = rng.normal(self._bias[3:], cfg.gyro_residual_std)

    def read(self, specific_force: np.ndarray, rate: np.ndarray, thrust_ratio=0.) -> ImuSample:
        self._bias += self._walk * self._rng.normal(size=6)
        raw = np.concatenate((specific_force, rate)) + self._bias + self._white * self._rng.normal(size=6)
        if self._vibration is not None:
            raw += self._vibration.read(thrust_ratio)
            self.raw_variance, self.filtered_variance = self._filter.variances(self._vibration.gain)
        combined = self._combined.add(raw) if self._combined else None
        filtered = self._filter.apply(raw)
        filtered[3:] -= self._zero
        mujoco.mju_quatIntegrate(self._attitude, filtered[3:], self.dt)
        self._attitude /= np.linalg.norm(self._attitude)
        return ImuSample(raw, filtered, self._attitude.copy(), yaw(self._attitude), combined)


class FixStatus(IntEnum):
    NO_FIX = 0
    FLOAT = 1
    FIXED = 2


@dataclass(frozen=True)
class RtkMeasurement:
    tick: int
    stamp: object
    status: FixStatus
    position: np.ndarray
    variance: np.ndarray


class RtkReceiver:
    """One antenna. No velocity, quaternion or heading observation."""

    def __init__(self, cfg: SensorConfig, dt: float, rng: np.random.Generator):
        self._cfg = cfg
        self._rng = rng
        self._std = np.array([cfg.rtk_xy_std_m, cfg.rtk_xy_std_m, cfg.rtk_z_std_m])
        self._period_ticks = 1 / (dt * cfg.rtk_hz)
        self._index = 0

    def sample(self, tick: int, antenna: np.ndarray, stamp=None) -> RtkMeasurement | None:
        # Round absolute epochs so non-integer physics / RTK ratios don't drift.
        if tick < round(self._index * self._period_ticks):
            return None
        self._index += 1
        draw = self._rng.random()
        noise = self._rng.normal(size=3)
        if draw < self._cfg.rtk_dropout_probability:
            return RtkMeasurement(tick, stamp, FixStatus.NO_FIX, np.zeros(3), np.zeros(3))
        floating = draw < self._cfg.rtk_dropout_probability + self._cfg.rtk_float_probability
        status = FixStatus.FLOAT if floating else FixStatus.FIXED
        std = self._std * (self._cfg.rtk_float_scale if floating else 1.)
        return RtkMeasurement(tick, stamp, status, antenna + std * noise, std**2)
