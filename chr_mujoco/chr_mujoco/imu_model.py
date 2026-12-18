"""Band-limited airframe vibration, IMU electronics and logging integration."""

import math

import numpy as np


def _band(dt, t, center, width):
    """Gaussian power spectrum about +/- center, zero DC and unit RMS."""
    window = np.exp(-(2 * np.pi * width * t * dt)**2)
    carrier = np.cos(2 * np.pi * center * t * dt)
    taps = window * (carrier - (carrier * window).sum(axis=0) / window.sum(axis=0))
    return taps / np.linalg.norm(taps, axis=0)


class AirframeVibration:
    """Synthetic vibration follows smoothed thrust without injecting forces."""

    def __init__(self, cfg, dt):
        self._rng = np.random.default_rng(np.random.SeedSequence([cfg.seed, 951]))
        self._alpha = -math.expm1(-dt / 0.10)
        self.gain = 0.
        self._scale = cfg.vibration_scale
        n = math.ceil(0.25 / dt)
        t = np.arange(-n, n + 1)[:, None]
        rotor = _band(dt, t, np.asarray(cfg.rotor_band_hz), np.asarray(cfg.rotor_width_hz))
        broad = _band(dt, t, 60., 20.)
        self.kernel = rotor * np.asarray(cfg.rotor_rms) + broad * np.asarray(cfg.broadband_rms)
        # Optional narrow gyro resonance, shared frequency for all axes.
        gyro_band = _band(dt, t, 20., 3.)
        self.kernel[:, 3:] += gyro_band * np.asarray(cfg.gyro_resonance_rms)
        self._history = self._rng.normal(size=self.kernel.shape)

    def read(self, thrust_ratio):
        # The existing actuators have a 0.5 N lower limit, even when disarmed.
        target = 0. if thrust_ratio < .05 else min(thrust_ratio, 2.) * self._scale
        self.gain += self._alpha * (target - self.gain)
        self._history[1:] = self._history[:-1]
        self._history[0] = self._rng.normal(size=6)
        return self.gain * np.einsum('ij,ij->j', self.kernel, self._history)


class ImuLowPass:
    """Six causal channels. Second-order Butterworth or legacy single pole."""

    def __init__(self, cfg, dt, white_var, vibration):
        hz = np.repeat([cfg.accel_lpf_hz, cfg.gyro_lpf_hz], 3)
        if cfg.lpf_order == 2:
            w = np.tan(np.pi * dt * hz)
            denom = 1. + np.sqrt(2.) * w + w**2
            b0 = w**2 / denom
            coeff = [b0, 2*b0, b0, 2*(w**2-1)/denom, (1-np.sqrt(2.)*w+w**2)/denom]
        else:
            pole = np.exp(-2 * np.pi * dt * hz)
            zero = np.zeros(6)
            coeff = [1-pole, zero, zero, -pole, zero]
        self._coeff = np.array(coeff)
        self._coeff[:, hz == 0] = np.array([1., 0., 0., 0., 0.])[:, None]
        self._z1 = None
        self._white = white_var
        self._colored = np.zeros(6)
        # Stationary per-axis noise variances from the squared impulse responses.
        # Keep rotor energy out of the EKF's white random-walk process model.
        size = 4096
        z = np.exp(-2j * np.pi * np.arange(size)[:, None] / size)
        b0, b1, b2, a1, a2 = self._coeff
        power = np.abs((b0+b1*z+b2*z*z)/(1+a1*z+a2*z*z))**2
        self._filtered_white = white_var * power.mean(axis=0)
        self._filtered_color = np.zeros(6)
        if vibration is not None:
            psd = np.abs(np.fft.fft(vibration.kernel, n=size, axis=0))**2
            self._colored = psd.mean(axis=0)
            self._filtered_color = (psd * power).mean(axis=0)

    def variances(self, gain):
        return (self._white + self._colored * gain**2,
                self._filtered_white + self._filtered_color * gain**2)

    def apply(self, x):
        b0, b1, b2, a1, a2 = self._coeff
        if self._z1 is None:
            self._z1 = (1-b0) * x
            self._z2 = (b2-a2) * x
        y = b0 * x + self._z1
        self._z1 = b1 * x - a1 * y + self._z2
        self._z2 = b2 * x - a2 * y
        return y


class IntervalAverage:
    """Non-overlapping measurement averages at a fractional samples-per-record ratio."""

    def __init__(self, rate_hz, dt):
        self._fraction = rate_hz * dt
        self._phase = 0.
        self._sum = np.zeros(6)

    def add(self, values):
        self._phase += self._fraction
        if self._phase < 1. - 1e-12:
            self._sum += self._fraction * values
            return None
        self._phase = max(self._phase - 1., 0.)
        output = self._sum + (self._fraction - self._phase) * values
        self._sum = self._phase * values
        return output
