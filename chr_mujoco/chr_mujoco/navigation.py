"""IMU mechanization and position-aided, delayed error-state EKF."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import mujoco
import numpy as np

from .sensors import (FixStatus, Imu, ImuSample, RtkMeasurement, RtkReceiver,
                      SensorConfig, yaw, yaw_quaternion)


def _skew(v: np.ndarray) -> np.ndarray:
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def _rotation(q: np.ndarray) -> np.ndarray:
    r = np.empty(9)
    mujoco.mju_quat2Mat(r, q)
    return r.reshape(3, 3)


def _with_heading(q: np.ndarray, heading: float) -> np.ndarray:
    # Left multiplication about world Z preserves the estimated roll and pitch.
    result = np.empty(4)
    mujoco.mju_mulQuat(result, yaw_quaternion(heading - yaw(q)), q)
    return result / np.linalg.norm(result)


@dataclass(frozen=True)
class NavState:
    position: np.ndarray
    velocity: np.ndarray
    quaternion: np.ndarray
    accel_bias: np.ndarray
    gyro_bias: np.ndarray

    def advance(self, imu: ImuSample, dt: float, gravity: np.ndarray,
                rotation: np.ndarray | None = None) -> NavState:
        if rotation is None:
            rotation = _rotation(self.quaternion)
        acceleration = rotation @ (imu.filtered[:3] - self.accel_bias) + gravity
        q = self.quaternion.copy()
        mujoco.mju_quatIntegrate(q, imu.filtered[3:] - self.gyro_bias, dt)
        return NavState(
            self.position + dt * (self.velocity + 0.5 * dt * acceleration),
            self.velocity + dt * acceleration, _with_heading(q, imu.heading),
            self.accel_bias, self.gyro_bias)


class ErrorStateEKF:
    """15 errors [dp, dv, local dtheta, dba, dbg]. Attitude maps body to ENU."""

    def __init__(self, cfg: SensorConfig, dt: float, initial_position, gravity):
        self.dt = dt
        self.gravity = np.array(gravity, dtype=float)
        self.state = NavState(np.array(initial_position, dtype=float), np.zeros(3),
                              yaw_quaternion(cfg.initial_yaw_rad), np.zeros(3), np.zeros(3))
        # Known launch area, level stationary start. Yaw prior is set by the IMU.
        std = np.repeat([0.2, 0.05, 0.01, cfg.accel_bias_std, cfg.gyro_residual_std], 3)
        self.P = np.diag(std**2)
        self._gate = cfg.rtk_gate_squared
        self._identity = np.eye(15)
        self._transition = self._identity.copy()
        self._transition[:3, 3:6] = np.eye(3) * dt
        self._transition[6:9, 12:15] = -np.eye(3) * dt
        # Use the continuous noise densities for integrated increments. Filtered
        # consecutive samples are correlated, so their point variance is not Q.
        density = np.repeat([0., cfg.accel_noise_density, cfg.gyro_noise_density,
                             cfg.accel_bias_walk, cfg.gyro_bias_walk], 3)
        self._Q = np.diag(density**2 * dt)
        self._Q[:3, :3] = self._Q[3:6, 3:6] * (dt**2 / 3)
        self._Q[:3, 3:6] = self._Q[3:6, :3] = self._Q[3:6, 3:6] * (dt / 2)

    def predict(self, imu: ImuSample) -> None:
        x, dt = self.state, self.dt
        rotation = _rotation(x.quaternion)
        f = imu.filtered[:3] - x.accel_bias
        omega = imu.filtered[3:] - x.gyro_bias
        transition = self._transition
        transition[3:6, 6:9] = -dt * rotation @ _skew(f)
        transition[3:6, 9:12] = -dt * rotation
        transition[:3, 6:12] = (0.5 * dt) * transition[3:6, 6:12]
        transition[6:9, 6:9] = self._identity[6:9, 6:9] - dt * _skew(omega)
        self.P = transition @ self.P @ transition.T + self._Q
        self.state = x.advance(imu, dt, self.gravity, rotation)

    def correct(self, fix: RtkMeasurement) -> bool:
        """Position only, H = [I 0]. Reject a missing fix or a large innovation."""
        if fix.status == FixStatus.NO_FIX:
            return False
        x = self.state
        innovation = fix.position - x.position
        noise = np.diag(fix.variance)
        residual_cov = self.P[:3, :3] + noise
        if innovation @ np.linalg.solve(residual_cov, innovation) > self._gate:
            return False
        gain = np.linalg.solve(residual_cov, self.P[:3, :]).T
        # Project out heading sensitivity in local attitude and gyro-bias errors.
        # The yaw of the published quaternion comes exclusively from the IMU.
        axis = _rotation(x.quaternion)[2].copy()
        axis[0] = 0.
        axis /= max(np.linalg.norm(axis), 1e-12)
        tilt = np.eye(3) - np.outer(axis, axis)
        gain[6:9] = tilt @ gain[6:9]
        gain[12:15] = tilt @ gain[12:15]
        dx = gain @ innovation
        q = x.quaternion.copy()
        mujoco.mju_quatIntegrate(q, dx[6:9], 1.)
        self.state = NavState(x.position + dx[:3], x.velocity + dx[3:6],
                              _with_heading(q, yaw(x.quaternion)),
                              x.accel_bias + dx[9:12], x.gyro_bias + dx[12:15])
        # Joseph covariance update and right-error reset after quaternion injection.
        residual = self._identity.copy()
        residual[:, :3] -= gain
        posterior = residual @ self.P @ residual.T + gain @ noise @ gain.T
        reset = self._identity.copy()
        reset[6:9, 6:9] -= 0.5 * _skew(dx[6:9])
        posterior = reset @ posterior @ reset.T
        self.P = (posterior + posterior.T) * 0.5
        return True


class Navigation:
    """Fuse in acquisition order, then propagate to the controller's current tick."""

    def __init__(self, cfg: SensorConfig, dt: float, initial_position, gravity):
        cfg.validate(dt)
        imu_seed, gps_seed = np.random.SeedSequence(cfg.seed).spawn(2)
        self.imu = Imu(cfg, dt, np.random.default_rng(imu_seed))
        self.receiver = RtkReceiver(cfg, dt, np.random.default_rng(gps_seed))
        self.ekf = ErrorStateEKF(cfg, dt, initial_position, gravity)
        self.current = self.ekf.state
        self._delay = round(cfg.rtk_delay_s / dt)
        self._pending: deque[tuple[ImuSample, RtkMeasurement | None]] = deque()
        self._tick = 0

    def step(self, force, rate, antenna, stamp=None, *,
             thrust_ratio=0.) -> tuple[ImuSample, RtkMeasurement | None, bool]:
        # mj_step exposes the site sensors at the start of [k, k+1]. A fix
        # belongs before its corresponding IMU increment, even if it arrives late.
        sample = self.imu.read(force, rate, thrust_ratio)
        measurement = self.receiver.sample(self._tick, antenna, stamp)
        self._tick += 1
        self._pending.append((sample, measurement))
        delivered, fused = None, False
        if len(self._pending) > self._delay:
            delayed_imu, delivered = self._pending.popleft()
            if delivered is not None:
                fused = self.ekf.correct(delivered)
            self.ekf.predict(delayed_imu)
        if fused or not self._pending:
            self.current = self.ekf.state
            for imu, _ in self._pending:
                self.current = self.current.advance(imu, self.ekf.dt, self.ekf.gravity)
        else:
            self.current = self.current.advance(sample, self.ekf.dt, self.ekf.gravity)
        return sample, delivered, fused
