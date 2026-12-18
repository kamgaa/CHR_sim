"""Flight-only adapter for the Palletrone 380 upright XL430 MJCF."""

from pathlib import Path

import mujoco
import numpy as np

from .boom import BoomServo, add_boom
from .mujoco_plant import DEFAULT_TAU_DOWN_S, DEFAULT_TAU_UP_S, FlightPlant, FlightSnapshot

# This is the published actuator order as well as the order in the new MJCF.
CORNERS = ('FL', 'FR', 'RL', 'RR')
DEFAULT_GRID_M = .20


def _load_scene(path, grid_m, gripper_mesh):
    """Apply a world-aligned floor texture without modifying the source MJCF."""
    if not np.isfinite(grid_m) or grid_m < 0:
        raise ValueError('grid_m must be finite and non-negative')
    spec = mujoco.MjSpec.from_file(str(path))
    # Extend only the four flight servos. The optional tool hinge has its own limit.
    for corner in CORNERS:
        spec.joint('tilt_' + corner).range[:] = [-np.pi/4, np.pi/4]
        spec.actuator('servo_' + corner).ctrlrange[:] = [-np.pi/4, np.pi/4]
    if gripper_mesh is not None:
        add_boom(spec, gripper_mesh)
    if grid_m == 0:
        return spec.compile()
    # One texture tile spans five grid intervals. Lines straddle pixel boundaries.
    cells = 5
    size = 100 * cells
    pixel = np.arange(size) + .5 - size / 2
    tile = np.empty((size, size, 3), dtype=np.uint8)
    tile[:] = (137, 147, 152)
    for period, width, color in ((size // cells, 2, (101, 118, 130)), (size, 4, (76, 97, 110))):
        line = np.minimum(pixel % period, period - pixel % period) < width / 2
        tile[line, :] = tile[:, line] = color
    spec.add_texture(name='flight_grid', type=mujoco.mjtTexture.mjTEXTURE_2D,
                     width=size, height=size, nchannel=3, data=tile.ravel())
    floor = spec.material(spec.geom('floor').material)
    floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'flight_grid'
    floor.texuniform = True
    # MuJoCo maps a 2 m plane span to one repeat, centered on the origin.
    floor.texrepeat[:] = 2. / (cells * grid_m)
    floor.rgba[:3] = 1.
    return spec.compile()


class Palletrone380(FlightPlant):
    """Load the supplied aircraft without the CHR arm, its mount or a TCP."""

    def __init__(self, directory, timestep, *, tau_up_s=DEFAULT_TAU_UP_S,
                 tau_down_s=DEFAULT_TAU_DOWN_S, grid_m=DEFAULT_GRID_M, gripper_mesh=None):
        directory = Path(directory).expanduser()
        self.model = _load_scene(directory / 'scene.xml', grid_m, gripper_mesh)
        m = self.model
        expected = (11, 10, 8) if gripper_mesh is None else (12, 11, 9)
        if ((m.nq, m.nv, m.nu) != expected or
                mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'XL430_case_FL') < 0):
            raise ValueError('Unexpected 380 XL430 model layout')
        if m.joint('airframe_free').qposadr[0] != 0:
            raise ValueError('Expected the free joint at the start of qpos')
        self._imu = m.site('imu_ref').id
        self._actuator_ids = {m.actuator(i).name: i for i in range(m.nu)}
        self._sensor_ids = {name: m.sensor(name).id for name in ('body_acceleration', 'body_gyro')}
        self._tilts = m.jnt_qposadr[[m.joint('tilt_' + c).id for c in CORNERS]]
        self.data = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, self.data, m.key('landed').id)
        self._setup_flight('airframe', tuple('thrust_' + c for c in CORNERS),
                           tuple('servo_' + c for c in CORNERS), timestep, tau_up_s, tau_down_s)
        mujoco.mj_forward(m, self.data)
        self._prop_ids = [m.body('prop_visual_' + c).id for c in CORNERS]
        table = np.genfromtxt(directory / 'cine77_bench.csv', delimiter=',', names=True)
        self._bench_thrust = np.r_[0., table['thrust_N']]
        self._bench_rpm = np.r_[0., table['rpm']]
        self._phase = np.zeros(4)
        self._last_draw = 0.
        self.boom = BoomServo(m, self.data) if gripper_mesh is not None else None

    def step(self):
        if self.boom is not None:
            self.boom.update()
        super().step()

    def snapshot(self) -> FlightSnapshot:
        # The free joint is the airframe frame. framequat on a MuJoCo body
        # would instead include the principal-inertia orientation.
        d = self.data
        return FlightSnapshot(
            base_position=d.qpos[:3].copy(), base_quaternion=d.qpos[3:7].copy(),
            base_linear_velocity=d.qvel[:3].copy(), base_angular_velocity=d.qvel[3:6].copy(),
            rotor_tilt=d.qpos[self._tilts], rotor_thrust=d.actuator_force[self._rotor_actuator_ids])

    def navigation_sensors(self):
        # Co-locate the simulated RTK antenna and IMU at the X-frame origin.
        return (self._sensor_data('body_acceleration', 3), self._sensor_data('body_gyro', 3),
                self.data.site_xpos[self._imu].copy())

    def update_prop_visuals(self, visual_speed=.025):
        """Change only the massless graphics, with the demo's spin direction and scale."""
        dt = self.data.time - self._last_draw
        self._last_draw = self.data.time
        rpm = np.interp(self.data.actuator_force[self._rotor_actuator_ids],
                        self._bench_thrust, self._bench_rpm)
        self._phase += rpm * (2 * np.pi * dt * visual_speed / 60.) * [1., -1., -1., 1.]
        self._phase %= 2 * np.pi
        self.model.body_quat[self._prop_ids, 0] = np.cos(.5 * self._phase)
        self.model.body_quat[self._prop_ids, 3] = np.sin(.5 * self._phase)
