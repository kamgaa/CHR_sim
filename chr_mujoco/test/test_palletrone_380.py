"""Check the supplied XL430 plant independently of ROS scheduling."""

import os
from pathlib import Path

from builtin_interfaces.msg import Time
from ament_index_python.packages import get_package_share_directory
import mujoco
import numpy as np
import pytest

from chr_mujoco.palletrone_380 import CORNERS, Palletrone380
from chr_mujoco.state_interface import make_chr_state

DESCRIPTION = Path(get_package_share_directory('chr_description'))
DIRECTORY = Path(os.getenv('PALLETRONE_380_DIR', DESCRIPTION / 'mujoco' / 'palletrone_380')).expanduser()


def test_airframe_without_arm_or_imu_axis_rotation():
    p = Palletrone380(DIRECTORY, .002)
    m, d = p.model, p.data
    assert (m.nq, m.nv, m.nu) == (11, 10, 8)
    assert m.body_mass.sum() == pytest.approx(2.82957212412)
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'arm_mount') == -1
    assert p.snapshot().base_position[2] == pytest.approx(.225)
    mujoco.mj_resetDataKeyframe(m, d, m.key('hover').id)
    mujoco.mj_forward(m, d)
    specific_force, rate, antenna = p.navigation_sensors()
    np.testing.assert_allclose(specific_force, [0., 0., 9.81], atol=1e-7)
    np.testing.assert_allclose(rate, 0.)
    np.testing.assert_allclose(antenna, [0., 0., .65])
    msg = make_chr_state(p.snapshot(), Time())
    assert msg.base_pose.orientation.w == pytest.approx(1.)
    np.testing.assert_allclose(msg.rotor_thrust, np.full(4, 6.9395256344))
    np.testing.assert_allclose(msg.joint_position, 0.)


def test_native_order_and_watchdog():
    p = Palletrone380(DIRECTORY, .002, tau_up_s=0., tau_down_s=0.)
    p.apply_flight_command([2., 4., 6., 8.], [-1., -.2, .3, 1.])
    p.step()
    expected = [-np.pi/4, -.2, .3, np.pi/4]
    for i, name in enumerate(CORNERS):
        assert p.data.actuator('thrust_' + name).force[0] == pytest.approx(2*(i+1))
        assert p.data.actuator('servo_' + name).ctrl[0] == pytest.approx(expected[i])
    p.stop_flight()
    p.step()
    np.testing.assert_allclose(p.snapshot().rotor_thrust, 0.)


def test_bldc_lag_and_spin_do_not_feed_back_graphics():
    p = Palletrone380(DIRECTORY, .002)
    p.apply_flight_command([7.] * 4, [0.] * 4)
    p.step()
    np.testing.assert_allclose(p.snapshot().rotor_thrust, 7*(1-np.exp(-.002/.0125))**2)
    mujoco.mj_forward(p.model, p.data)
    previous = p.data.qacc.copy()
    p.update_prop_visuals()
    mujoco.mj_forward(p.model, p.data)
    assert abs(p.model.body('prop_visual_FL').quat[3]) > 1.e-6
    np.testing.assert_allclose(p.data.qacc, previous, atol=1.e-9)


def test_floor_grid_matches_scale_and_does_not_change_dynamics():
    plain = Palletrone380(DIRECTORY, .002, grid_m=0.)
    grid = Palletrone380(DIRECTORY, .002)
    fine = Palletrone380(DIRECTORY, .002, grid_m=.10)
    assert grid.model.ntex == plain.model.ntex + 1
    for p, repeat in ((grid, 2.), (fine, 4.)):
        m = p.model
        material = m.geom('floor').matid[0]
        assert m.mat_texid[material, mujoco.mjtTextureRole.mjTEXROLE_RGB] == m.texture('flight_grid').id
        np.testing.assert_allclose(m.mat_texrepeat[material], [repeat, repeat])
    for p in (plain, grid):
        p.apply_flight_command([8.] * 4, [.02] * 4)
        for _ in range(100):
            p.step()
    np.testing.assert_array_equal(plain.data.qpos, grid.data.qpos)
    np.testing.assert_array_equal(plain.data.sensordata, grid.data.sensordata)


@pytest.mark.parametrize('invalid', [-.1, float('inf'), float('nan')])
def test_invalid_grid_spacing(invalid):
    with pytest.raises(ValueError, match='grid_m'):
        Palletrone380(DIRECTORY, .002, grid_m=invalid)


def test_xl430_flight_limits():
    p = Palletrone380(DIRECTORY, .002, grid_m=0.)
    for corner in CORNERS:
        np.testing.assert_allclose(p.model.joint('tilt_' + corner).range, [-np.pi/4, np.pi/4])
        np.testing.assert_allclose(p.model.actuator('servo_' + corner).ctrlrange,
                                   [-np.pi/4, np.pi/4])
    for sign in (-1., 1.):
        for angle in (40., 55.):
            p.apply_flight_command([0.]*4, [sign * np.deg2rad(angle)]*4)
            expected = sign * np.deg2rad(min(45., angle))
            for corner in CORNERS:
                assert p.data.actuator('servo_' + corner).ctrl[0] == pytest.approx(expected)
