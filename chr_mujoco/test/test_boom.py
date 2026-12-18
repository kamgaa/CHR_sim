"""Regression checks for the separately mounted pitch-only tool."""
from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
import mujoco as mj
import numpy as np
import pytest
import yaml

from chr_mujoco.boom import LIMIT, TORQUE
from chr_mujoco.palletrone_380 import Palletrone380

DESCRIPTION = Path(get_package_share_directory('chr_description'))
DIRECTORY = Path(os.getenv('PALLETRONE_380_DIR', DESCRIPTION / 'mujoco' / 'palletrone_380')).expanduser()
ROOT = Path(__file__).resolve().parents[2]
GRIPPER = DESCRIPTION / 'meshes/arm/link4.STL'


@pytest.fixture
def plant():
    return Palletrone380(DIRECTORY, .002, gripper_mesh=GRIPPER, grid_m=0.)


def test_xm430_mount_and_distances(plant):
    m, d = plant.model, plant.data
    assert (m.nq, m.nv, m.nu) == (12, 11, 9)
    np.testing.assert_allclose(np.rad2deg(m.joint('xm430_pitch').range), [-15., 15.])
    for corner in ('FL', 'FR', 'RL', 'RR'):
        np.testing.assert_allclose(np.rad2deg(m.joint('tilt_' + corner).range), [-45., 45.])
        np.testing.assert_allclose(np.rad2deg(m.actuator('servo_' + corner).ctrlrange),
                                   [-45., 45.])
    axis = d.joint('xm430_pitch').xaxis
    np.testing.assert_allclose(axis, [0, 1, 0])
    hinge = d.body('xm430_bracket').xpos.copy()
    np.testing.assert_allclose(d.site('arm_dock_ref').xpos-hinge, [0, 0, .0405])
    np.testing.assert_allclose(d.body('counterweight').xipos-hinge, [-1.2, 0, 0])
    np.testing.assert_allclose(d.body('gripper').xpos-hinge, [1.5, 0, 0])
    np.testing.assert_allclose(d.site('gripper_tip').xpos-hinge, [1.75, 0, 0])
    assert m.body('counterweight').mass[0] == 1.
    assert m.body('gripper').mass[0] == .856
    assert not any(m.geom(i).name in ('gripper_contact', 'weight_contact')
                   for c in d.contact for i in c.geom)
    for q in (-LIMIT, LIMIT):
        mj.mj_resetDataKeyframe(m, d, m.key('hover').id)
        d.joint('xm430_pitch').qpos[0] = q
        mj.mj_forward(m, d)
        hinge = d.body('xm430_bracket').xpos
        axis_x = np.array([np.cos(q), 0., -np.sin(q)])
        np.testing.assert_allclose(d.body('gripper').xpos-hinge, 1.5*axis_x)
        np.testing.assert_allclose(d.body('counterweight').xipos-hinge, -1.2*axis_x)
        assert d.ncon == 0


def test_neutral_loaded_trim(plant):
    m, d = plant.model, plant.data
    mj.mj_resetDataKeyframe(m, d, m.key('hover').id)
    plant.boom.update()
    mj.mj_forward(m, d)
    np.testing.assert_allclose(d.qacc, 0., atol=1e-5)
    cfg = ROOT/'palletrone_flight_controller/config/palletrone_380_boom.yaml'
    params = yaml.safe_load(cfg.read_text())['palletrone_flight_controller']['ros__parameters']
    mass = m.body_mass.sum()
    assert params['mass_kg'] == pytest.approx(mass)
    com = d.subtree_com[m.body('airframe').id] - d.qpos[:3]
    np.testing.assert_allclose(com, [params['com_x_m'], params['com_y_m'],
                                     .075 - params['tilt_axis_above_com_m']], atol=1.e-7)
    matrix = np.zeros((m.nv, m.nv))
    mj.mj_fullM(m, d, matrix)
    inertia = np.diag(matrix)[3:6] - mass*(com@com - com**2)
    np.testing.assert_allclose(inertia, params['inertia_diagonal_kg_m2'], atol=1e-5)


def test_independent_servo(plant):
    m, d, servo = plant.model, plant.data, plant.boom
    mj.mj_resetDataKeyframe(m, d, m.key('hover').id)
    mj.mj_forward(m, d)
    ctrl = d.ctrl[:8].copy()
    assert servo.set_degrees(90.) == pytest.approx(15.)
    assert servo.set_degrees(-90.) == pytest.approx(-15.)
    with pytest.raises(ValueError):
        servo.set_degrees(float('nan'))
    servo.set_degrees(-5.)
    # Fixture holds the base while allowing the simulated shaft and load to move.
    for _ in range(1800):
        d.qpos[:7] = [0., 0., .65, 1., 0., 0., 0.]
        d.qvel[:6] = 0.
        servo.update()
        mj.mj_step(m, d)
        assert abs(servo.read()[2]) <= TORQUE
    assert np.degrees(servo.read()[0]) == pytest.approx(-5., abs=.1)
    np.testing.assert_array_equal(ctrl, d.ctrl[:8])
    cmd = d.ctrl[8]
    plant.apply_flight_command([12.]*4, [.04]*4)
    plant.stop_flight()
    assert d.ctrl[8] == cmd
    assert np.degrees(servo.goal) == pytest.approx(-5.)
