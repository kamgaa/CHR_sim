"""Physics and ROS contract for the compliant airframe to arm attachment."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import mujoco
import numpy as np
import pytest

from chr_mujoco.model_names import ARM_JOINTS, MOUNT_JOINTS
from chr_mujoco.mujoco_plant import MuJoCoPlant
from chr_mujoco.state_interface import make_joint_state, make_mount_state


def plant(**kwargs):
    path = Path(get_package_share_directory('chr_description')) / 'mujoco/scene.xml'
    return MuJoCoPlant(str(path), .002, [0., 0., 1.2], [0.] * 3, **kwargs)


def test_neutral_geometry_and_independent_arm_interface():
    flexible = plant()
    rigid = plant(flexible_mount=False)
    assert flexible.model.nv == rigid.model.nv + 2
    assert flexible.model.nu == rigid.model.nu == 11
    np.testing.assert_allclose(flexible.model.body_mass, rigid.model.body_mass)
    np.testing.assert_allclose(flexible.snapshot().tcp_position, rigid.snapshot().tcp_position)
    for p in [flexible, rigid]:
        np.testing.assert_array_equal(p.model.key('home').qpos, p.model.qpos0)
        assert p.data.ncon == 0
        p.apply_arm_command([.1, 0., -.1], [0.] * 3, [20.] * 3, [1.] * 3, [0.] * 3)
        p.step()
        stamp = Time(nanosec=2000000)
        arm = make_joint_state(p.snapshot(), stamp)
        mount = make_mount_state(*p.mount_state(), stamp)
        assert arm.name == list(ARM_JOINTS)
        np.testing.assert_allclose(arm.effort, [2., 0., -2.])
        assert mount.name == list(MOUNT_JOINTS)
        assert mount.header.frame_id == 'base'
        assert mount.header.stamp == arm.header.stamp
    assert np.linalg.norm(flexible.mount_state()[1]) > 0.
    np.testing.assert_array_equal(rigid.mount_state(), np.zeros((2, 2)))


@pytest.mark.parametrize('axis', [0, 1])
def test_release_bends_tcp_reacts_on_base_and_rings_down(axis):
    p = plant()
    # Isolate free vibration from gravity and flight/arm inputs.
    p.model.opt.disableflags |= (mujoco.mjtDisableBit.mjDSBL_ACTUATION |
                                 mujoco.mjtDisableBit.mjDSBL_GRAVITY)
    nominal = p.data.site('tcp').xpos.copy()
    p.data.joint(MOUNT_JOINTS[axis]).qpos[0] = np.deg2rad(.4)
    mujoco.mj_forward(p.model, p.data)
    assert .005 < np.linalg.norm(p.data.site('tcp').xpos - nominal) < .006
    history = []
    for _ in range(300):
        p.step()
        history.append(p.mount_state()[0][axis])
    assert min(history) < 0.  # rebound
    assert np.max(np.abs(history[250:])) < np.deg2rad(.01)
    assert np.linalg.norm(p.data.qpos[4:7]) > 1e-6


def test_mount_scales_change_passive_torque_only():
    p = plant(mount_stiffness_scale=.5, mount_damping_scale=2.)
    for name in MOUNT_JOINTS:
        p.data.joint(name).qpos[0] = .005
        p.data.joint(name).qvel[0] = .1
    mujoco.mj_forward(p.model, p.data)
    for name, damping in zip(MOUNT_JOINTS, [1., .55]):
        dof = p.model.jnt_dofadr[p.model.joint(name).id]
        assert p.data.qfrc_passive[dof] == pytest.approx(-110. * .005 - 2. * damping * .1)
    np.testing.assert_allclose(p.mount_state(), [[.005, .005], [.1, .1]])
    assert p.model.joint('J1').damping[0] == pytest.approx(.03)


@pytest.mark.parametrize('bad', [
    {'mount_stiffness_scale': 0.}, {'mount_stiffness_scale': np.nan},
    {'mount_damping_scale': -.1}, {'mount_damping_scale': np.inf}])
def test_reject_invalid_mount_parameters(bad):
    with pytest.raises(ValueError, match='mount'):
        plant(**bad)
