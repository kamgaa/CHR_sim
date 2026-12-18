"""Check applied thrust in the installed MuJoCo scene on the physics clock."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import yaml

from chr_mujoco.mujoco_plant import MuJoCoPlant


def make_plant(dt=.002, **motor):
    model = Path(get_package_share_directory('chr_description')) / 'mujoco/scene.xml'
    return MuJoCoPlant(str(model), dt, [0., 0., 1.2], [0.] * 3, **motor)


@pytest.mark.parametrize('dt', [.001, .002, .004])
def test_motor_step_per_rotor(dt):
    cfg = Path(get_package_share_directory('chr_mujoco')) / 'config/simulator.yaml'
    motor = yaml.safe_load(cfg.read_text())['chr_mujoco']['ros__parameters']['motor']
    plant = make_plant(dt, **motor)
    mass = plant.model.body_subtreemass[plant.model.body('base').id]
    hover_force = mass * np.linalg.norm(plant.model.opt.gravity)
    plant.apply_flight_command([14.] * 4, [0.] * 4)
    for _ in range(round(.1 / dt)):
        plant.step()
    initial = np.sqrt(plant.snapshot().rotor_thrust)
    # Different directions in the same physics step. Saturate before filtering.
    target = np.sqrt([38.52, .5, 16., 12.])
    tau = np.array([motor['tau_up_s'], motor['tau_down_s']] * 2)
    rate = np.divide(1., tau, out=np.full_like(tau, np.inf), where=tau > 0.)
    plant.apply_flight_command([100., -2., 16., 12.], [0.] * 4)
    for k in range(1, round(.1 / dt) + 1):
        plant.step()
        speed = target + (initial - target) * np.exp(-k * dt * rate)
        np.testing.assert_allclose(plant.snapshot().rotor_thrust, speed ** 2, atol=1e-10)
        assert plant.thrust_ratio() == pytest.approx(np.sum(speed ** 2) / hover_force)


def test_watchdog_and_restart():
    plant = make_plant()
    plant.apply_flight_command([16.] * 4, [0.] * 4)
    plant.step()
    first = plant.snapshot().rotor_thrust
    assert np.all((first > .5) & (first < 16.))
    for _ in range(20):
        plant.step()
    plant.stop_flight()
    plant.step()
    np.testing.assert_allclose(plant.snapshot().rotor_thrust, .5)
    plant.apply_flight_command([16.] * 4, [0.] * 4)
    plant.step()
    np.testing.assert_allclose(plant.snapshot().rotor_thrust, first)


def test_bypass_and_rejected_command():
    plant = make_plant(tau_up_s=0., tau_down_s=0.)
    plant.apply_flight_command([16.] * 4, [0.] * 4)
    plant.step()
    np.testing.assert_allclose(plant.snapshot().rotor_thrust, 16.)
    plant.apply_flight_command([5.] * 4, [0.] * 4)
    with pytest.raises(ValueError):
        plant.apply_flight_command([30.] * 4, [0., 0., np.nan, 0.])
    plant.step()
    np.testing.assert_allclose(plant.snapshot().rotor_thrust, 5.)


@pytest.mark.parametrize('invalid', [-.01, np.nan, np.inf])
def test_invalid_time_constants(invalid):
    with pytest.raises(ValueError, match='motor time constants'):
        make_plant(tau_up_s=invalid)
    with pytest.raises(ValueError, match='motor time constants'):
        make_plant(tau_down_s=invalid)
