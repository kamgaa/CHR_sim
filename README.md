# Phalanx · Palletrone 380 XL430

ROS 2 Humble and MuJoCo simulation of the Palletrone 380, with a detachable
XM430 pitch bracket, long carbon tubes, an existing CHR gripper and a 1 kg
counterweight. All runtime model files are bundled with `chr_description`.

**[한국어 실행 및 키보드 조작 안내](PALLETRONE_380_KO.md)** · [센서 모델](SENSORS_KO.md)

## Fly with the long boom

Start in a fresh Ubuntu 22.04 or WSL2 terminal with ROS 2 Humble, colcon,
NumPy and MuJoCo available to the ROS Python interpreter. This configuration
was tested with MuJoCo 3.17.0. The interactive viewer needs a graphical session.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/phalanx_ws/src
cd ~/phalanx_ws
git clone --branch Phalanx --single-branch https://github.com/kamgaa/CHR_sim.git src/CHR_sim
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run bringup palletrone_380 --boom
```

The aircraft takes off to 0.65 m. Keep the terminal focused for keyboard input.
**T** raises the gripper, **G** lowers it, and **B** levels the bracket relative
to the aircraft. Each press changes the target by 1°. **Q** exits.

| Control | Keys |
|---|---|
| World X, Y and Z | W/S, A/D, R/F |
| Roll, pitch and yaw | I/K, J/L, U/O |
| Hold or return to the initial hover | Space or 0 |
| Independent XM430, ±15° | T/G/B |

The gripper flange is 1.50 m forward of the hinge and the counterweight centre
is 1.20 m aft. The four XL430 flight actuators allow ±45° in simulation. The
flight controller uses fixed mass properties for the level boom. Its outputs
control only the rotors and their tilt servos. The XM430 accepts separate
angle commands on `/chr/xm430/target_deg`.

```bash
# Automatic hover with the boom and no viewer
ros2 launch bringup palletrone_380.launch.py boom:=true render:=false

# Keyboard flight without the boom
ros2 run bringup palletrone_380
```

The public [sensor configuration](chr_mujoco/config/simulator.yaml) uses
synthetic IMU vibration and noise, gyro heading and delayed RTK updates.
The physical model and servo limits are simulation assumptions.

## Original CHR system

The original three-joint cone-harvesting robot remains available through
`ros2 run bringup teleop_terminal`. The following sections describe that system.

The default flight feedback is the IMU + RTK error-state EKF. The simulated
IMU supplies yaw independently. Compare `/chr/state` with `/chr/ground_truth`
or run with `state_source:=ground_truth` for ideal feedback.

## CHR architecture

| Package | Owns |
|---|---|
| `chr_description` | composed MuJoCo model and original arm meshes |
| `chr_msgs` | state, reference and actuator messages |
| `chr_mujoco` | physics stepping and the only plant input boundary |
| `chr_controller` | constrained whole-body planning, FK/Jacobian/DLS-IK |
| `palletrone_flight_controller` | base-pose PID, attitude PD, DOB and allocation |
| `arm_controller` | bounded J1--J3 pass-through position command |
| `chr_commander` | interactive TCP position and attitude keyboard commands |
| `bringup` | launch composition |

Controllers write to the plant only through the two actuator topics:

```text
/chr/target/* -> chr_controller -> /chr/reference
                                   |             |
                        flight controller   arm controller
                                   |             |
                    /chr/actuator/palletrone  /chr/actuator/arm
                                   \             /
                                      chr_mujoco
                                          |
                                      /chr/state
```

`ChrReference` is the common high-level command. It contains base position,
base quaternion, base twist and J1--J3. Palletrone roll and pitch commands are
always zero, so the independent coordinates are
`[x_b,y_b,z_b,yaw_b,J1,J2,J3]`.

## Build the original CHR packages

```bash
cd ~/phalanx_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The Python `mujoco` package and NumPy must be available to the same Python used by
ROS 2. Native MuJoCo 3.x is not linked by the controllers.

## Run the original CHR simulation

Keyboard teleop in the current terminal (WSL or Linux). Press Q to stop the
whole stack. Add `--record` to save a bag in `./bags`, `--ground-truth` for
ideal feedback or `--headless` to disable the viewer.

```bash
ros2 run bringup teleop_terminal
```

Hold mode:

```bash
ros2 launch bringup simulation.launch.py planner_mode:=hold render:=true
```

DLS whole-body TCP pose IK mode:

```bash
ros2 launch bringup simulation.launch.py planner_mode:=dls_ik render:=true
ros2 topic pub --once /chr/target/tcp_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 0.20, y: 0.10, z: 0.45}, orientation: {w: 1.0}}}"
```

Interactive keyboard teleop (starts the full stack in `dls_ik` mode and opens a
dedicated terminal):

```bash
ros2 launch bringup teleop.launch.py render:=true
```

Keys are `W/S` X, `A/D` Y, `R/F` Z, `I/K` roll, `J/L` pitch and `U/O` yaw.
Position increments are expressed in the world frame; attitude increments use
the current TCP-local axes. Press `Space` to hold the measured pose, `0` for the
startup pose, and `Q` or `Esc` to quit.

External planner or RL input:

```bash
ros2 launch bringup simulation.launch.py planner_mode:=external render:=true
```

Publish `chr_msgs/msg/ChrReference` on `/chr/target/whole_body`. The controller
normalizes the quaternion and clamps arm joint limits before republishing.

## Data logging

The original CHR launch files record the control, sensor and diagnostic topics by default.
For the 380 use `ros2 run bringup palletrone_380 --boom --record`. See
[`data_logging/README.md`](data_logging/README.md) for bag conversion and MATLAB
plots. Set `record:=false` to run without recording.

## Design notes

- Default mode is a stationary hover reference and zero arm joints.
- The arm controller holds the measured joint pose if its reference expires.
  The simulator zeros actuator effort if low-level commands expire.
- The current gains and inertia are simulation starting values, not hardware gains.
- `arm_mount` in `chr_description/mujoco/chr.xml` includes passive roll and
  pitch compliance. The IK reference uses the unloaded transform. Compare
  against a fixed mount with `ros2 run bringup teleop_terminal --rigid-mount`
  or launch with `flexible_mount:=false`. See [mount settings](SENSORS_KO.md).
- RL policies should publish through the `external` target contract so that
  joint limits and low-level control remain active.
- The pose DLS solver owns all seven independent coordinates and uses a weighted
  6x7 Jacobian. Tune its coordinate scales before aggressive flight motion.
