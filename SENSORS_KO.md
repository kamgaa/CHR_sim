# WSL에서 센서 기반 비행 제어 실행하기

Ubuntu 22.04와 ROS 2 Humble 기준이다. 기본 실행에서는 비행 제어기가
IMU와 RTK 위치로 추정한 기체 상태를 받는다. 키보드로 조작하는 대상은
로봇팔 끝의 TCP 목표다. 전신 역기구학이 기체와 팔의 명령을 함께 계산한다.

## 빌드된 작업 공간에서 실행

```bash
cd ~/phalanx_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run bringup teleop_terminal
```

MuJoCo 창이 열리면 **명령을 실행한 터미널**로 포커스를 돌린다.
`TCP target initialized`가 뜬 뒤 영문 입력 상태에서 키를 누른다.
예를 들어 W를 세 번 누르면 TCP의 목표 X가 3 cm 증가한다.

| 키 | 동작 |
|---|---|
| W / S, A / D, R / F | 월드 X, Y, Z축으로 각각 +1 / −1 cm |
| I / K, J / L, U / O | TCP 로컬 roll, pitch, yaw를 각각 +3 / −3° 회전 |
| G | 자동 궤적 켜기 또는 끄기. 기본 설정은 XYZ 이동 |
| Space / 0 | 현재 측정한 TCP 자세 유지 / 시작 시 TCP 자세로 복귀 |
| P / ? | 목표 출력 / 키 도움말 |
| Q / Esc | 키보드 노드와 시뮬레이션 종료 |

다음은 각각 별도로 실행할 수 있는 예다. 시뮬레이터를 중복 실행하면
같은 토픽으로 제어 명령이 섞일 수 있다.

```bash
ros2 run bringup teleop_terminal --record       # ./bags에 rosbag 저장
ros2 run bringup teleop_terminal --headless     # 뷰어 없이 같은 키 사용
ros2 run bringup teleop_terminal --ground-truth # 원본 기체 상태로 비교
ros2 launch bringup simulation.launch.py planner_mode:=hold render:=true record:=false
```

키보드 실행기는 기본적으로 녹화를 끈다. 실행 로그는 `./log/teleop-*.log`에서
볼 수 있다. 기존 `simulation.launch.py`와 `teleop.launch.py`는 기본 녹화를
유지하며 `state_source:=ekf` 또는 `state_source:=ground_truth`를 받는다.

## 동체와 팔의 탄성 결합

기본 실행에서는 팔의 고정점 `arm_mount`에서 동체 기준 롤과 피치 방향으로
약간 휘어질 수 있다. 장착 위치와 요 방향은 고정한다. 팔이 가속하면 결합부의
탄성력과 감쇠력이 팔과 동체 양쪽에 작용한다. 동체 IMU와 팔 끝 TCP는 이 움직임을
반영한다. 역기구학은 무부하 기준 장착 자세를 그대로 사용한다. 제어 대상은
기존과 같은 J1~J3이고 두 수동 축의 변형은 별도로 기록한다.

[MuJoCo 수동 관절](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint)의
복원 토크는 각 축에서 `−kθ − cθ̇`로 모델링했다.
[chr.xml](chr_description/mujoco/chr.xml)의 값은 작은 흔들림을 보기 위한 초기 가정이다.
실기체 강성·감쇠는 측정하지 않았다. 두 축에는 약 ±2°에서 작동하는 소프트 리미트가 있다.

| 동체 기준 축 | 강성 k (N·m/rad) | 감쇠 c (N·m·s/rad) |
|---|---:|---:|
| 롤 (X) | 220 | 1.00 |
| 피치 (Y) | 220 | 0.55 |

키보드로 I/K 또는 J/L을 눌러 팔 끝 자세를 바꾼 후 아래 명령으로 비교할 수 있다.
기존 실행은 Q로 종료한 뒤 다음 실행을 시작한다.

```bash
ros2 run bringup teleop_terminal --rigid-mount
# launch로 시작할 때는 아래와 같이 사용한다.
ros2 launch bringup simulation.launch.py flexible_mount:=false record:=false
```

`/chr/arm_mount`는 250 Hz로 발행되는 `sensor_msgs/msg/JointState`이다.
`position`은 동체에 대한 상대 각도(rad), `velocity`는 각속도(rad/s)이며
두 배열 모두 롤, 피치 순이다. 강체 모드에서는 두 축을 모델에서 제거하고
진단값을 0으로 기록한다. `--record`로 저장한 rosbag에도 포함된다.

시뮬레이션이 실행 중일 때 두 번째 WSL 터미널에서 최근 8초간의 두 각도를
도(°) 단위로 볼 수 있다. `-s`는 이 그래프 도구에서만 사용자 패키지를
제외하므로 WSL에 설치된 시스템 Matplotlib과 NumPy를 함께 사용한다.

```bash
cd ~/phalanx_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
MPLBACKEND=Qt5Agg python3 -s src/CHR_sim/data_logging/plot_mount.py
```

한 시점의 각도와 각속도는 `ros2 topic echo --once /chr/arm_mount`로 확인한다.

[simulator.yaml](chr_mujoco/config/simulator.yaml)의 `mount.stiffness_scale`을
낮추면 같은 하중에서 더 휘고, `mount.damping_scale`을 낮추면 잔진동이 오래간다.
둘 다 기본값은 1.0이다. 변경한 후 작업 공간에서 아래 명령을 실행한다.

```bash
cd ~/phalanx_ws
colcon build --symlink-install --packages-select chr_mujoco
source install/setup.bash
ros2 run bringup teleop_terminal
```

## BLDC 모터 응답

기본 실행에서는 네 로터가 각각 1차 지연을 거친다.
[PX4 Gazebo X500 기본 설정](https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500/model.sdf)에서
가속 12.5 ms, 감속 25 ms를 가져왔다. CINE77 977KV의 실제 응답은 확인되지 않았다.
기존 CINE77 정적 추력 범위와 틸트 서보 설정은 유지한다.

[Gazebo의 모터 모델](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/multicopter_motor_model/MulticopterMotorModel.cc)처럼
회전수 변화량이 약 63.2%에 이르는 시간을 시상수로 쓴다.
비행 제어기의 목표 추력(250 Hz)을 0.5~38.52 N으로 제한한 뒤,
회전수에 비례하는 값 `s = sqrt(T)`를 아래 식으로 로터별로 갱신한다.
기본 물리 스텝 `dt`는 2 ms(500 Hz)다.

```text
s_next = s + (1 - exp(-dt / tau)) * (sqrt(T_command) - s)
T_applied = s_next²
```

`/chr/actuator/palletrone.rotor_thrust`는 명령이며
`/chr/ground_truth.rotor_thrust`와 `/chr/state.rotor_thrust`는 실제 적용된 추력이다.
예를 들어 14 → 16 N의 변화량 중 95%에 약 38 ms, 16 → 14 N은 약 76 ms에 도달한다.
비행 명령이 0.2초 넘게 끊기면 기존 워치독이 각 로터를 즉시 모델 최솟값인 0.5 N으로 초기화한다.

`chr_mujoco/config/simulator.yaml`의 `motor.tau_up_s`, `motor.tau_down_s`에
초 단위 값을 넣고 다시 빌드한다. 한 방향을 `0.0`으로 두면 해당 방향은 즉시 반응한다.
설정을 바꾸지 않고 지연을 끄려면 아래 두 명령 중 하나를 실행한다.
`--ground-truth`는 기체 상태 피드백만 바꾸므로 모터 지연과 독립적으로 쓸 수 있다.

```bash
ros2 run bringup teleop_terminal --no-motor-lag
ros2 launch bringup simulation.launch.py motor_lag:=false record:=false
```

## 제어기가 받는 정보

| 토픽 | 기본 주기 | 내용 |
|---|---:|---|
| `/chr/imu/raw` | 500 Hz | MuJoCo 기체 좌표계의 가속도계 비력과 자이로 각속도에 잡음과 바이어스를 적용. 자세는 미제공 |
| `/chr/imu/combined` | 250 Hz | 같은 원신호를 구간별로 평균. PX4 `sensor_combined`와 비교하는 용도 |
| `/chr/imu/filtered` | 500 Hz | LPF 출력, 영점 보정된 각속도, 자이로를 적분한 자세 |
| `/chr/rtk/fix` | 10 Hz | 단일 안테나의 지역 ENU 위치, 축별 분산, 측정 시각, 수신 상태와 융합 여부 |
| `/chr/state` | 250 Hz | 비행 제어기가 읽는 위치·선속도·자세·각속도. 기존 `ChrState` 형식 유지 |
| `/chr/ground_truth` | 250 Hz | 평가용 MuJoCo 참값. 같은 타임스탬프의 `/chr/state`와 대조 가능 |

기본 모드에서 센서 처리와 추정은 `chr_mujoco` 노드 내부에서 물리 스텝에 맞춰
진행한다. IMU와 RTK 토픽은 실제 계산에 사용한 샘플을 내보낸다.
외부에서 이 토픽에 메시지를 보내 추정기를 구동하는 구조는 지원하지 않는다.
참값 모드에서는 센서와 필터를 생략한다. 팔 관절·토크·TCP와 로터 관련 필드는
기존 시뮬레이터의 이상적인 값으로 유지한다.

1. 기체 기준점에 정렬한 [IMU](chr_description/mujoco/chr.xml)에서 매 스텝
   비력과 각속도를 얻는다. [센서 모델](chr_mujoco/chr_mujoco/sensors.py)은
   축별 백색잡음, 실행 시 바이어스, 바이어스 랜덤워크를 더한다.
   정지 영점 보정은 출발 전 2초 동안의 자이로 표본 평균에 해당하는 값을
   모의한다. 실제로 2초간 기다릴 필요는 없다.
2. 2차 Butterworth 저역통과필터(LPF)의 차단주파수는 가속도 30 Hz, 각속도 45 Hz다.
   IMU 자세는 보정된 기체 각속도를 쿼터니언으로 적분해 구한다.
   **기체 yaw는 이 IMU 추정값만 사용한다.** 초기 방향은 0 rad이고
   자력계와 듀얼 안테나 방위각 보정이 없어 장시간 누적 오차가 생길 수 있다.
3. [오차 상태 EKF](chr_mujoco/chr_mujoco/navigation.py)는 위치, 속도,
   자세 오차, 가속도계·자이로 바이어스의 15차원 공분산을 전파한다.
   설정한 시작 위치와 수평 정지 상태를 초기 조건으로 둔다. RTK 보정은
   위치 관측만 사용하고 yaw를 유지한다. 비행 제어기의 각속도는 LPF 이후
   잔여 자이로 바이어스까지 뺀 값이다.
4. RTK는 기체 기준점과 같은 위치에 설치한 수신기의 **로컬 위치 출력**을
   모의한다. 위성 신호나 반송파 정수 모호성, 보정국 통신을 계산하지 않는다.
   기본 FIXED 위치 표준편차는 X·Y 각 1.5 cm, Z 3 cm이다.
   80 ms 지연된 측정은 취득 시점에서 보정하고, 그동안의 IMU를 다시
   적분해 현재 제어 시점으로 가져온다. 지연은 물리 스텝 단위로 반올림한다.
   `status`는 2가 FIXED, 1이 FLOAT, 0이 NO_FIX다. NO_FIX의 좌표는
   무시한다. 결측 또는 이상치 판정을 받으면 `fused=false`이며 IMU
   적분으로 계속 진행한다. 참값으로 강제 복귀하지 않는다.

## 합성 IMU 진동

기본 설정은 모의 비행 비교를 위한 예시다. 원시 IMU에 세 축이 서로 독립인 진동을
더한다. 진동 크기는 평활한 총추력과 호버 추력의 비율에 따라 변한다.
`vibration_scale`을 0으로 두면 모터 진동만 꺼지고 백색잡음과 바이어스는 유지된다.
`rotor_band_hz`와 `rotor_width_hz`는 중심 주파수와 대역폭을 정한다.
`rotor_rms`와 `broadband_rms`는 가속도 XYZ(m/s²), 각속도 XYZ(rad/s) 순서로 설정한다.
`combined_hz`는 평균 토픽의 발행 주기만 바꾼다. 제어기는 500 Hz에서 필터링한
IMU와 지연된 RTK를 융합한 추정값을 사용한다.

## 파라미터 수정과 확인

[simulator.yaml](chr_mujoco/config/simulator.yaml)의 `sensors` 아래 값을
바꾼 뒤 다음처럼 다시 빌드하고 재실행한다. RTK 설정은 이전의 예시값을 유지했다.

```bash
cd ~/phalanx_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select chr_mujoco
source install/setup.bash
ros2 run bringup teleop_terminal --record
```

- `seed`를 고정하면 잡음 난수열이 재현된다. ROS 실행 타이밍은 매번 달라질 수 있다.
- 잡음 밀도는 표본 간격의 제곱근으로 나눠 표본 표준편차로 환산한다.
  바이어스 랜덤워크에는 같은 제곱근을 곱한다. LPF 주파수 0은 해당 축군의 필터를 끈다.
- `rtk_float_probability`와 `rtk_dropout_probability`는 측정당 확률이다.
  기본은 둘 다 0이며 합이 1 이하여야 한다. 예를 들어 각각 0.10, 0.05로
  설정하면 약 10%는 FLOAT, 5%는 결측으로 생성된다. FLOAT는 기본적으로
  각 축 표준편차가 10배가 된다.
- 주기와 지연은 시뮬레이션 시간 기준이다. ROS 헤더와 로그는 기존 노드의
  시계를 사용하므로 부하에 따라 실제 수신 간격은 달라질 수 있다.

다른 터미널에서 동일한 ROS 환경을 불러온 뒤
`ros2 topic echo /chr/rtk/fix --once`로 수신 상태를 확인한다.
녹화 후에는 Q로 종료하고 최근 기록을 분석한다.

```bash
cd ~/phalanx_ws
source install/setup.bash
bags=(bags/rosbag2_*)
python3 src/CHR_sim/data_logging/check_navigation.py "${bags[-1]}" --skip-s 2
```

분석의 3차원 위치 RMSE는 추정 위치와 참값 사이 거리의 제곱평균제곱근이다.
목표 추종 오차와 구분한다. yaw 오차는 ±180°로 감싸며, IMU yaw와
제어기 yaw의 차이도 동기화된 표본에서 확인한다.

## 처음 빌드하거나 테스트할 때

ROS 2 Humble의 Python에 MuJoCo와 NumPy가 설치되어 있어야 한다.
저장소가 작업 공간의 `src/CHR_sim`에 있다고 가정한다.

```bash
cd ~/phalanx_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test --python-testing pytest --return-code-on-test-failure
colcon test-result --verbose
```

모델 참고 자료는 [MuJoCo 센서 정의](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-accelerometer),
[Kalibr의 IMU 잡음 모델](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model),
[Solà의 쿼터니언 오차 상태 필터](https://arxiv.org/abs/1711.02508)이다.
