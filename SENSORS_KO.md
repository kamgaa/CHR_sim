# WSL에서 센서 기반 비행 제어 실행하기

Ubuntu 22.04와 ROS 2 Humble 기준이다. 기본 실행에서는 비행 제어기가
IMU와 RTK 위치로 추정한 기체 상태를 받는다. 키보드로 조작하는 대상은
로봇팔 끝의 TCP 목표다. 전신 역기구학이 기체와 팔의 명령을 함께 계산한다.

## 빌드된 작업 공간에서 실행

```bash
cd ~/chr_sensor_ws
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

## 제어기가 받는 정보

| 토픽 | 기본 주기 | 내용 |
|---|---:|---|
| `/chr/imu/raw` | 500 Hz | MuJoCo 기체 좌표계의 가속도계 비력과 자이로 각속도에 잡음과 바이어스를 적용. 자세는 미제공 |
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
2. 1차 저역통과필터(LPF)의 차단주파수는 가속도 30 Hz, 각속도 45 Hz다.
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

## 파라미터 수정과 확인

[simulator.yaml](chr_mujoco/config/simulator.yaml)의 `sensors` 아래 값을
바꾼 뒤 다음처럼 다시 빌드하고 재실행한다. 기본값은 실측 보정 전 예시다.
센서 잡음 크기는 실기체의 정지 로그와 데이터시트에 맞춰 조정한다.

```bash
cd ~/chr_sensor_ws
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
cd ~/chr_sensor_ws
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
cd ~/chr_sensor_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test --python-testing pytest --return-code-on-test-failure
colcon test-result --verbose
```

모델 참고 자료는 [MuJoCo 센서 정의](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-accelerometer),
[Kalibr의 IMU 잡음 모델](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model),
[Solà의 쿼터니언 오차 상태 필터](https://arxiv.org/abs/1711.02508)이다.
