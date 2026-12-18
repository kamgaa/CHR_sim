# Phalanx · Palletrone 380 XL430

WSL Ubuntu 22.04, ROS 2 Humble, MuJoCo 환경에서 실행한다. [처음 빌드하는 방법](README.md)을 따라 작업 공간을 준비한다. 기존 CHR과 같은 ROS 토픽을 사용하므로 두 시뮬레이션을 동시에 시험할 때는 서로 다른 `ROS_DOMAIN_ID`를 쓴다.

## 긴 봉과 그리퍼를 장착하고 실행

```bash
cd ~/phalanx_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run bringup palletrone_380 --boom
```

기체는 네 발이 지면에 닿은 상태에서 출발한다. 기체 원점의 높이 Z가 0.225 m에서 0.65 m까지 올라간다. `Flight feedback ready`가 나오면 **실행한 터미널**에 포커스를 두고 영문 키를 누른다. 뷰어 창은 마우스로 시점을 바꿀 때 사용한다.

| 키 | 한 번 누를 때의 목표 변화 |
|---|---|
| W / S, A / D | 월드 X, Y 각각 +10 / −10 cm |
| R / F | Z +5 / −5 cm, 최저 목표 0.25 m |
| I / K, J / L | 롤, 피치 각각 +3 / −3°, 범위 ±12° |
| U / O | 요 +5 / −5° |
| Space | 현재 추정 위치와 요를 유지하고 롤과 피치를 수평으로 복귀 |
| 0 | 시작점 위 (0, 0, 0.65 m)로 복귀하고 모든 자세각을 0°로 설정 |
| P, ? | 목표값, 도움말 표시 |
| Q 또는 Esc | 시뮬레이션 종료 |

예를 들어 호버 후 W 세 번, A 두 번, R 네 번, U 세 번을 누르면 (0.30, 0.20, 0.85 m), 요 +15°가 된다. 각 동작 사이에 기체가 안정될 시간을 주고 0으로 복귀한다. 위치와 자세의 목표 변화율을 제한해 동시에 복귀할 때 틸트 명령이 급변하는 것을 줄였다.

## XM430 그리퍼와 평형추 장착

```bash
# 위의 두 source 명령을 실행한 WSL 터미널에서 사용
ros2 run bringup palletrone_380 --boom

# 키보드 없이 호버하고 별도 ROS 명령을 받을 때
ros2 launch bringup palletrone_380.launch.py boom:=true
```

장착 모드는 기존 키에 다음 세 키를 추가한다. `--boom`을 빼면 기체 단독 모드로 돌아간다. `--record`, `--dob false`, `--grid 0.10`은 장착 모드에서도 쓸 수 있다.

| 키 | XM430의 기체 기준 목표각 |
|---|---|
| T | 1° 감소, +X 쪽 그리퍼 올리기 |
| G | 1° 증가, +X 쪽 그리퍼 내리기 |
| B | 0°로 복귀, 기체 X축과 나란히 정렬 |

0 키는 기체만 원래 호버 위치로 복귀시킨다. 하부 축은 B를 누르거나 새 명령을 보내기 전까지 마지막 목표를 유지한다. 착륙 자세에서 수평 그리퍼의 가장 낮은 부분은 바닥에서 약 20 mm 위에 있다. 0.65 m로 이륙한 뒤 조작한다. 낮은 고도와 기체 피치에 따라 봉 끝이나 그리퍼가 바닥에 닿을 수 있다. 시뮬레이터는 지면과의 접촉을 계산한다.

별도 터미널에서 다음과 같이 각도만 보낼 수 있다. 상태의 position은 rad, velocity는 rad/s, effort는 N·m이다.

```bash
ros2 topic pub --once /chr/xm430/target_deg std_msgs/msg/Float64 "{data: -5.0}"
ros2 topic echo --once /chr/xm430/state
```

### 장착 기준과 모형 가정

- [장착 모델과 각도 제어](chr_mujoco/chr_mujoco/boom.py)는 주황색 `arm_dock_ref` 밑에 XM430을 뒤집어 고정한다. 회전축은 기체 +Y 방향이며 도크에서 아래로 40.5 mm 떨어져 있다. 앞뒤 봉은 하나의 회전 브라켓에 붙어 함께 움직인다.
- 수평일 때 축에서 +X로 1.50 m에 기존 `link4.STL`의 체결 원점을 두었다. 기존 그리퍼의 질량 0.856 kg과 관성 텐서를 사용했다. 그리퍼 +Z는 기체 +X를 향하며 끝단 기준점은 축에서 1.75 m이다. −X로 1.20 m에 1 kg 추의 중심을 두었다. 그리퍼 개폐 관절은 없다.
- 세부 사양이 지정되지 않은 부분은 [XM430-W350](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/) 기준으로 추정했다. 케이스는 단순 형상이며 82 g, 어댑터 30 g, 회전 브라켓 85 g, 봉은 외경 20 mm, 내경 18 mm, 밀도 1600 kg/m³의 강체로 가정했다. 배터리 제외 총질량은 약 5.133 kg이다. 수평 유지에 약 2.20 N·m가 필요하다. 모형의 4.1 N·m 제한은 12 V 스톨 토크를 쓴 순간 상한이다. 실물의 연속 허용 하중, 발열 및 구조 강도는 검증하지 않았다.
- XM430은 자체 관절각과 각속도만 읽어 위치를 제어한다. 목표를 ±15°로 제한하고 최대 5°/s, 10°/s²로 변화시키며, 자체 중력 보상과 모터 반작용을 포함한다. 중력 보상은 기체 수평을 가정한다. [장착 모드 비행 설정](palletrone_flight_controller/config/palletrone_380_boom.yaml)은 수평 자세의 총질량, 관성 및 고정 무게중심 오프셋을 사용한다. 비행 제어기는 XM430의 목표각과 측정각을 읽거나 명령하지 않는다. 무거운 기체의 피치와 요 목표 변화율은 각각 5°/s, 3°/s이다.
- 비행용 XL430 네 개는 단독 및 장착 모드 모두 시뮬레이션에서 ±45°까지 명령할 수 있다. 원본 설계 설명의 간섭 검사는 ±30° 범위이다. 실물의 ±45° 동작과 간섭 여유는 별도로 검증해야 한다.

## 바닥 그리드

기본 격자는 한 칸 20 cm이고 다섯 칸마다 굵은 선이 있다. 시작점 바로 아래에 굵은 선이 교차한다. 기체가 움직여도 격자는 월드 좌표에 고정된다. 격자 설정은 XL430의 화면 표시만 바꾸며 원본 모델과 접촉 물리는 유지한다.

```bash
# 한 칸 10 cm, 굵은 선 50 cm
ros2 run bringup palletrone_380 --grid 0.10

# 원래 단색 바닥
ros2 run bringup palletrone_380 --grid 0

# 자동 호버 모드에서 한 칸 50 cm
ros2 launch bringup palletrone_380.launch.py grid_m:=0.50
```

기본 간격을 계속 바꾸려면 [비행 launch](bringup/launch/palletrone_380.launch.py)의 `grid_m` 기본값을 미터 단위로 수정하고 다시 실행한다.

## 비교 실험

아래 단독 비행 명령에 `--boom`을 추가하면 장착 모드가 된다. launch 명령에는 `boom:=true`를 추가한다. 키보드 모드의 터미널 로그는 실행한 폴더의 `log/palletrone-380-*.log`에, 기록을 켜면 ROS bag은 `bags/`에 저장된다.

```bash
# 키보드 조작과 기록
ros2 run bringup palletrone_380 --record

# DOB만 끄기
ros2 run bringup palletrone_380 --dob false

# 센서 추정 오차와 모터 지연을 제외한 비교
ros2 run bringup palletrone_380 --ground-truth --no-motor-lag

# 조작 없이 자동 호버, Ctrl+C로 종료
ros2 launch bringup palletrone_380.launch.py

# 뷰어 없이 자동 호버 및 기록
ros2 launch bringup palletrone_380.launch.py render:=false record:=true
```

일반 launch에서는 `/chr/target/base_pose`에 월드 좌표계의 `geometry_msgs/msg/PoseStamped`를 발행해 목표를 바꿀 수 있다. 단위 쿼터니언과 Z ≥ 0.225 m를 사용한다. 직접 `/chr/reference`를 계속 발행할 경우에만 `external_reference:=true`를 사용한다. 이때 내장 목표 생성기와 자동 이륙은 꺼진다.

## 기체와 제어 설정

- [기체 모델](chr_description/mujoco/palletrone_380)과 메시, 추력표, 기존 그리퍼가 패키지와 함께 설치된다. 다른 XL430 모델을 실험하려면 launch에 `model_dir:=/경로/모델폴더`를 전달한다.
- [공통 비행 설정](palletrone_flight_controller/config/palletrone_flight_controller.yaml) 다음에 [380 설정](palletrone_flight_controller/config/palletrone_380.yaml)을 적용한다. 380 기체의 DOB 차단주파수는 0.318 Hz이다. 긴 봉 모드에서는 [장착 설정](palletrone_flight_controller/config/palletrone_380_boom.yaml)이 질량과 관성, 무게중심, 자세 제어 이득을 덮어쓴다.
- 봉과 그리퍼를 떼어낸 기체의 질량은 2.82957 kg이다. 배터리 및 로봇팔 본체 질량은 포함되지 않았다. 제어기는 중립 자세의 합성 관성 대각성분을 사용한다. 모터 반경은 0.380 m, 틸트축은 무게중심보다 11.64 mm 높다. 네 모터의 수평 호버 추력은 각각 약 6.94 N이다.
- 명령과 피드백 순서는 FL, FR, RL, RR이다. 양의 추력에 대한 요 반작용 토크 부호는 −, +, +, −이다. 비행용 XL430 네 개의 관절 범위와 명령 한계는 ROS 모델을 불러올 때 ±45°로 설정한다. 원본 MJCF의 ±30°와 하부 XM430의 ±15°는 그대로 유지한다. BLDC는 [시뮬레이터 설정](chr_mujoco/config/simulator.yaml)의 회전수 1차 지연을 사용한다. 기본 상승 12.5 ms와 하강 25 ms는 일반적인 모델값이며 CINE77 실측값은 아니다.
- 물리 500 Hz, 기체 목표 100 Hz, 비행 제어 250 Hz이다. 기본 피드백 `/chr/state`는 [기존 센서 모델](SENSORS_KO.md)의 IMU 노이즈, LPF, 오차 상태 EKF와 지연된 10 Hz RTK를 사용한다. 요는 기체 IMU의 추정값을 쓴다. RTK 안테나는 IMU와 같은 위치로 가정한다. `/chr/ground_truth`는 비교용 참값이다.
- `/chr/actuator/palletrone`에서 추력과 틸트 명령을 확인하고 `/chr/diagnostics/flight`에서 DOB와 포화 여부를 확인한다. 기존 메시지의 팔 필드는 사용하지 않는다. `/chr/actuator/arm` 구독과 팔 제어 노드가 없다.
