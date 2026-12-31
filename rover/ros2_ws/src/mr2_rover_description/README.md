# MR2 차체와 장치 설정

연식별 `rover.urdf.xacro`에서 실차와 시뮬레이션이 공유하는 모델을 읽는다. 기존 `urdf/` 진입점은 MoveIt 호환을 위해 유지한다.

- 실차와 장치 시험은 [mr2_launch](../mr2_launch/launch)의 `real.launch.py`, `new_rover.launch.py` 및 장치별 launch 파일을 사용한다.
- Gazebo 월드, 훈련 전용 센서, 가상 모터와 시뮬레이션 실행 방법은 [mr2_simulation](../mr2_simulation/README.md)에서 관리한다.

| 구분 | 2026 | 2027 |
|---|---|---|
| 실차 선택 | `rover_variant:=output_actuator` | `rover_variant:=new_motors` |
| 주행 훈련 | `--year 2026` | `--year 2027` |
| 조향과 구동 | OutputActuator | GIM6010, RS06 |
| 축간 거리 · 윤거 (mm) | 953.86 · 650.4 | 960.3659 · 809.5446 |
| 제어 반경 · 충돌 반경 (mm) | 170 · 170 | 166.956 · 167 |
| 주행 제어기 조향 범위 | ±135° | ±135° |
| 팔 | AK 6축과 그리퍼 | [J1 직선축과 J2~J6](2027/arm/README.md), 임시 장착 |

2026년형의 주행 제어기와 훈련용 가상 모터는 [drive.yaml](2026/controllers/drive.yaml)의 `max_steer`(±135°)를 사용한다. 실차 CanHW는 장치가 보고한 범위를 [motors/limits.yaml](2026/motors/limits.yaml)의 ±120°와 대조한다. 실차가 실제로 ±135°까지 움직인다는 의미는 아니다.

## 연식별 설정 위치

| 디렉토리 | 변경할 내용 |
|---|---|
| `chassis/` | 차체와 바퀴 형상, URDF와 주행 제어기가 함께 읽는 `geometry.yaml` |
| `arm/` | 팔과 그리퍼의 구조, 메시, 장착 치수 |
| `sensors/` | 로버에 장착하는 센서의 위치와 방향 (현재 2026) |
| `hardware/` | CAN 장치 번호, 통신 단위 변환, ros2_control 연결 |
| `calibration/` | 개별 기체에서 보정한 2026 팔 영점 또는 2027 조향 영점 |
| `motors/` | 모터 사양과 동작 한계 |
| `controllers/` | 주행과 팔 제어 설정. 2027 팔 설정은 훈련용이며 실차 연동은 미구현 |

두 연식이 공유하는 CanHW 연결은 `common/can.xacro`에 있다. 2027의 `hardware/devices.yaml`에서 조향 보정 파일 경로는 장치 파일 기준이다. 기존에 영점을 포함해 따로 만든 `motor_config`도 사용할 수 있다.

2026 원본 OBJ의 바퀴 반지름은 125 mm여서 허브 중심에서 타이어 반경만 보정한다. 실차 오도메트리에서 오른쪽 앞바퀴를 제외하는 설정은 유지한다. 2027의 무부하 타이어 외형은 STEP 지름 334 mm를 따른다.

구형 하드웨어의 비교 기준은 `ebadbc35`다. 현재 구성의 시험 명령과 출력 단위는 [주행 훈련 안내](../../../../simulation/urc2026/README.ko.md)에 있다. 치수나 영점이 실제로 바뀌면 실측 근거를 확인하고 시험의 독립 기준값도 검토한다.
