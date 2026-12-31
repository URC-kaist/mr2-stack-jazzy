# URC Equipment Servicing · 2026·2027 주행 훈련

MuJoCo Lite 또는 Gazebo Harmonic에서 연식별 차체를 조종한다. 기본값은 `--year 2027`이다. 대회 환경은 두 모델 모두 URC 2026이다. 처음에는 로버 앞쪽 2.6 m에 착륙정이 있다. 두 모드 모두 기존 MR2 대시보드, 브라우저 Gamepad API, Base Gateway, 가상 XBee와 실차 주행 컨트롤러를 사용한다.

[로버 모델과 제어 설정](../../rover/ros2_ws/src/mr2_rover_description/README.md)은 연식별로 관리한다. [시뮬레이션 패키지](../../rover/ros2_ws/src/mr2_simulation/README.md)는 Gazebo 실행과 환경 설정을 담당한다. 이 디렉토리에서 착륙정과 대시보드, 게임패드, 가상 XBee를 함께 실행한다.

## MuJoCo Lite와 Quest 3S

저장소 루트에서 신형 팔과 전방 양안 카메라, 손목 카메라를 함께 켠다.

```bash
./simulation/urc2026/run-lite.sh direct --year 2027 --arm 2027 --cameras sbs
```

- 개발 환경에 ROS 2 Jazzy, Node와 npm, socat, pybind11-dev, python3-venv, OpenCV, Pillow, GStreamer의 x264·RTP 플러그인이 필요하다. 첫 실행 시 필요한 ROS 패키지와 대시보드를 빌드하고 `state/lite-venv`에 MuJoCo 3.4.0을 설치한다. 코드나 브랜치를 바꾸면 `./simulation/urc2026/run-lite.sh --build`로 갱신한다.
- 인자를 생략하면 `direct --year 2027 --arm none --cameras all --headless`다. `vcan`을 선택하면 기존 CanHW와 Device가 훈련용 `vcan83`을 사용한다. 2027 팔은 두 모드에서 같은 관절 위치 명령을 받는다. 2026 차체에는 `none` 또는 `legacy`를 사용한다.
- `--gui`는 MuJoCo 뷰어를 열고 `--no-browser`는 브라우저 자동 열기만 생략한다. `--cameras off|front|all|sbs`에서 `all`과 `sbs`는 팔이 달렸을 때 손목 카메라도 켠다. `sbs`는 임시 간격 64 mm의 전방 좌우 영상을 하나로 인코딩한다. 모니터에는 왼쪽 영상만 표시한다.
- 대시보드에서 PS5를 선택하고 **Request control**을 누른 다음 스틱과 버튼을 중립으로 둔다. VR이 조종을 요청하면 먼저 기존 권한을 회수하고 주행과 팔이 실제로 멈췄는지 확인한다. 연결을 복구한 후에는 다시 권한을 요청해야 한다.
- Quest 브라우저에서는 인증된 훈련 프록시의 `/vr`로 접속한다. `scripts/serve_training_https.bash --help`에서 LAN HTTPS와 USB 루프백 옵션을 확인한다. LAN은 브라우저가 신뢰하는 인증서, USB는 ADB 역방향 포워딩을 쓴다. 두 경로 모두 별도 nginx 인증 파일이 필요하다. 로컬 내부 포트 17830과 17831은 외부에 공개하지 않는다.
- **Enter VR**로 입장해 A로 권한을 요청하고 B로 반납한다. X는 주행·관절·말단 모드를 순환하고 Y는 정지한다. VR 팔 조작은 2027 팔에서만 지원한다. Ctrl+C로 훈련을 종료한다.

## Gazebo 시작하기

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Bullet Featherstone, MR2 개발 환경, Node.js와 npm, socat, iproute2, Python OpenCV ArUco와 NumPy, Pillow, Liberation Sans Narrow와 DejaVu Sans 글꼴이 필요하다. 영상에는 GStreamer의 x264enc, rtph264pay, rtpjitterbuffer, rtph264depay, h264parse와 H.264 WebCodecs를 지원하는 브라우저가 필요하다. 저장소 루트에서 다음 두 명령 중 하나를 실행한다.

| 명령 | 모터에 명령을 보내는 경로 |
|---|---|
| `./simulation/urc2026/run-gazebo.sh direct` | 기본값. gz_ros2_control이 가상 모터를 직접 제어한다. |
| `./simulation/urc2026/run-gazebo.sh vcan` | 선택한 연식의 실차 CanHW와 Device가 Linux vcan83으로 가상 모터 펌웨어와 통신한다. |

시뮬레이션 대시보드 왼쪽 위의 **RTF**는 실제 시간 1초 동안 시뮬레이션에서 흐르는 시간을 나타낸다. 예를 들어 `0.80×`는 실제 1초에 시뮬레이션이 0.8초 진행된다는 뜻이다. Gazebo의 `/world/empty_world/stats`에서 받은 최신 `real_time_factor`를 초당 최대 2회 표시한다. 일시정지 중에는 `Paused`, 통계 수신 전이나 2초 이상 새 값이 없을 때는 `—`가 표시된다.

처음에는 필요한 ROS 패키지를 빌드하고, npm 의존성이 없으면 설치한다. 브랜치를 바꿨거나 C++ 또는 패키지 구성을 수정했다면 먼저 `./simulation/urc2026/run-gazebo.sh --build`를 실행한다.

- `vcan`은 [기존 스크립트](../../scripts/vcan0.bash)로 훈련 전용 `vcan83`을 준비한다. 장치가 없거나 내려가 있으면 생성하거나 활성화할 때 sudo 암호를 요청할 수 있다. 이미 올라온 vcan 장치는 재사용하며 종료 후에도 남는다. `vcan0`과 물리 CAN은 건드리지 않는다. 다른 프로그램이 `vcan83`을 쓰는 동안은 함께 실행하지 않는다.
- 기본값은 `--headless`다. Gazebo 창 없이 카메라 영상을 렌더링하고, 바퀴 상태를 수신하면 브라우저에 대시보드의 **Live Feed** 탭을 연다. `--gui`를 붙이면 Gazebo 창도 열린다.
- `--cameras all`이 기본값이다. 전방만 보려면 `--cameras front`, 렌더링과 영상 전송을 생략하려면 `--cameras off`를 붙인다. 두 주행 모드에서 같은 옵션을 지원한다.
- 카메라를 켜면 Gazebo가 각 카메라의 첫 프레임을 보낸 뒤 주행 제어기를 시작한다. 40초 안에 영상이 들어오지 않으면 `state/gazebo.log`에서 누락된 토픽을 확인한다. `--cameras off`는 이 단계를 건너뛴다.
- `--no-browser`는 브라우저 자동 열기만 생략한다. 대시보드 서버, 게임패드 입력 경로, 가상 XBee는 항상 유지된다. 터미널에 표시되는 주소를 직접 열어도 된다. 브라우저를 지정하려면 `BROWSER=google-chrome ./simulation/urc2026/run-gazebo.sh direct`를 사용한다.
- 브라우저에서 게임패드 버튼을 한 번 누르고 **Gamepad** 목록에서 패드를 선택한다. 처음에는 **LOW** 감도로 시작한다.

| 입력 | 동작 |
|---|---|
| 오른쪽 스틱 위·아래 또는 RT·LT | 전진·후진 |
| 오른쪽 스틱 좌·우 | 횡이동 |
| 왼쪽 스틱 좌·우 | 회전 |
| No control, E-Stop, 탭 숨김, 패드 분리 | 0 명령을 보내고 선택을 해제한다. 다시 조종하려면 패드를 선택한다. |

대시보드에 보이는 속도 벡터는 명령값이다. 통신과 감속 과정 때문에 정지까지 시간이 걸릴 수 있다. 브라우저를 닫으면 명령이 끊겨 컨트롤러가 정지한다. 훈련 전체를 종료하려면 실행 터미널에서 Ctrl+C를 누르거나 Gazebo 창을 닫는다.

## 연식 선택

저장소 루트에서 `cd simulation/urc2026`을 실행한다. 아래 훈련 명령은 한 번에 하나씩 실행한다.

```bash
./run-gazebo.sh vcan --year 2026 --arm legacy
./run-gazebo.sh vcan --year 2027
```

## 2027 차체와 신형 팔

`--arm 2027`을 쓰면 2027 상판에 볼스크류와 이동대를 장착한다. 팔 장착은 선택 사항이다.
`--year 2026`과 조합할 수 없다. 다음 예시는 저장소 루트에서 실행한다.

```bash
./simulation/urc2026/run-gazebo.sh direct --year 2027 --arm 2027 --gui
./simulation/urc2026/run-gazebo.sh vcan --year 2027 --arm 2027 --gui
```

기본 실행은 headless다. 위 명령에서 `--gui`를 빼면 대시보드만 연다.
PS5 패드를 선택하고 방향키 ↑로 Drive → Arm · Joints → Arm · Cartesian을 순환한다.
모드 전환 후 스틱·트리거를 중립으로 놓아야 다음 명령이 시작된다.
관절별 − / + 버튼은 패드 없이 누르고 있는 동안 움직인다. 버튼 조작은 기존 패드 선택을 해제한다.

| 입력 | Joints | Cartesian |
|---|---|---|
| 왼쪽 스틱 좌우 | J1 좌우 이동 | Y 좌우 이동 |
| 왼쪽 스틱 상하 | J2 | X 전후 이동 |
| 오른쪽 스틱 좌우 | J4 | 롤 |
| 오른쪽 스틱 상하 | J3 | 피치 |
| L2 / R2 | J5 감소 / 증가 | Z 하강 / 상승 |
| L1 / R1 | J6 닫기 / 열기 | J6 닫기 / 열기 |

두 모드 모두 패드 → 대시보드 → 가상 XBee → `/arm_2027/jog` → [mr2_arm_control](../../rover/ros2_ws/src/mr2_arm_control/README.ko.md) → Gazebo 위치 제어기 순서로 팔을 움직인다.
vcan은 주행에 적용한다. 2027 팔의 실제 CanHW와 모터 통신은 미구현이다.
팔의 `cmd_pos` 토픽은 제어기 전용이다. 다른 노드에서 직접 발행하면 제한과 충돌 검사를 우회한다.

Live Feed 아래에서 측정 관절값과 제어기 상태를 본다. J1은 왼쪽이 양수이며 화면은 mm, ROS는 m 단위다.
J2~J6은 화면에서 도 단위, ROS에서 rad 단위다. 개폐는 선형 근사이며 최소 패드 간격은 약 13.4 mm다.
[장착 위치](../../rover/ros2_ws/src/mr2_rover_description/2027/arm/geometry.yaml), 카메라, 질량과 관성은 임시값이다.
Gazebo에서는 중력 하에서 자세를 유지하도록 J2·J3의 토크 한도를 각각 100·80 N·m로 가정했다.
제어기는 팔 자체와 차체의 충돌만 검사한다. 착륙정과 지면 접촉은 Gazebo 물리에 맡긴다.

## 2027 로버와 팔을 3D로 보기

대시보드 의존성을 설치하고 ROS 2 Jazzy에서 모델 패키지를 빌드한 뒤 저장소 루트에서 실행한다.
HTML 파일에 모델과 뷰어가 함께 들어간다. 모델을 바꾸면 다시 생성한다.

```bash
source rover/ros2_ws/install/setup.bash
node simulation/urc2026/arm-viewer/build.mjs
xdg-open simulation/urc2026/state/arm-2027.html
```

WebGL 2 브라우저에서 J1~J6를 조절한다. J1 레일 보기에서는 차체를 기준으로 이동대를 관찰한다. 파지면 보기에서는 뒤쪽 장착부를 잘라 내고
패드 끝을 정면에서 본다. 손가락 충돌 형상을 켜면 URDF의 충돌 상자가 보인다.
패드 간격은 선형 근사 모델 기준이다. 뷰어는 실제 모터와 연결되지 않으며 물리 계산을 수행하지 않는다.

**지면 접근** 버튼은 J1 위치와 J6 개방각을 유지하면서 J2~J5를 각각 65°, 90°, 25°, 0°로 맞춘다.
평지에서 손끝 중심(`tool0`)이 차체 원점보다 전방 약 957 mm, 지면 위 약 2.9 mm에 놓인다.
표시 높이는 손끝 중심과 평지 사이의 부호 있는 수직 거리다. 기울어진 손가락의 최저점이나
물체와의 접촉을 나타내지 않는다. 뷰어와 훈련 제어기의 J2 범위를 −45°~+70°로 확장했다.
실차 제어 범위는 변경하지 않았다. 실제 장비의 기계적 한계는 별도 확인이 필요하다.

## 구형 팔로 연습하기

기본값은 `--arm none`이다. `--arm legacy`를 지정하면 2026은 원래 장착 위치에, 2027은 상판 전방의 임시 받침대에 2026년형 6축 팔을 장착한다. MoveIt Servo, KDL, position_controllers가 필요하다. 저장소 루트에서 실행한다.

```bash
./simulation/urc2026/run-gazebo.sh direct --arm legacy
./simulation/urc2026/run-gazebo.sh vcan --arm legacy
```

두 모드 모두 `--gui`를 추가하면 외부 시점도 볼 수 있다. **Live Feed** 및 **Delivery / Servicing**에서 같은 영상을 보며 조종할 수 있다.

**Gamepad**에서 패드를 한 번 선택하면 **Control target** 메뉴와 패드의 **방향키 ↑**로 조종 대상을 바꿔도 선택이 유지된다. ↑를 누를 때마다 **Drive → Arm · Joints → Arm · Cartesian → Drive** 순서로 바뀐다. 길게 누르면 한 번만 전환된다.

모드를 바꾸면 이전 동작에 정지 명령을 보낸다. 스틱이나 트리거를 움직이거나 그리퍼 버튼 또는 방향키 좌우를 누른 채 전환했다면, 스틱을 중앙으로 돌리고 트리거와 버튼을 놓으면 새 모드에서 조종할 수 있다.

두 화면 모두 영상 아래에 **3D Arm**에 관절별 각도와 그리퍼 패드 사이 간격(mm)이 표시된다. 드래그로 시점을 돌리고 휠로 확대·축소한다. **Reset view**는 시점만 초기화한다. WebGL 2가 필요하며 `--cameras front`와 `--cameras off`에서도 팔을 볼 수 있다.

각 관절 옆의 **− / +** 버튼을 누르고 있는 동안 해당 축만 움직인다. 속도는 **Sensitivity**로 선택한다. 버튼을 놓거나 포인터 입력이 취소되거나 창을 벗어나면 정지 명령을 보낸다. 버튼 조작에는 게임패드가 필요 없다. 버튼을 누르면 이전 키보드·게임패드 선택이 풀리므로 다시 조종하려면 입력 장치를 선택한다.

훈련 서버가 `/joint_states`에서 J1~J6과 그리퍼의 위치를 읽어 로컬 `/training/arm`으로 초당 최대 10회 전달한다. 1.5초 동안 새 측정값이 없으면 마지막 자세를 유지하고 지연 상태를 표시한다. 이 경로는 표시 전용이며 조종 명령은 기존 가상 XBee를 거친다.

| 입력 | Arm · Joints | Arm · Cartesian |
|---|---|---|
| 왼쪽 스틱 좌우 / 상하 | J1 / J2 | 좌우 / 전후 |
| 오른쪽 스틱 좌우 / 상하 | J4 / J3 | Roll / Pitch |
| LT / RT | J5 | 하강 / 상승 |
| 방향키 좌 / 우 | J6 | Yaw |
| LB / RB | 손가락 닫기 / 열기 | 손가락 닫기 / 열기 |

- 2027 [장착 위치](../../rover/ros2_ws/src/mr2_simulation/2026/legacy_arm_mount.yaml)는 `base_chassis`에서 전방 140 mm, 위쪽 75 mm로 가정했다. 관절 초기값은 구형 CanHW의 부팅 기준각을 사용한다. J3은 −45°, J5는 135°이며 나머지 축은 0°다.
- XBee 브리지는 관절 속도와 말단 속도를 각각 JointJog와 TwistStamped로 전송한다. 기존 Servo 라우터와 MoveIt Servo가 [훈련용 SRDF](../../rover/ros2_ws/src/mr2_moveit/config/training.srdf) 및 Gazebo와 같은 URDF를 사용한다. 그리퍼는 `/gripper_controller/commands`로 위치 명령을 받는다.
- 그리퍼 모터의 0~75° 회전을 양쪽 슬라이드의 변위로 선형 환산한다. 0°에서 양쪽 패드가 맞닿는다. 최대 개방 폭은 임시로 100 mm로 설정했다. 실측 후 [장착 설정](../../rover/ros2_ws/src/mr2_simulation/2026/legacy_arm_mount.yaml)의 `jaw_travel_m`에 최대 개방 폭의 절반을 미터 단위로 입력한다. 대시보드의 간격은 모터 피드백을 같은 비율로 환산한 값이다.
- `mr2_rover_description/2026/controllers/arm.yaml`의 팔과 그리퍼 컨트롤러를 그대로 사용한다. direct에서는 Gazebo가 속도 제한이 있는 위치 제어를 수행한다. vcan에서는 실제 CanHW, AkServoDevice 6개, OutputActuatorDevice 1개와 가상 펌웨어가 통신한다. 수동 로커 각도만 Gazebo에서 `/joint_states`로 추가 전달한다.
- vcan의 J2와 J3은 50배 감속기와 4절 링크를 공유한다. AK 피드백이 표현할 수 있는 각도 범위를 넘지 않도록 가상 모터 2·3의 위치 명령은 부팅 기준 ±56 rad로 제한한다. 일부 자세는 URDF의 개별 관절 한계보다 먼저 제한될 수 있다.
- 손목 끝과 양쪽 손가락의 형상, 질량, 관성 및 모터 응답은 근사치다. 두 손가락은 평행을 유지하며 손목 기준 Y축을 따라 반대 방향으로 직선 이동한다. MoveIt은 로봇 자체 충돌을 검사한다. 착륙정 접촉은 Gazebo에서 처리하며 착륙정 전체가 MoveIt 장애물로 등록되지는 않는다. 물체를 쥐는 힘이나 미션 성공 여부는 검증 대상에 포함되지 않는다.

## 훈련용 카메라

[시뮬레이션 카메라 설정](../../rover/ros2_ws/src/mr2_simulation/config/cameras.yaml)에서 위치, 각도, 수평 화각, 해상도, FPS와 비트레이트를 수정하고 다시 실행한다. 현재 값은 착륙정과 그리퍼를 볼 수 있게 정한 임시값이다. `base_chassis`를 기준으로 X는 전방, Y는 왼쪽, Z는 위쪽이다. 양의 pitch는 아래, 양의 yaw는 왼쪽을 향한다.

| 카메라 | 위치 (m) | yaw / pitch | 해상도 | UDP |
|---|---|---|---|---|
| Front | 0.31, 0, 0.12 | 0° / 0° | 640×360 | 17900 |
| Wrist (2027 gripper_link 기준) | −0.075, 0, 0.030 | 0° / −65° | 480×270 | 17906 |
| Wrist (arm_l6 기준) | 0.105, 0, 0.092 | 0° / 29° | 480×270 | 17906 |

전방 카메라의 수평 화각은 100°다. `--arm legacy`에서는 팔이 시야를 가리지 않도록 전방 카메라만 왼쪽으로 170 mm 이동한다. `--cameras all`은 기본 차체에서 전방 영상만, 팔을 장착하면 전방과 손목 영상(화각 88°)을 제공한다. 각 카메라는 시뮬레이션 시간 기준 15 FPS다. 실행기가 `state/cameras.json`을 생성해 Gazebo 센서, 영상 전송 노드와 Gateway에 같은 설정을 전달한다.

```text
Gazebo → ros_gz_bridge → /training/{front,wrist}/image_raw
       → mr2_video_streaming → H.264/RTP (127.0.0.1) → Gateway
       → WebSocket → Live Feed
```

- 카메라 프레임은 Gazebo 모드에서만 추가한다. 훈련에서는 ROS 이미지와 x264enc를 사용한다. 실차의 비디오 장치와 Jetson 인코더 설정은 [실차 영상 설정](../../rover/ros2_ws/src/mr2_launch/config/video_streams.json)에서 관리한다.
- 대시보드 서버는 같은 출처의 `/video/streams` 요청만 Gateway에 전달한다. 영상과 조종에 ROS 웹 브리지는 필요하지 않으므로 훈련 화면에는 **ROS WEB Off**가 표시된다.
- 개별 PC에 추가 빌드 설정이 필요하면 Git에서 제외된 `state/vite.config.local.mjs`를 사용할 수 있다. 훈련용 빌드에만 적용한다. 기본 설정으로 돌아가려면 해당 파일을 다른 곳으로 옮기고 다시 빌드한다.

## 명령과 피드백

[Gazebo 실행부](gazebo_training.py)는 연식과 팔에 맞는 모델을 준비하고 Gazebo와 영상 브리지를 시작한다. [공통 실행부](training_stack.py)는 가상 XBee, Gateway, 대시보드, 2027 팔 제어기, 영상 인코더와 종료 처리를 담당한다. 무선만 시험할 때는 물리 모델이나 Gazebo 통계 구독 없이 대시보드와 브리지를 실행한다.

```text
Gamepad → Dashboard → WebSocket → Base Gateway
    → socat PTY 쌍 → mr2_xbee_bridge → /base/cmd_vel → mr2_rover_control
    ├─ direct → gz_ros2_control → 연식별 Gazebo 제어 플러그인
    └─ vcan   → CanHW → Device → vcan83 ↔ CanSystem
                                      ↓
                       연식별 가상 모터 ↔ Gazebo 물리 엔진
```

- 대시보드는 127.0.0.1의 17830번, Gateway는 17831번을 사용한다. 실행마다 별도 임시 디렉토리에 PTY 두 개를 만든다. 훈련용 Gateway는 실차의 환경 파일을 읽지 않는다. XBee 상태는 양방향 하트비트로 확인한다.
- vCAN 모드는 실차 Xacro의 모터 주소, 영점, 회전 방향과 감속비를 읽는다. 2026에서는 OutputActuator의 전원·상태·각도·속도 프레임을, 2027에서는 GIM6010의 가감속 설정과 위치 명령, RS06의 속도 모드와 활성화 응답을 처리한다. Gazebo 관절 상태를 CAN 응답으로 변환해 실차 Device에 돌려준다.
- ROS 2는 로컬 도메인 83을 사용한다. `MR2_SIM_DOMAIN_ID`로 변경할 수 있다. Gazebo 파티션은 `mr2_v3_${UID}_${ROS_DOMAIN_ID}`이다. `/wheel_encoder/odometry`는 속도만 제공한다. Gazebo 차체 위치는 `/world/empty_world/pose/info`에서 `rover`를 확인한다.
- 실행 로그는 `state/`의 `gazebo.log`, `bridge.log`, `gateway.log`, `xbee.log`, `dashboard.log`, `images.log`, `video.log`에 기록된다. 다음 실행에서 덮어쓴다.
- 주행 훈련 범위에는 GNSS, 배터리, ROS 웹 브리지가 포함되지 않는다. 관련 대시보드 표시가 비어 있을 수 있다. 가상 XBee는 무선 전파 환경을 재현하지 않는다. 2026은 온도 피드백이 없고 구동 모터를 속도 서보로 근사한다. 2027은 모터 온도를 25°C로 고정하며 전류·토크 환산과 내부 제어기는 [근사 모델](../../rover/ros2_ws/src/mr2_rover_description/NEW_ROVER.md)이다.

## 착륙정 치수

[fit.json](lander/fit.json)은 착륙정과 2026 로버의 기준 치수를 미터 단위로 담는다. [모델 생성기](lander/build.py)는 이 파일의 착륙정 치수를 사용해 Gazebo 모델을 만든다.
