# 2027 MR2 팔 수동 조종

[훈련 실행과 조종 방법](../../../../simulation/urc2026/README.ko.md#2027-차체와-신형-팔)

하나의 ROS 2 노드 `arm_control_node`가 10 ms마다 C++ 라이브러리 `arm_core`를 호출한다.
운영 범위는 [2027 팔 제어 설정](../mr2_rover_description/2027/controllers/arm.yaml)에서 가져온다. 실물 장착 치수, 모터 사양, 감속기와 영점 보정이 확정되기 전까지 시뮬레이션용이다. 2026년 팔은 기존 MoveIt Servo 경로를 유지한다.

## 한 주기의 동작

1. `/joint_states`에서 J1~J6와 로커·조향각을 읽는다. `/arm_2027/jog`는 [ArmJog](../mr2_action_interface/msg/ArmJog.msg) 한 건에 모드와 여섯 속도를 담는다. 가상 XBee 프레임 0x08은 밀리초 시각(uint32), 모드(uint8), 속도(float32 6개)를 리틀엔디언으로 전달한다. 훈련 중에만 수신을 켠다.
2. 관절 조종은 축별 속도를 직접 사용한다. Cartesian 조종은 FK로 직전 목표에서 손끝 중심 `tool0`를 찾고, 속도에 시간 간격을 곱해 다음 위치·피치·롤을 구한다. IK는 손목과 손끝 오프셋을 뺀 뒤 J1 이동량과 평면 2링크 해를 구한다. 마지막으로 J4 피치와 J5 롤을 맞춘다. 현재 팔꿈치 분기를 유지하고 해가 없으면 멈춘다. 별도로 입력한 J6 개폐는 허용한다.
3. `JointLimits`는 관절마다 남은 거리로 감속 가능한 속도를 구한다. Cartesian 모드에서 `computeVelocityScale`은 J1~J5 중 가장 엄격한 축에 맞춰 모든 속도를 같은 비율로 줄인다. 가속도에도 동일한 방식을 적용한다. J6는 별도로 제한한다. 도달 경계에서 관절 속도가 급증하는 것을 억제한다. 임의의 6자유도 자세나 독립 yaw는 지원하지 않는다.
4. `CollisionChecker`는 현재 **측정 위치**부터 다음 목표까지 추정 이동량 1.5 mm 이하로 나눠 검사한다. 축 정렬 경계 상자로 후보를 줄이고 FCL로 URDF의 상자·원통 간 거리를 계산한다. 기본 여유는 2 mm, 닫힌 양쪽 슬라이더 사이는 0.3 mm다. 이미 가까운 부품은 간격이 계속 증가하는 방향으로만 움직인다. 체결부와 의도된 맞물림은 제외한다. 충돌 형상이 없는 그리퍼 크랭크·연결봉, 외부 물체, 지면은 검사하지 않는다. 샘플 사이의 연속 충돌 및 별도로 움직이는 차체의 미래 자세까지 보장하지 않는다.
5. 여섯 위치 목표를 `/arm_2027/J1/cmd_pos`~`/arm_2027/J6/cmd_pos`에 보내고 `/arm_2027/status`에 동작 상태를 알린다. 입력 중단 250 ms, 팔 피드백 중단 300 ms, 차체 피드백 중단 500 ms, 추종 오차가 축 최대 속도로 50 ms 동안 이동할 거리 초과, 제어 계산 10 ms 초과 시 새 동작을 중지한다. 피드백이 없을 때 Gazebo에는 마지막 목표가 남는다. 이 장치는 실물 비상 정지 회로를 대체할 수 없다.

## 단위 테스트

Jazzy 개발 환경에서 훈련 패키지를 빌드한 뒤 저장소 루트에서 실행한다.
Eigen3, urdfdom, yaml-cpp, FCL, ament_cmake_gtest 및 xacro가 필요하다.

```bash
source rover/ros2_ws/install/local_setup.bash
pkg=rover/ros2_ws/src/mr2_arm_control
out=$(mktemp -d)
cmake -S "$pkg" -B "$out" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$out" -j2
"$out/core_test" --gtest_brief=1
```
