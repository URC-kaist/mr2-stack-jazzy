# MR2 시뮬레이션

[연식별 로버 모델](../mr2_rover_description/README.md)에 시뮬레이션용 설정을 더한다. 실차 실행은 `mr2_launch`에서 담당하며 이 패키지를 설치하지 않아도 된다.

- `2026/`, `2027/`에서 연식별 Gazebo 연결, 훈련용 팔 장착, 가상 모터와 제어 설정을 관리한다.
- `common/`에 두 연식이 공유하는 시뮬레이션 모델이 있다. `config/`에는 카메라와 Gazebo 브리지 설정이 있다.
- `worlds/`와 `meshes/`에는 지형과 환경 물체가 있다. Gazebo 플러그인 구현은 `mr2_rover_gazebo`에 있다.

MuJoCo Lite는 `mr2_lite_control`로, Gazebo는 `mr2_rover_gazebo`로 연결한다. 양쪽 모두 `mr2_motor_models`의 가상 모터와 장치 프로토콜을 사용한다.

Gazebo를 사용할 때는 Jazzy 환경에서 `rover/ros2_ws`로 이동한 뒤 다음 명령으로 2027 차체만 실행할 수 있다.

```bash
colcon build --symlink-install --packages-up-to mr2_rover_gazebo
source install/local_setup.bash
ros2 launch mr2_simulation new_rover_sim.launch.py headless:=true
```

게임패드, 대시보드, 가상 XBee를 함께 쓰려면 [훈련 실행 안내](../../../../simulation/urc2026/README.ko.md)를 따른다.
